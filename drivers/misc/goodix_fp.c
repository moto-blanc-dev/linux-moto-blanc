// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix TEE Fingerprint Sensor Platform Driver (power/reset/IRQ + /dev/goodix_fp)
 *
 * Manages sensor power (fp-gpio-ven / vdd-supply), hardware reset
 * (fp-gpio-reset), and edge interrupt (fp-gpio-irq) for Goodix capacitive
 * fingerprint sensors whose SPI bus is owned by QTEE (goodixfp64 TA).
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define GF_IOC_MAGIC			'g'

enum gf_ioc_nr {
	GF_IOC_INIT_NR = 0,
	GF_IOC_EXIT_NR,
	GF_IOC_RESET_NR,
	GF_IOC_ENABLE_IRQ_NR,
	GF_IOC_DISABLE_IRQ_NR,
	GF_IOC_ENABLE_SPI_CLK_NR,
	GF_IOC_DISABLE_SPI_CLK_NR,
	GF_IOC_ENABLE_POWER_NR,
	GF_IOC_DISABLE_POWER_NR,
	GF_IOC_INPUT_KEY_EVENT_NR,
	GF_IOC_ENTER_SLEEP_MODE_NR,
	GF_IOC_GET_FW_INFO_NR,
	GF_IOC_REMOVE_NR,
	GF_IOC_CHIP_INFO_NR,
	GF_IOC_NAV_EVENT_NR,
	GF_IOC_ENABLE_DEV_NR,
};

struct gf_key {
	u32 key;
	u32 value;
};

struct gf_ioc_chip_info {
	u8 vendor_id;
	u8 mode;
	u8 operation;
	u8 reserved[5];
};

#define GF_IOC_INIT		_IOR(GF_IOC_MAGIC, GF_IOC_INIT_NR, u8)
#define GF_IOC_EXIT		_IO(GF_IOC_MAGIC, GF_IOC_EXIT_NR)
#define GF_IOC_RESET		_IO(GF_IOC_MAGIC, GF_IOC_RESET_NR)
#define GF_IOC_ENABLE_IRQ	_IO(GF_IOC_MAGIC, GF_IOC_ENABLE_IRQ_NR)
#define GF_IOC_DISABLE_IRQ	_IO(GF_IOC_MAGIC, GF_IOC_DISABLE_IRQ_NR)
#define GF_IOC_ENABLE_SPI_CLK	_IOW(GF_IOC_MAGIC, GF_IOC_ENABLE_SPI_CLK_NR, u32)
#define GF_IOC_DISABLE_SPI_CLK	_IO(GF_IOC_MAGIC, GF_IOC_DISABLE_SPI_CLK_NR)
#define GF_IOC_ENABLE_POWER	_IO(GF_IOC_MAGIC, GF_IOC_ENABLE_POWER_NR)
#define GF_IOC_DISABLE_POWER	_IO(GF_IOC_MAGIC, GF_IOC_DISABLE_POWER_NR)
#define GF_IOC_INPUT_KEY_EVENT	_IOW(GF_IOC_MAGIC, GF_IOC_INPUT_KEY_EVENT_NR, struct gf_key)
#define GF_IOC_ENTER_SLEEP_MODE	_IO(GF_IOC_MAGIC, GF_IOC_ENTER_SLEEP_MODE_NR)
#define GF_IOC_GET_FW_INFO	_IOR(GF_IOC_MAGIC, GF_IOC_GET_FW_INFO_NR, u8)
#define GF_IOC_REMOVE		_IO(GF_IOC_MAGIC, GF_IOC_REMOVE_NR)
#define GF_IOC_CHIP_INFO	_IOW(GF_IOC_MAGIC, GF_IOC_CHIP_INFO_NR, struct gf_ioc_chip_info)
#define GF_IOC_NAV_EVENT	_IOW(GF_IOC_MAGIC, GF_IOC_NAV_EVENT_NR, u32)
#define GF_IOC_ENABLE_DEV	_IOW(GF_IOC_MAGIC, GF_IOC_ENABLE_DEV_NR, u8)

#define GF_WAKEUP_HOLD_MS	500

struct goodix_fp_data {
	struct device *dev;
	struct miscdevice misc;
	struct input_dev *input;
	struct mutex lock;

	struct gpio_desc *pwr_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	struct regulator *vdd;

	int irq;
	bool irq_enabled;
	bool power_enabled;
	unsigned int open_count;

	wait_queue_head_t irq_waitq;
	atomic64_t irq_seq;
};

struct goodix_fp_file {
	struct goodix_fp_data *fp;
	u64 last_seq;
};

static int goodix_fp_power_on(struct goodix_fp_data *fp)
{
	int ret = 0;

	if (fp->power_enabled)
		return 0;

	if (fp->vdd) {
		ret = regulator_enable(fp->vdd);
		if (ret) {
			dev_err(fp->dev, "failed to enable vdd: %d\n", ret);
			return ret;
		}
	}

	if (fp->pwr_gpio)
		gpiod_set_value_cansleep(fp->pwr_gpio, 1);

	usleep_range(11000, 12000);
	fp->power_enabled = true;
	return 0;
}

static void goodix_fp_power_off(struct goodix_fp_data *fp)
{
	if (!fp->power_enabled)
		return;

	if (fp->reset_gpio)
		gpiod_set_value_cansleep(fp->reset_gpio, 0);

	if (fp->pwr_gpio)
		gpiod_set_value_cansleep(fp->pwr_gpio, 0);

	if (fp->vdd)
		regulator_disable(fp->vdd);

	fp->power_enabled = false;
}

static void goodix_fp_hw_reset(struct goodix_fp_data *fp, unsigned int delay_ms)
{
	if (!fp->reset_gpio)
		return;

	gpiod_set_value_cansleep(fp->reset_gpio, 0);
	msleep(3);
	gpiod_set_value_cansleep(fp->reset_gpio, 1);
	if (delay_ms)
		msleep(delay_ms);
}

static void goodix_fp_enable_irq(struct goodix_fp_data *fp)
{
	if (fp->irq <= 0 || fp->irq_enabled)
		return;

	enable_irq_wake(fp->irq);
	enable_irq(fp->irq);
	fp->irq_enabled = true;
}

static void goodix_fp_disable_irq(struct goodix_fp_data *fp)
{
	if (fp->irq <= 0 || !fp->irq_enabled)
		return;

	fp->irq_enabled = false;
	disable_irq(fp->irq);
	disable_irq_wake(fp->irq);
}

static irqreturn_t goodix_fp_irq_handler(int irq, void *data)
{
	struct goodix_fp_data *fp = data;

	pm_wakeup_event(fp->dev, GF_WAKEUP_HOLD_MS);
	atomic64_inc(&fp->irq_seq);
	wake_up_interruptible(&fp->irq_waitq);

	return IRQ_HANDLED;
}

static void goodix_fp_report_key(struct goodix_fp_data *fp, const struct gf_key *k)
{
	unsigned int code;

	switch (k->key) {
	case 1:
		code = KEY_HOME;
		break;
	case 2:
		code = KEY_POWER;
		break;
	case 3:
		code = KEY_MENU;
		break;
	case 4:
		code = KEY_BACK;
		break;
	case 5:
		code = KEY_CAMERA;
		break;
	default:
		return;
	}

	input_report_key(fp->input, code, !!k->value);
	input_sync(fp->input);
}

static int goodix_fp_open(struct inode *inode, struct file *filp)
{
	struct goodix_fp_data *fp =
		container_of(filp->private_data, struct goodix_fp_data, misc);
	struct goodix_fp_file *fpriv;
	int ret = 0;

	fpriv = kzalloc(sizeof(*fpriv), GFP_KERNEL);
	if (!fpriv)
		return -ENOMEM;

	fpriv->fp = fp;
	fpriv->last_seq = atomic64_read(&fp->irq_seq);
	filp->private_data = fpriv;

	mutex_lock(&fp->lock);
	if (fp->open_count == 0) {
		ret = goodix_fp_power_on(fp);
		if (ret) {
			mutex_unlock(&fp->lock);
			kfree(fpriv);
			return ret;
		}
		goodix_fp_enable_irq(fp);
		goodix_fp_hw_reset(fp, 3);
	}
	fp->open_count++;
	mutex_unlock(&fp->lock);

	return nonseekable_open(inode, filp);
}

static int goodix_fp_release(struct inode *inode, struct file *filp)
{
	struct goodix_fp_file *fpriv = filp->private_data;
	struct goodix_fp_data *fp = fpriv->fp;

	mutex_lock(&fp->lock);
	if (fp->open_count > 0)
		fp->open_count--;
	if (fp->open_count == 0) {
		goodix_fp_disable_irq(fp);
		goodix_fp_power_off(fp);
	}
	mutex_unlock(&fp->lock);

	kfree(fpriv);
	return 0;
}

static ssize_t goodix_fp_read(struct file *filp, char __user *buf,
			      size_t count, loff_t *ppos)
{
	struct goodix_fp_file *fpriv = filp->private_data;
	struct goodix_fp_data *fp = fpriv->fp;
	u64 seq;
	int ret;

	if (count < sizeof(seq))
		return -EINVAL;

	if (filp->f_flags & O_NONBLOCK) {
		seq = atomic64_read(&fp->irq_seq);
		if (seq == fpriv->last_seq)
			return -EAGAIN;
	} else {
		ret = wait_event_interruptible(fp->irq_waitq,
			(seq = atomic64_read(&fp->irq_seq)) != fpriv->last_seq);
		if (ret)
			return ret;
	}

	fpriv->last_seq = seq;
	if (copy_to_user(buf, &seq, sizeof(seq)))
		return -EFAULT;

	return sizeof(seq);
}

static __poll_t goodix_fp_poll(struct file *filp, poll_table *wait)
{
	struct goodix_fp_file *fpriv = filp->private_data;
	struct goodix_fp_data *fp = fpriv->fp;

	poll_wait(filp, &fp->irq_waitq, wait);
	if (atomic64_read(&fp->irq_seq) != fpriv->last_seq)
		return EPOLLIN | EPOLLRDNORM;

	return 0;
}

static long goodix_fp_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct goodix_fp_file *fpriv = filp->private_data;
	struct goodix_fp_data *fp = fpriv->fp;
	struct gf_key k;
	struct gf_ioc_chip_info info;
	u8 nl_proto = 25;
	int ret = 0;

	if (_IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENOTTY;

	mutex_lock(&fp->lock);
	switch (cmd) {
	case GF_IOC_INIT:
		if (copy_to_user((void __user *)arg, &nl_proto, sizeof(nl_proto)))
			ret = -EFAULT;
		break;
	case GF_IOC_EXIT:
	case GF_IOC_ENABLE_SPI_CLK:
	case GF_IOC_DISABLE_SPI_CLK:
	case GF_IOC_ENTER_SLEEP_MODE:
	case GF_IOC_GET_FW_INFO:
	case GF_IOC_REMOVE:
	case GF_IOC_ENABLE_DEV:
		break;
	case GF_IOC_RESET:
		goodix_fp_hw_reset(fp, 3);
		break;
	case GF_IOC_ENABLE_IRQ:
		goodix_fp_enable_irq(fp);
		break;
	case GF_IOC_DISABLE_IRQ:
		goodix_fp_disable_irq(fp);
		break;
	case GF_IOC_ENABLE_POWER:
		ret = goodix_fp_power_on(fp);
		break;
	case GF_IOC_DISABLE_POWER:
		goodix_fp_power_off(fp);
		break;
	case GF_IOC_INPUT_KEY_EVENT:
		if (copy_from_user(&k, (void __user *)arg, sizeof(k))) {
			ret = -EFAULT;
			break;
		}
		goodix_fp_report_key(fp, &k);
		break;
	case GF_IOC_CHIP_INFO:
		if (copy_from_user(&info, (void __user *)arg, sizeof(info))) {
			ret = -EFAULT;
			break;
		}
		dev_info(fp->dev, "chip_info vendor=0x%02x mode=0x%02x op=0x%02x\n",
			 info.vendor_id, info.mode, info.operation);
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&fp->lock);

	return ret;
}

static const struct file_operations goodix_fp_fops = {
	.owner = THIS_MODULE,
	.open = goodix_fp_open,
	.release = goodix_fp_release,
	.read = goodix_fp_read,
	.poll = goodix_fp_poll,
	.unlocked_ioctl = goodix_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t irq_count_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct goodix_fp_data *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%lld\n", (long long)atomic64_read(&fp->irq_seq));
}
static DEVICE_ATTR_RO(irq_count);

static ssize_t pwr_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct goodix_fp_data *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", fp->power_enabled ? 1 : 0);
}

static ssize_t pwr_enable_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct goodix_fp_data *fp = dev_get_drvdata(dev);
	bool en;
	int ret;

	ret = kstrtobool(buf, &en);
	if (ret)
		return ret;

	mutex_lock(&fp->lock);
	if (en)
		ret = goodix_fp_power_on(fp);
	else
		goodix_fp_power_off(fp);
	mutex_unlock(&fp->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pwr_enable);

static ssize_t reset_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct goodix_fp_data *fp = dev_get_drvdata(dev);
	unsigned int ms = 3;

	if (kstrtouint(buf, 0, &ms))
		ms = 3;
	if (ms > 100)
		ms = 100;

	mutex_lock(&fp->lock);
	goodix_fp_hw_reset(fp, ms);
	mutex_unlock(&fp->lock);

	return count;
}
static DEVICE_ATTR_WO(reset);

static struct attribute *goodix_fp_attrs[] = {
	&dev_attr_irq_count.attr,
	&dev_attr_pwr_enable.attr,
	&dev_attr_reset.attr,
	NULL,
};
ATTRIBUTE_GROUPS(goodix_fp);

static int goodix_fp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct goodix_fp_data *fp;
	int ret;

	fp = devm_kzalloc(dev, sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;

	fp->dev = dev;
	mutex_init(&fp->lock);
	init_waitqueue_head(&fp->irq_waitq);
	platform_set_drvdata(pdev, fp);

	fp->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(fp->vdd)) {
		if (PTR_ERR(fp->vdd) == -ENODEV)
			fp->vdd = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(fp->vdd),
					     "failed to get vdd regulator\n");
	}

	fp->pwr_gpio = devm_gpiod_get_optional(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(fp->pwr_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->pwr_gpio),
				     "failed to get power gpio\n");

	fp->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(fp->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->reset_gpio),
				     "failed to get reset gpio\n");

	fp->irq_gpio = devm_gpiod_get_optional(dev, "irq", GPIOD_IN);
	if (IS_ERR(fp->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fp->irq_gpio),
				     "failed to get irq gpio\n");

	fp->irq = platform_get_irq_optional(pdev, 0);
	if (fp->irq <= 0 && fp->irq_gpio)
		fp->irq = gpiod_to_irq(fp->irq_gpio);
	if (fp->irq < 0)
		return dev_err_probe(dev, fp->irq, "failed to get irq\n");

	fp->input = devm_input_allocate_device(dev);
	if (!fp->input)
		return -ENOMEM;

	fp->input->name = "goodix_fp";
	fp->input->id.bustype = BUS_HOST;
	input_set_capability(fp->input, EV_KEY, KEY_HOME);
	input_set_capability(fp->input, EV_KEY, KEY_BACK);
	input_set_capability(fp->input, EV_KEY, KEY_MENU);
	input_set_capability(fp->input, EV_KEY, KEY_POWER);
	input_set_capability(fp->input, EV_KEY, KEY_CAMERA);

	ret = input_register_device(fp->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input device\n");

	device_init_wakeup(dev, true);

	ret = devm_request_threaded_irq(dev, fp->irq, NULL,
					goodix_fp_irq_handler,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"goodix_fp", fp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq %d\n", fp->irq);

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = "goodix_fp";
	fp->misc.fops = &goodix_fp_fops;
	fp->misc.parent = dev;

	ret = misc_register(&fp->misc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register misc device\n");

	dev_info(dev, "Goodix fingerprint platform driver initialized (irq=%d)\n", fp->irq);
	return 0;
}

static void goodix_fp_remove(struct platform_device *pdev)
{
	struct goodix_fp_data *fp = platform_get_drvdata(pdev);

	misc_deregister(&fp->misc);
	mutex_lock(&fp->lock);
	goodix_fp_disable_irq(fp);
	goodix_fp_power_off(fp);
	mutex_unlock(&fp->lock);
}

static const struct of_device_id goodix_fp_of_match[] = {
	{ .compatible = "goodix,fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_fp_of_match);

static struct platform_driver goodix_fp_driver = {
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
	.driver = {
		.name = "goodix-fp",
		.of_match_table = goodix_fp_of_match,
		.dev_groups = goodix_fp_groups,
	},
};
module_platform_driver(goodix_fp_driver);

MODULE_DESCRIPTION("Goodix TEE Fingerprint Sensor Platform Driver");
MODULE_LICENSE("GPL");
