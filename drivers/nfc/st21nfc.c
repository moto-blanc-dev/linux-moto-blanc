// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics ST21NFC / ST54 I2C character device driver (/dev/st21nfc)
 *
 * Implements the ST21NFC userspace char/ioctl ABI used by Android's
 * hardware/st/nfc/st21nfc HAL and native NfcNci stack.
 */

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/irq.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define ST21NFC_DRIVER_VERSION		"2.2.0-mainline"
#define ST21NFC_MAX_BUFFER_SIZE		260
#define ST21NFC_IDLE_CHAR		0x7e
#define ST21NFC_WAKEUP_TIMEOUT_MS	500
#define ST21NFC_WRITE_RETRIES		3

#define ST21NFC_MAGIC			0xEA

/* Standard ioctl commands */
#define ST21NFC_GET_WAKEUP		_IO(ST21NFC_MAGIC, 0x01)
#define ST21NFC_PULSE_RESET		_IO(ST21NFC_MAGIC, 0x02)
#define ST21NFC_SET_POLARITY_RISING	_IO(ST21NFC_MAGIC, 0x03)
#define ST21NFC_SET_POLARITY_FALLING	_IO(ST21NFC_MAGIC, 0x04)
#define ST21NFC_SET_POLARITY_HIGH	_IO(ST21NFC_MAGIC, 0x05)
#define ST21NFC_SET_POLARITY_LOW	_IO(ST21NFC_MAGIC, 0x06)
#define ST21NFC_GET_POLARITY		_IO(ST21NFC_MAGIC, 0x07)
#define ST21NFC_RECOVERY		_IO(ST21NFC_MAGIC, 0x08)
#define ST21NFC_USE_ESE			_IOW(ST21NFC_MAGIC, 0x09, unsigned int)
#define ST21NFC_CLK_DISABLE_UNPREPARE	_IO(ST21NFC_MAGIC, 0x0A)
#define ST21NFC_CLK_ENABLE		_IO(ST21NFC_MAGIC, 0x11)
#define ST21NFC_CLK_DISABLE		_IO(ST21NFC_MAGIC, 0x12)
#define ST21NFC_CLK_STATE		_IO(ST21NFC_MAGIC, 0x13)
#define ST21NFC_ON_OFF			_IOR(ST21NFC_MAGIC, 0x14, unsigned int)
#define ST21NFC_ON_OFF_W		_IOW(ST21NFC_MAGIC, 0x14, unsigned int)

/* Legacy _IOR ioctl encodings used by AOSP/LineageOS hardware/st/nfc/st21nfc */
#define ST21NFC_LEGACY_GET_WAKEUP	_IOR(ST21NFC_MAGIC, 0x01, unsigned int)
#define ST21NFC_LEGACY_PULSE_RESET	_IOR(ST21NFC_MAGIC, 0x02, unsigned int)
#define ST21NFC_LEGACY_SET_POLARITY_RISING \
					_IOR(ST21NFC_MAGIC, 0x03, unsigned int)
#define ST21NFC_LEGACY_SET_POLARITY_FALLING \
					_IOR(ST21NFC_MAGIC, 0x04, unsigned int)
#define ST21NFC_LEGACY_SET_POLARITY_HIGH \
					_IOR(ST21NFC_MAGIC, 0x05, unsigned int)
#define ST21NFC_LEGACY_SET_POLARITY_LOW	_IOR(ST21NFC_MAGIC, 0x06, unsigned int)
#define ST21NFC_LEGACY_GET_POLARITY	_IOR(ST21NFC_MAGIC, 0x07, unsigned int)
#define ST21NFC_LEGACY_RECOVERY		_IOR(ST21NFC_MAGIC, 0x08, unsigned int)
#define ST21NFC_LEGACY_CLK_ENABLE	_IOR(ST21NFC_MAGIC, 0x11, unsigned int)
#define ST21NFC_LEGACY_CLK_DISABLE	_IOR(ST21NFC_MAGIC, 0x12, unsigned int)
#define ST21NFC_LEGACY_CLK_STATE	_IOR(ST21NFC_MAGIC, 0x13, unsigned int)

struct st21nfc_dev {
	struct i2c_client *client;
	struct miscdevice miscdev;

	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	struct mutex write_mutex;
	struct mutex irq_mutex;
	spinlock_t irq_enabled_lock;

	atomic_t opened;

	struct gpio_desc *gpiod_irq;
	struct gpio_desc *gpiod_reset;
	struct gpio_desc *gpiod_clkreq;
	struct clk *ref_clk;
	struct nvmem_cell *bob1_cell;

	u8 *read_buf;
	u8 *write_buf;

	unsigned int polarity_mode;
	bool irq_active_low;
	bool irq_attached;
	bool irq_enabled;
	bool irq_wake_enabled;
	bool clk_run;
};

static bool st21nfc_irq_is_active(struct st21nfc_dev *st21nfc_dev)
{
	int val = gpiod_get_value_cansleep(st21nfc_dev->gpiod_irq);

	if (val < 0)
		return false;

	return READ_ONCE(st21nfc_dev->irq_active_low) ? (val == 0) : (val != 0);
}

static void st21nfc_disable_irq_nosync(struct st21nfc_dev *st21nfc_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	if (st21nfc_dev->irq_enabled) {
		disable_irq_nosync(st21nfc_dev->client->irq);
		st21nfc_dev->irq_enabled = false;
	}
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);
}

static void st21nfc_enable_irq(struct st21nfc_dev *st21nfc_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	if (st21nfc_dev->irq_attached && !st21nfc_dev->irq_enabled) {
		st21nfc_dev->irq_enabled = true;
		enable_irq(st21nfc_dev->client->irq);
	}
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);
}

static irqreturn_t st21nfc_irq_handler(int irq, void *dev_id)
{
	struct st21nfc_dev *st21nfc_dev = dev_id;

	if (device_may_wakeup(&st21nfc_dev->client->dev))
		pm_wakeup_event(&st21nfc_dev->client->dev,
				ST21NFC_WAKEUP_TIMEOUT_MS);

	st21nfc_disable_irq_nosync(st21nfc_dev);
	wake_up_interruptible(&st21nfc_dev->read_wq);

	return IRQ_HANDLED;
}

static void st21nfc_free_irq_locked(struct st21nfc_dev *st21nfc_dev)
{
	unsigned long flags;

	if (!st21nfc_dev->irq_attached)
		return;

	free_irq(st21nfc_dev->client->irq, st21nfc_dev);

	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	st21nfc_dev->irq_attached = false;
	st21nfc_dev->irq_enabled = false;
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);
}

static int st21nfc_set_polarity_locked(struct st21nfc_dev *st21nfc_dev,
				       unsigned int mode)
{
	struct i2c_client *client = st21nfc_dev->client;
	unsigned long flags;
	int ret;

	st21nfc_free_irq_locked(st21nfc_dev);

	st21nfc_dev->polarity_mode = mode;
	WRITE_ONCE(st21nfc_dev->irq_active_low,
		   mode == IRQF_TRIGGER_FALLING || mode == IRQF_TRIGGER_LOW);

	ret = request_irq(client->irq, st21nfc_irq_handler,
			  mode | IRQF_NO_AUTOEN, client->name, st21nfc_dev);
	if (ret) {
		dev_err(&client->dev, "request_irq(%d, 0x%x) failed: %d\n",
			client->irq, mode, ret);
		return ret;
	}

	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	st21nfc_dev->irq_attached = true;
	st21nfc_dev->irq_enabled = false;
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);

	return 0;
}

static void st21nfc_pulse_reset_locked(struct st21nfc_dev *st21nfc_dev)
{
	/* Double reset pulse exits ST21NFC/ST54 Quick Boot mode */
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 0);
	msleep(20);
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 0);
	msleep(20);
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 1);
}

static int st21nfc_recovery_locked(struct st21nfc_dev *st21nfc_dev)
{
	bool was_attached = st21nfc_dev->irq_attached;
	int ret;

	st21nfc_free_irq_locked(st21nfc_dev);

	gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 0);
	usleep_range(10000, 11000);

	ret = gpiod_direction_output(st21nfc_dev->gpiod_irq, 1);
	if (ret) {
		dev_err(&st21nfc_dev->client->dev,
			"failed to switch irq gpio to output: %d\n", ret);
		gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 1);
		return ret;
	}

	gpiod_set_value_cansleep(st21nfc_dev->gpiod_irq, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 1);

	msleep(20);
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_irq, 0);
	msleep(20);
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_irq, 1);
	msleep(20);
	gpiod_set_value_cansleep(st21nfc_dev->gpiod_irq, 0);
	msleep(20);

	ret = gpiod_direction_input(st21nfc_dev->gpiod_irq);
	if (ret) {
		dev_err(&st21nfc_dev->client->dev,
			"failed to restore irq gpio to input: %d\n", ret);
		return ret;
	}

	if (was_attached)
		ret = st21nfc_set_polarity_locked(st21nfc_dev,
						  st21nfc_dev->polarity_mode);

	return ret;
}

static int st21nfc_clk_enable_locked(struct st21nfc_dev *st21nfc_dev)
{
	int ret;

	if (st21nfc_dev->clk_run)
		return 0;

	if (st21nfc_dev->ref_clk) {
		ret = clk_prepare_enable(st21nfc_dev->ref_clk);
		if (ret)
			return ret;
	}

	st21nfc_dev->clk_run = true;
	return 0;
}

static void st21nfc_clk_disable_locked(struct st21nfc_dev *st21nfc_dev)
{
	if (!st21nfc_dev->clk_run)
		return;

	if (st21nfc_dev->ref_clk)
		clk_disable_unprepare(st21nfc_dev->ref_clk);

	st21nfc_dev->clk_run = false;
}

static int st21nfc_bob1_set(struct st21nfc_dev *st21nfc_dev, u8 val)
{
	int ret;

	if (!st21nfc_dev->bob1_cell)
		return 0;

	ret = nvmem_cell_write(st21nfc_dev->bob1_cell, &val, sizeof(val));
	if (ret < 0)
		dev_err(&st21nfc_dev->client->dev,
			"failed to write nfc_bob1_cell (%u): %d\n", val, ret);

	return ret < 0 ? ret : 0;
}

static ssize_t st21nfc_dev_read(struct file *filp, char __user *buf,
				size_t count, loff_t *offset)
{
	struct st21nfc_dev *st21nfc_dev = container_of(filp->private_data,
						       struct st21nfc_dev,
						       miscdev);
	int ret;

	if (count == 0)
		return 0;

	if (count > ST21NFC_MAX_BUFFER_SIZE)
		count = ST21NFC_MAX_BUFFER_SIZE;

	mutex_lock(&st21nfc_dev->read_mutex);

	if (!st21nfc_irq_is_active(st21nfc_dev)) {
		memset(st21nfc_dev->read_buf, ST21NFC_IDLE_CHAR, count);
		ret = count;
	} else {
		ret = i2c_master_recv(st21nfc_dev->client,
				      st21nfc_dev->read_buf, count);
		if (ret < 0) {
			dev_err(&st21nfc_dev->client->dev,
				"i2c_master_recv failed: %d\n", ret);
			goto out_unlock;
		}
		if (ret > (int)count) {
			dev_err(&st21nfc_dev->client->dev,
				"i2c_master_recv returned %d > %zu\n",
				ret, count);
			ret = -EIO;
			goto out_unlock;
		}
	}

	if (copy_to_user(buf, st21nfc_dev->read_buf, ret))
		ret = -EFAULT;

out_unlock:
	mutex_unlock(&st21nfc_dev->read_mutex);
	return ret;
}

static ssize_t st21nfc_dev_write(struct file *filp, const char __user *buf,
				 size_t count, loff_t *offset)
{
	struct st21nfc_dev *st21nfc_dev = container_of(filp->private_data,
						       struct st21nfc_dev,
						       miscdev);
	int retry, ret = -EIO;

	if (count == 0)
		return 0;

	if (count > ST21NFC_MAX_BUFFER_SIZE)
		count = ST21NFC_MAX_BUFFER_SIZE;

	mutex_lock(&st21nfc_dev->write_mutex);

	if (copy_from_user(st21nfc_dev->write_buf, buf, count)) {
		ret = -EFAULT;
		goto out_unlock;
	}

	for (retry = 0; retry < ST21NFC_WRITE_RETRIES; retry++) {
		ret = i2c_master_send(st21nfc_dev->client,
				      st21nfc_dev->write_buf, count);
		if (ret == (int)count)
			break;
		if (retry + 1 < ST21NFC_WRITE_RETRIES)
			usleep_range(1000, 1100);
	}

	if (ret != (int)count) {
		dev_err(&st21nfc_dev->client->dev,
			"i2c_master_send returned %d instead of %zu\n",
			ret, count);
		ret = -EIO;
	}

out_unlock:
	mutex_unlock(&st21nfc_dev->write_mutex);
	return ret;
}

static int st21nfc_dev_open(struct inode *inode, struct file *filp)
{
	struct st21nfc_dev *st21nfc_dev = container_of(filp->private_data,
						       struct st21nfc_dev,
						       miscdev);
	int ret;

	if (atomic_cmpxchg(&st21nfc_dev->opened, 0, 1) != 0)
		return -EBUSY;

	mutex_lock(&st21nfc_dev->irq_mutex);
	ret = st21nfc_clk_enable_locked(st21nfc_dev);
	mutex_unlock(&st21nfc_dev->irq_mutex);
	if (ret) {
		atomic_set(&st21nfc_dev->opened, 0);
		return ret;
	}

	return 0;
}

static int st21nfc_dev_release(struct inode *inode, struct file *filp)
{
	struct st21nfc_dev *st21nfc_dev = container_of(filp->private_data,
						       struct st21nfc_dev,
						       miscdev);

	mutex_lock(&st21nfc_dev->irq_mutex);
	st21nfc_free_irq_locked(st21nfc_dev);
	st21nfc_clk_disable_locked(st21nfc_dev);
	mutex_unlock(&st21nfc_dev->irq_mutex);

	atomic_set(&st21nfc_dev->opened, 0);
	return 0;
}

static __poll_t st21nfc_dev_poll(struct file *filp, poll_table *wait)
{
	struct st21nfc_dev *st21nfc_dev = container_of(filp->private_data,
						       struct st21nfc_dev,
						       miscdev);
	__poll_t mask = 0;

	poll_wait(filp, &st21nfc_dev->read_wq, wait);

	mutex_lock(&st21nfc_dev->irq_mutex);
	if (st21nfc_irq_is_active(st21nfc_dev)) {
		st21nfc_disable_irq_nosync(st21nfc_dev);
		mask = EPOLLIN | EPOLLRDNORM;
	} else {
		st21nfc_enable_irq(st21nfc_dev);
	}
	mutex_unlock(&st21nfc_dev->irq_mutex);

	return mask;
}

static long st21nfc_dev_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	struct st21nfc_dev *st21nfc_dev = container_of(filp->private_data,
						       struct st21nfc_dev,
						       miscdev);
	u32 val;
	long ret = 0;

	if (_IOC_TYPE(cmd) != ST21NFC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case ST21NFC_GET_WAKEUP:
	case ST21NFC_LEGACY_GET_WAKEUP:
		ret = st21nfc_irq_is_active(st21nfc_dev) ? 1 : 0;
		break;

	case ST21NFC_PULSE_RESET:
	case ST21NFC_LEGACY_PULSE_RESET:
		mutex_lock(&st21nfc_dev->irq_mutex);
		st21nfc_pulse_reset_locked(st21nfc_dev);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_SET_POLARITY_RISING:
	case ST21NFC_LEGACY_SET_POLARITY_RISING:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_set_polarity_locked(st21nfc_dev,
						  IRQF_TRIGGER_RISING);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_SET_POLARITY_FALLING:
	case ST21NFC_LEGACY_SET_POLARITY_FALLING:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_set_polarity_locked(st21nfc_dev,
						  IRQF_TRIGGER_FALLING);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_SET_POLARITY_HIGH:
	case ST21NFC_LEGACY_SET_POLARITY_HIGH:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_set_polarity_locked(st21nfc_dev,
						  IRQF_TRIGGER_HIGH);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_SET_POLARITY_LOW:
	case ST21NFC_LEGACY_SET_POLARITY_LOW:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_set_polarity_locked(st21nfc_dev,
						  IRQF_TRIGGER_LOW);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_GET_POLARITY:
	case ST21NFC_LEGACY_GET_POLARITY:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_dev->polarity_mode;
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_RECOVERY:
	case ST21NFC_LEGACY_RECOVERY:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_recovery_locked(st21nfc_dev);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_USE_ESE:
		if (get_user(val, (u32 __user *)arg))
			return -EFAULT;
		ret = 0;
		break;

	case ST21NFC_CLK_ENABLE:
	case ST21NFC_LEGACY_CLK_ENABLE:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_clk_enable_locked(st21nfc_dev);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_CLK_DISABLE:
	case ST21NFC_LEGACY_CLK_DISABLE:
	case ST21NFC_CLK_DISABLE_UNPREPARE:
		mutex_lock(&st21nfc_dev->irq_mutex);
		st21nfc_clk_disable_locked(st21nfc_dev);
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_CLK_STATE:
	case ST21NFC_LEGACY_CLK_STATE:
		mutex_lock(&st21nfc_dev->irq_mutex);
		ret = st21nfc_dev->clk_run ? 1 : 0;
		mutex_unlock(&st21nfc_dev->irq_mutex);
		break;

	case ST21NFC_ON_OFF:
	case ST21NFC_ON_OFF_W:
		if (get_user(val, (u32 __user *)arg))
			return -EFAULT;
		ret = st21nfc_bob1_set(st21nfc_dev, (u8)val);
		break;

	default:
		dev_dbg(&st21nfc_dev->client->dev, "unknown ioctl 0x%x\n", cmd);
		ret = -ENOTTY;
		break;
	}

	return ret;
}

static const struct file_operations st21nfc_dev_fops = {
	.owner = THIS_MODULE,
	.read = st21nfc_dev_read,
	.write = st21nfc_dev_write,
	.open = st21nfc_dev_open,
	.release = st21nfc_dev_release,
	.poll = st21nfc_dev_poll,
	.unlocked_ioctl = st21nfc_dev_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t i2c_addr_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct st21nfc_dev *st21nfc_dev = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%02x\n", st21nfc_dev->client->addr);
}
static DEVICE_ATTR_RO(i2c_addr);

static ssize_t version_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%s\n", ST21NFC_DRIVER_VERSION);
}
static DEVICE_ATTR_RO(version);

static struct attribute *st21nfc_attrs[] = {
	&dev_attr_i2c_addr.attr,
	&dev_attr_version.attr,
	NULL,
};
ATTRIBUTE_GROUPS(st21nfc);

static int st21nfc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct st21nfc_dev *st21nfc_dev;
	int irq, ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -ENODEV, "I2C_FUNC_I2C required\n");

	st21nfc_dev = devm_kzalloc_obj(dev, *st21nfc_dev);
	if (!st21nfc_dev)
		return -ENOMEM;

	st21nfc_dev->read_buf = devm_kmalloc(dev, ST21NFC_MAX_BUFFER_SIZE,
					     GFP_KERNEL);
	st21nfc_dev->write_buf = devm_kmalloc(dev, ST21NFC_MAX_BUFFER_SIZE,
					      GFP_KERNEL);
	if (!st21nfc_dev->read_buf || !st21nfc_dev->write_buf)
		return -ENOMEM;

	st21nfc_dev->client = client;
	st21nfc_dev->polarity_mode = IRQF_TRIGGER_RISING;
	atomic_set(&st21nfc_dev->opened, 0);
	init_waitqueue_head(&st21nfc_dev->read_wq);
	mutex_init(&st21nfc_dev->read_mutex);
	mutex_init(&st21nfc_dev->write_mutex);
	mutex_init(&st21nfc_dev->irq_mutex);
	spin_lock_init(&st21nfc_dev->irq_enabled_lock);

	st21nfc_dev->gpiod_irq = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(st21nfc_dev->gpiod_irq))
		return dev_err_probe(dev, PTR_ERR(st21nfc_dev->gpiod_irq),
				     "failed to request irq-gpios\n");

	st21nfc_dev->gpiod_reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(st21nfc_dev->gpiod_reset))
		return dev_err_probe(dev, PTR_ERR(st21nfc_dev->gpiod_reset),
				     "failed to request reset-gpios\n");

	st21nfc_dev->gpiod_clkreq = devm_gpiod_get_optional(dev, "clkreq",
							    GPIOD_IN);
	if (IS_ERR(st21nfc_dev->gpiod_clkreq))
		return dev_err_probe(dev, PTR_ERR(st21nfc_dev->gpiod_clkreq),
				     "failed to request clkreq-gpios\n");

	st21nfc_dev->ref_clk = devm_clk_get_optional(dev, "nfc_ref_clk");
	if (IS_ERR(st21nfc_dev->ref_clk))
		return dev_err_probe(dev, PTR_ERR(st21nfc_dev->ref_clk),
				     "failed to get nfc_ref_clk\n");

	st21nfc_dev->bob1_cell = devm_nvmem_cell_get(dev, "nfc_bob1_cell");
	if (IS_ERR(st21nfc_dev->bob1_cell)) {
		ret = PTR_ERR(st21nfc_dev->bob1_cell);
		if (ret == -ENOENT || ret == -ENOSYS || ret == -EOPNOTSUPP) {
			st21nfc_dev->bob1_cell = NULL;
		} else {
			return dev_err_probe(dev, ret,
					     "failed to get nfc_bob1_cell\n");
		}
	}

	irq = gpiod_to_irq(st21nfc_dev->gpiod_irq);
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to map irq gpio\n");
	client->irq = irq;

	st21nfc_dev->miscdev.minor = MISC_DYNAMIC_MINOR;
	st21nfc_dev->miscdev.name = "st21nfc";
	st21nfc_dev->miscdev.fops = &st21nfc_dev_fops;
	st21nfc_dev->miscdev.parent = dev;

	i2c_set_clientdata(client, st21nfc_dev);

	ret = misc_register(&st21nfc_dev->miscdev);
	if (ret)
		return dev_err_probe(dev, ret, "misc_register failed\n");

	device_init_wakeup(dev, true);

	dev_info(dev, "ST21NFC char driver ready (/dev/st21nfc, addr=0x%02x, irq=%d, clk=%lu Hz)\n",
		 client->addr, client->irq,
		 st21nfc_dev->ref_clk ? clk_get_rate(st21nfc_dev->ref_clk) : 0);
	return 0;
}

static void st21nfc_remove(struct i2c_client *client)
{
	struct st21nfc_dev *st21nfc_dev = i2c_get_clientdata(client);

	device_init_wakeup(&client->dev, false);
	misc_deregister(&st21nfc_dev->miscdev);

	mutex_lock(&st21nfc_dev->irq_mutex);
	st21nfc_free_irq_locked(st21nfc_dev);
	st21nfc_clk_disable_locked(st21nfc_dev);
	mutex_unlock(&st21nfc_dev->irq_mutex);
}

static int st21nfc_suspend(struct device *dev)
{
	struct st21nfc_dev *st21nfc_dev = dev_get_drvdata(dev);

	mutex_lock(&st21nfc_dev->irq_mutex);
	if (device_may_wakeup(dev) && st21nfc_dev->irq_attached &&
	    st21nfc_dev->irq_enabled) {
		if (!enable_irq_wake(st21nfc_dev->client->irq))
			st21nfc_dev->irq_wake_enabled = true;
	}
	mutex_unlock(&st21nfc_dev->irq_mutex);

	return 0;
}

static int st21nfc_resume(struct device *dev)
{
	struct st21nfc_dev *st21nfc_dev = dev_get_drvdata(dev);

	mutex_lock(&st21nfc_dev->irq_mutex);
	if (st21nfc_dev->irq_wake_enabled) {
		disable_irq_wake(st21nfc_dev->client->irq);
		st21nfc_dev->irq_wake_enabled = false;
	}
	mutex_unlock(&st21nfc_dev->irq_mutex);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(st21nfc_pm_ops, st21nfc_suspend,
				st21nfc_resume);

static const struct i2c_device_id st21nfc_id[] = {
	{ "st21nfc" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st21nfc_id);

static const struct of_device_id st21nfc_of_match[] = {
	{ .compatible = "st,st21nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, st21nfc_of_match);

static struct i2c_driver st21nfc_driver = {
	.id_table = st21nfc_id,
	.probe = st21nfc_probe,
	.remove = st21nfc_remove,
	.driver = {
		.name = "st21nfc",
		.of_match_table = st21nfc_of_match,
		.dev_groups = st21nfc_groups,
		.pm = pm_sleep_ptr(&st21nfc_pm_ops),
	},
};
module_i2c_driver(st21nfc_driver);

MODULE_DESCRIPTION("STMicroelectronics ST21NFC/ST54 I2C char driver");
MODULE_LICENSE("GPL");
