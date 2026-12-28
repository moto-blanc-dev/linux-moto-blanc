// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW95016A 16-Channel I2C GPIO Expander Driver
 *
 * Preserves existing bootloader pin configuration on probe without issuing
 * a software reset, synchronizing direction/output state from hardware.
 */

#include <linux/bitops.h>
#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/regmap.h>

/* Register addresses */
#define AW95016A_P0DI		0x00	/* Port 0 Data Input */
#define AW95016A_P1DI		0x01	/* Port 1 Data Input */
#define AW95016A_P0DO		0x02	/* Port 0 Data Output */
#define AW95016A_P1DO		0x03	/* Port 1 Data Output */
#define AW95016A_P0INVEN	0x04	/* Port 0 Input Invert Enable */
#define AW95016A_P1INVEN	0x05	/* Port 1 Input Invert Enable */
#define AW95016A_P0DIR		0x06	/* Port 0 Direction (1=OUT, 0=IN) */
#define AW95016A_P1DIR		0x07	/* Port 1 Direction (1=OUT, 0=IN) */
#define AW95016A_P0DSR1		0x08	/* Port 0 Drive Strength 1 */
#define AW95016A_P0DSR2		0x09	/* Port 0 Drive Strength 2 */
#define AW95016A_P1DSR1		0x0A	/* Port 1 Drive Strength 1 */
#define AW95016A_P1DSR2		0x0B	/* Port 1 Drive Strength 2 */
#define AW95016A_P0LEN		0x0C	/* Port 0 Latch Enable */
#define AW95016A_P1LEN		0x0D	/* Port 1 Latch Enable */
#define AW95016A_P0PEN		0x0E	/* Port 0 Pull Enable */
#define AW95016A_P1PEN		0x0F	/* Port 1 Pull Enable */
#define AW95016A_P0PMD		0x10	/* Port 0 Pull Mode (1=PU, 0=PD) */
#define AW95016A_P1PMD		0x11	/* Port 1 Pull Mode (1=PU, 0=PD) */
#define AW95016A_P0MSK		0x12	/* Port 0 Interrupt Mask */
#define AW95016A_P1MSK		0x13	/* Port 1 Interrupt Mask */
#define AW95016A_P0INTST	0x14	/* Port 0 Interrupt Status */
#define AW95016A_P1INTST	0x15	/* Port 1 Interrupt Status */
#define AW95016A_P0DOMD		0x16	/* Port 0 Output Mode (1=OD, 0=PP) */
#define AW95016A_P1DOMD		0x17	/* Port 1 Output Mode (1=OD, 0=PP) */
#define AW95016A_GGCR		0x1A	/* GPIO Global Control */
#define AW95016A_STATE		0x60	/* Power Status */
#define AW95016A_GCR2		0x61	/* Global Control 2 */
#define AW95016A_RESET		0x70	/* Reset / Chip ID */

#define AW95016A_GGCR_EGC_MASK	0x03
#define AW95016A_CHIP_ID	0x80
#define AW95016A_MAX_GPIO	16

struct aw95016a_reg_pair {
	u8 port0;
	u8 port1;
};

#define AW95016A_REG_PAIR(p0, p1) { .port0 = (p0), .port1 = (p1) }

static const struct aw95016a_reg_pair aw95016a_regs_input =
	AW95016A_REG_PAIR(AW95016A_P0DI, AW95016A_P1DI);
static const struct aw95016a_reg_pair aw95016a_regs_output =
	AW95016A_REG_PAIR(AW95016A_P0DO, AW95016A_P1DO);
static const struct aw95016a_reg_pair aw95016a_regs_direction =
	AW95016A_REG_PAIR(AW95016A_P0DIR, AW95016A_P1DIR);
static const struct aw95016a_reg_pair aw95016a_regs_pull_enable =
	AW95016A_REG_PAIR(AW95016A_P0PEN, AW95016A_P1PEN);
static const struct aw95016a_reg_pair aw95016a_regs_pull_mode =
	AW95016A_REG_PAIR(AW95016A_P0PMD, AW95016A_P1PMD);
static const struct aw95016a_reg_pair aw95016a_regs_output_mode =
	AW95016A_REG_PAIR(AW95016A_P0DOMD, AW95016A_P1DOMD);
static const struct aw95016a_reg_pair aw95016a_regs_irq_mask =
	AW95016A_REG_PAIR(AW95016A_P0MSK, AW95016A_P1MSK);
static const struct aw95016a_reg_pair aw95016a_regs_irq_status =
	AW95016A_REG_PAIR(AW95016A_P0INTST, AW95016A_P1INTST);

struct aw95016a_chip {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_chip gc;
	struct mutex lock;

	u8 reg_direction[2];
	u8 reg_output[2];
	u8 reg_irq_mask[2];
};

static const struct regmap_config aw95016a_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW95016A_RESET,
	.cache_type = REGCACHE_NONE,
};

static int aw95016a_read_port(struct aw95016a_chip *chip,
			      struct aw95016a_reg_pair regs,
			      unsigned int port, u8 *val)
{
	unsigned int tmp;
	int ret;

	ret = regmap_read(chip->regmap, port ? regs.port1 : regs.port0, &tmp);
	if (!ret)
		*val = tmp;
	return ret;
}

static int aw95016a_update_port(struct aw95016a_chip *chip,
				struct aw95016a_reg_pair regs,
				unsigned int port, u8 mask, u8 val)
{
	return regmap_update_bits(chip->regmap, port ? regs.port1 : regs.port0,
				  mask, val);
}

static int aw95016a_gpio_direction_input(struct gpio_chip *gc, unsigned int pin)
{
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int port = pin / 8;
	unsigned int bit = pin % 8;
	int ret;

	mutex_lock(&chip->lock);
	ret = aw95016a_update_port(chip, aw95016a_regs_direction, port,
				   BIT(bit), 0);
	if (!ret)
		chip->reg_direction[port] &= ~BIT(bit);
	mutex_unlock(&chip->lock);

	return ret;
}

static int aw95016a_gpio_direction_output(struct gpio_chip *gc,
					  unsigned int pin, int value)
{
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int port = pin / 8;
	unsigned int bit = pin % 8;
	int ret;

	mutex_lock(&chip->lock);

	ret = aw95016a_update_port(chip, aw95016a_regs_output, port,
				   BIT(bit), value ? BIT(bit) : 0);
	if (ret)
		goto out;

	if (value)
		chip->reg_output[port] |= BIT(bit);
	else
		chip->reg_output[port] &= ~BIT(bit);

	ret = aw95016a_update_port(chip, aw95016a_regs_direction, port,
				   BIT(bit), BIT(bit));
	if (!ret)
		chip->reg_direction[port] |= BIT(bit);

out:
	mutex_unlock(&chip->lock);
	return ret;
}

static int aw95016a_gpio_get(struct gpio_chip *gc, unsigned int pin)
{
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int port = pin / 8;
	unsigned int bit = pin % 8;
	u8 val;
	int ret;

	mutex_lock(&chip->lock);
	ret = aw95016a_read_port(chip, aw95016a_regs_input, port, &val);
	mutex_unlock(&chip->lock);

	if (ret)
		return ret;

	return !!(val & BIT(bit));
}

static int aw95016a_gpio_set(struct gpio_chip *gc, unsigned int pin, int value)
{
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int port = pin / 8;
	unsigned int bit = pin % 8;
	int ret;

	mutex_lock(&chip->lock);
	ret = aw95016a_update_port(chip, aw95016a_regs_output, port,
				   BIT(bit), value ? BIT(bit) : 0);
	if (!ret) {
		if (value)
			chip->reg_output[port] |= BIT(bit);
		else
			chip->reg_output[port] &= ~BIT(bit);
	}
	mutex_unlock(&chip->lock);

	return ret;
}

static int aw95016a_gpio_get_direction(struct gpio_chip *gc, unsigned int pin)
{
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int port = pin / 8;
	unsigned int bit = pin % 8;

	return (chip->reg_direction[port] & BIT(bit)) ?
		GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int aw95016a_gpio_set_config(struct gpio_chip *gc, unsigned int pin,
				    unsigned long config)
{
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int port = pin / 8;
	unsigned int bit = pin % 8;
	enum pin_config_param param = pinconf_to_config_param(config);
	int ret;

	mutex_lock(&chip->lock);

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		ret = aw95016a_update_port(chip, aw95016a_regs_pull_enable,
					   port, BIT(bit), 0);
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		ret = aw95016a_update_port(chip, aw95016a_regs_pull_mode,
					   port, BIT(bit), BIT(bit));
		if (!ret)
			ret = aw95016a_update_port(chip, aw95016a_regs_pull_enable,
						   port, BIT(bit), BIT(bit));
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		ret = aw95016a_update_port(chip, aw95016a_regs_pull_mode,
					   port, BIT(bit), 0);
		if (!ret)
			ret = aw95016a_update_port(chip, aw95016a_regs_pull_enable,
						   port, BIT(bit), BIT(bit));
		break;
	case PIN_CONFIG_DRIVE_OPEN_DRAIN:
		ret = aw95016a_update_port(chip, aw95016a_regs_output_mode,
					   port, BIT(bit), BIT(bit));
		break;
	case PIN_CONFIG_DRIVE_PUSH_PULL:
		ret = aw95016a_update_port(chip, aw95016a_regs_output_mode,
					   port, BIT(bit), 0);
		break;
	default:
		ret = -ENOTSUPP;
		break;
	}

	mutex_unlock(&chip->lock);
	return ret;
}

static void aw95016a_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);

	chip->reg_irq_mask[pin / 8] |= BIT(pin % 8);
	gpiochip_disable_irq(gc, pin);
}

static void aw95016a_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct aw95016a_chip *chip = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);

	gpiochip_enable_irq(gc, pin);
	chip->reg_irq_mask[pin / 8] &= ~BIT(pin % 8);
}

static void aw95016a_irq_bus_lock(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct aw95016a_chip *chip = gpiochip_get_data(gc);

	mutex_lock(&chip->lock);
}

static void aw95016a_irq_bus_sync_unlock(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct aw95016a_chip *chip = gpiochip_get_data(gc);

	regmap_write(chip->regmap, AW95016A_P0MSK, chip->reg_irq_mask[0]);
	regmap_write(chip->regmap, AW95016A_P1MSK, chip->reg_irq_mask[1]);
	mutex_unlock(&chip->lock);
}

static const struct irq_chip aw95016a_irq_chip = {
	.name = "aw95016a-irq",
	.irq_mask = aw95016a_irq_mask,
	.irq_unmask = aw95016a_irq_unmask,
	.irq_bus_lock = aw95016a_irq_bus_lock,
	.irq_bus_sync_unlock = aw95016a_irq_bus_sync_unlock,
	.flags = IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static irqreturn_t aw95016a_irq_handler(int irq, void *data)
{
	struct aw95016a_chip *chip = data;
	u8 pending[2], dummy;
	unsigned int port, bit;

	if (aw95016a_read_port(chip, aw95016a_regs_irq_status, 0, &pending[0]) ||
	    aw95016a_read_port(chip, aw95016a_regs_irq_status, 1, &pending[1]))
		return IRQ_NONE;

	if (!pending[0] && !pending[1])
		return IRQ_NONE;

	aw95016a_read_port(chip, aw95016a_regs_input, 0, &dummy);
	aw95016a_read_port(chip, aw95016a_regs_input, 1, &dummy);

	for (port = 0; port < 2; port++) {
		for (bit = 0; bit < 8; bit++) {
			if (pending[port] & BIT(bit))
				handle_nested_irq(irq_find_mapping(
					chip->gc.irq.domain, port * 8 + bit));
		}
	}

	return IRQ_HANDLED;
}

static int aw95016a_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw95016a_chip *chip;
	unsigned int chip_id;
	u8 input[2];
	u32 val;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	mutex_init(&chip->lock);
	i2c_set_clientdata(client, chip);

	chip->regmap = devm_regmap_init_i2c(client, &aw95016a_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "Failed to initialize regmap\n");

	ret = regmap_read(chip->regmap, AW95016A_RESET, &chip_id);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read chip ID\n");

	if (chip_id != AW95016A_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "Unexpected chip ID 0x%02x (expected 0x%02x)\n",
				     chip_id, AW95016A_CHIP_ID);

	/* Sync existing hardware/bootloader state without issuing a reset */
	ret = aw95016a_read_port(chip, aw95016a_regs_direction, 0, &chip->reg_direction[0]) ?:
	      aw95016a_read_port(chip, aw95016a_regs_direction, 1, &chip->reg_direction[1]) ?:
	      aw95016a_read_port(chip, aw95016a_regs_output, 0, &chip->reg_output[0]) ?:
	      aw95016a_read_port(chip, aw95016a_regs_output, 1, &chip->reg_output[1]) ?:
	      aw95016a_read_port(chip, aw95016a_regs_input, 0, &input[0]) ?:
	      aw95016a_read_port(chip, aw95016a_regs_input, 1, &input[1]) ?:
	      aw95016a_read_port(chip, aw95016a_regs_irq_mask, 0, &chip->reg_irq_mask[0]) ?:
	      aw95016a_read_port(chip, aw95016a_regs_irq_mask, 1, &chip->reg_irq_mask[1]);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to sync GPIO state\n");

	if (!device_property_read_u32(dev, "awinic,edge-control", &val) && val <= 3)
		regmap_update_bits(chip->regmap, AW95016A_GGCR,
				   AW95016A_GGCR_EGC_MASK, val);

	chip->gc.label = dev_name(dev);
	chip->gc.parent = dev;
	chip->gc.owner = THIS_MODULE;
	chip->gc.base = -1;
	chip->gc.ngpio = AW95016A_MAX_GPIO;
	chip->gc.can_sleep = true;
	chip->gc.direction_input = aw95016a_gpio_direction_input;
	chip->gc.direction_output = aw95016a_gpio_direction_output;
	chip->gc.get = aw95016a_gpio_get;
	chip->gc.set = aw95016a_gpio_set;
	chip->gc.get_direction = aw95016a_gpio_get_direction;
	chip->gc.set_config = aw95016a_gpio_set_config;

	if (client->irq > 0) {
		struct gpio_irq_chip *girq = &chip->gc.irq;

		gpio_irq_chip_set_chip(girq, &aw95016a_irq_chip);
		girq->parent_handler = NULL;
		girq->num_parents = 0;
		girq->parents = NULL;
		girq->default_type = IRQ_TYPE_NONE;
		girq->handler = handle_simple_irq;
		girq->threaded = true;

		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						aw95016a_irq_handler,
						IRQF_TRIGGER_LOW | IRQF_ONESHOT,
						"aw95016a", chip);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to request IRQ\n");
	}

	ret = devm_gpiochip_add_data(dev, &chip->gc, chip);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register gpiochip\n");

	dev_info(dev, "AW95016A (ID 0x%02x) synced: DIR=0x%02x%02x OUT=0x%02x%02x IN=0x%02x%02x\n",
		 chip_id, chip->reg_direction[1], chip->reg_direction[0],
		 chip->reg_output[1], chip->reg_output[0], input[1], input[0]);

	return 0;
}

static const struct of_device_id aw95016a_of_match[] = {
	{ .compatible = "awinic,aw95016a" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw95016a_of_match);

static const struct i2c_device_id aw95016a_id[] = {
	{ "aw95016a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw95016a_id);

static struct i2c_driver aw95016a_driver = {
	.driver = {
		.name = "aw95016a-gpio",
		.of_match_table = aw95016a_of_match,
	},
	.probe = aw95016a_probe,
	.id_table = aw95016a_id,
};
module_i2c_driver(aw95016a_driver);

MODULE_DESCRIPTION("Awinic AW95016A 16-Channel I2C GPIO Expander Driver");
MODULE_LICENSE("GPL");
