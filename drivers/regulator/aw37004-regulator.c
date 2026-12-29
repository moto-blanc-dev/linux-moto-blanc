// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW37004 / Willsemi WL28661D 4-Channel Camera LDO Regulator Driver
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

#define AW37004_REG_CHIP_REV		0x00
#define AW37004_REG_CURRENT_LIMIT	0x01
#define AW37004_REG_DISCHARGE		0x02
#define AW37004_REG_LDO1_VOUT		0x03
#define AW37004_REG_LDO2_VOUT		0x04
#define AW37004_REG_LDO3_VOUT		0x05
#define AW37004_REG_LDO4_VOUT		0x06
#define AW37004_REG_LDO1_LDO2_SEQ	0x0a
#define AW37004_REG_LDO3_LDO4_SEQ	0x0b
#define AW37004_REG_LDO_EN		0x0e
#define AW37004_REG_SEQ_STATUS		0x0f
#define AW37004_REG_CHIP_REV2		0x19

#define AW37004_CHIP_ID_COMMON		0x00
#define AW37004_CHIP_ID2_AW37004	0x04
#define WL28661D_CHIP_ID		0x33

#define AW37004_N_VOLTAGES		256
#define AW37004_VSEL_MASK		0xff
#define AW37004_DISCHARGE_ALL_EN	0x8f

enum aw37004_regulators {
	AW37004_REGULATOR_LDO1 = 0,
	AW37004_REGULATOR_LDO2,
	AW37004_REGULATOR_LDO3,
	AW37004_REGULATOR_LDO4,
	AW37004_MAX_REGULATORS,
};

struct aw37004 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *cs_gpio;
	struct gpio_desc *vin1_gpio;
	struct regulator_dev *rdev[AW37004_MAX_REGULATORS];
};

static const struct regmap_range aw37004_writeable_ranges[] = {
	regmap_reg_range(AW37004_REG_CURRENT_LIMIT, AW37004_REG_SEQ_STATUS),
};

static const struct regmap_range aw37004_readable_ranges[] = {
	regmap_reg_range(AW37004_REG_CHIP_REV, AW37004_REG_CHIP_REV2),
};

static const struct regmap_range aw37004_volatile_ranges[] = {
	regmap_reg_range(AW37004_REG_CURRENT_LIMIT, AW37004_REG_SEQ_STATUS),
};

static const struct regmap_access_table aw37004_writeable_table = {
	.yes_ranges = aw37004_writeable_ranges,
	.n_yes_ranges = ARRAY_SIZE(aw37004_writeable_ranges),
};

static const struct regmap_access_table aw37004_readable_table = {
	.yes_ranges = aw37004_readable_ranges,
	.n_yes_ranges = ARRAY_SIZE(aw37004_readable_ranges),
};

static const struct regmap_access_table aw37004_volatile_table = {
	.yes_ranges = aw37004_volatile_ranges,
	.n_yes_ranges = ARRAY_SIZE(aw37004_volatile_ranges),
};

static const struct regmap_config aw37004_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW37004_REG_CHIP_REV2,
	.wr_table = &aw37004_writeable_table,
	.rd_table = &aw37004_readable_table,
	.volatile_table = &aw37004_volatile_table,
};

static const struct regulator_ops aw37004_regl_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

#define AW37004_REGL_DESC(_id, _name, _supply, _min_uV, _uV_step)	\
	[AW37004_REGULATOR_##_id] = {					\
		.name = #_name,						\
		.supply_name = _supply,					\
		.id = AW37004_REGULATOR_##_id,				\
		.of_match = of_match_ptr(#_name),			\
		.regulators_node = of_match_ptr("regulators"),		\
		.ops = &aw37004_regl_ops,				\
		.n_voltages = AW37004_N_VOLTAGES,			\
		.min_uV = _min_uV,					\
		.uV_step = _uV_step,					\
		.linear_min_sel = 0,					\
		.vsel_reg = AW37004_REG_##_id##_VOUT,			\
		.vsel_mask = AW37004_VSEL_MASK,				\
		.enable_reg = AW37004_REG_LDO_EN,			\
		.enable_mask = BIT(AW37004_REGULATOR_##_id),		\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
	}

static const struct regulator_desc aw37004_regls_desc[AW37004_MAX_REGULATORS] = {
	AW37004_REGL_DESC(LDO1, ldo1, "vin1", 600000, 6000),
	AW37004_REGL_DESC(LDO2, ldo2, "vin1", 600000, 6000),
	AW37004_REGL_DESC(LDO3, ldo3, "vin2", 1200000, 12500),
	AW37004_REGL_DESC(LDO4, ldo4, "vin2", 1200000, 12500),
};

static int aw37004_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw37004 *chip;
	unsigned int chip_id = 0, chip_id2 = 0;
	u32 init_val = 0;
	int id, ret;
	static const struct reg_sequence init_seq[] = {
		{ AW37004_REG_CURRENT_LIMIT, 0x00 },
		{ AW37004_REG_LDO1_LDO2_SEQ, 0x00 },
		{ AW37004_REG_LDO3_LDO4_SEQ, 0x00 },
		{ AW37004_REG_SEQ_STATUS, 0x00 },
		{ AW37004_REG_DISCHARGE, AW37004_DISCHARGE_ALL_EN },
		{ AW37004_REG_LDO1_VOUT, 0x64 }, /* 1.20V */
		{ AW37004_REG_LDO2_VOUT, 0x64 }, /* 1.20V */
		{ AW37004_REG_LDO3_VOUT, 0x80 }, /* 2.80V */
		{ AW37004_REG_LDO4_VOUT, 0x80 }, /* 2.80V */
	};

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	i2c_set_clientdata(client, chip);

	chip->cs_gpio = devm_gpiod_get_optional(dev, "cs", GPIOD_OUT_LOW);
	if (IS_ERR(chip->cs_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->cs_gpio),
				     "failed to get cs gpio\n");

	chip->vin1_gpio = devm_gpiod_get_optional(dev, "vin1", GPIOD_OUT_HIGH);
	if (IS_ERR(chip->vin1_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->vin1_gpio),
				     "failed to get vin1 gpio\n");

	if (chip->cs_gpio || chip->vin1_gpio)
		usleep_range(10000, 12000);

	of_property_read_u32(dev->of_node, "init-value", &init_val);

	chip->regmap = devm_regmap_init_i2c(client, &aw37004_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "failed to allocate regmap\n");

	ret = regmap_read(chip->regmap, AW37004_REG_CHIP_REV, &chip_id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip rev\n");

	switch (chip_id) {
	case AW37004_CHIP_ID_COMMON:
		ret = regmap_read(chip->regmap, AW37004_REG_CHIP_REV2, &chip_id2);
		if (!ret && chip_id2 == AW37004_CHIP_ID2_AW37004)
			dev_info(dev, "detected AW37004 (rev=0x%02x rev2=0x%02x)\n",
				 chip_id, chip_id2);
		else
			dev_info(dev, "detected AW37004-compatible PMIC (rev=0x%02x rev2=0x%02x)\n",
				 chip_id, chip_id2);
		break;
	case WL28661D_CHIP_ID:
		dev_info(dev, "detected WL28661D (rev=0x%02x)\n", chip_id);
		break;
	default:
		dev_err(dev, "unexpected chip rev 0x%02x\n", chip_id);
		return -ENODEV;
	}

	ret = regmap_write(chip->regmap, AW37004_REG_LDO_EN, init_val & 0x0f);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init LDO enable\n");

	ret = regmap_multi_reg_write(chip->regmap, init_seq, ARRAY_SIZE(init_seq));
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize registers\n");

	for (id = 0; id < AW37004_MAX_REGULATORS; id++) {
		struct regulator_config config = {
			.dev = dev,
			.regmap = chip->regmap,
			.driver_data = chip,
		};

		chip->rdev[id] = devm_regulator_register(dev,
							 &aw37004_regls_desc[id],
							 &config);
		if (IS_ERR(chip->rdev[id]))
			return dev_err_probe(dev, PTR_ERR(chip->rdev[id]),
					     "failed to register %s\n",
					     aw37004_regls_desc[id].name);
	}

	return 0;
}

static void aw37004_i2c_shutdown(struct i2c_client *client)
{
	struct aw37004 *chip = i2c_get_clientdata(client);

	if (chip && chip->regmap)
		regmap_write(chip->regmap, AW37004_REG_LDO_EN, 0x00);
}

static const struct of_device_id aw37004_of_match[] = {
	{ .compatible = "awinic,aw37004" },
	{ .compatible = "willsemi,wl28661d" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw37004_of_match);

static const struct i2c_device_id aw37004_i2c_id[] = {
	{ "aw37004", 0 },
	{ "wl28661d", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw37004_i2c_id);

static struct i2c_driver aw37004_regulator_driver = {
	.driver = {
		.name = "aw37004-regulator",
		.of_match_table = aw37004_of_match,
	},
	.probe = aw37004_i2c_probe,
	.shutdown = aw37004_i2c_shutdown,
	.id_table = aw37004_i2c_id,
};
module_i2c_driver(aw37004_regulator_driver);

MODULE_DESCRIPTION("Awinic AW37004 / Willsemi WL28661D 4-Channel LDO Regulator Driver");
MODULE_LICENSE("GPL");
