// SPDX-License-Identifier: GPL-2.0-only
/*
 * SGMicro SGM37604A 4-string white LED backlight driver
 *
 * The SGM37604A is a 12-bit I2C backlight controller.  Brightness is split
 * across 0x1a (low nibble) and 0x19 (high byte); 0x10 gates the four current
 * sinks and the device enable; 0x11 selects the dimming mode.
 */

#include <linux/backlight.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>

#define SGM37604A_REG_ENABLE		0x10
#define SGM37604A_REG_MODE		0x11
#define SGM37604A_REG_BRIGHTNESS_MSB	0x19
#define SGM37604A_REG_BRIGHTNESS_LSB	0x1a
#define SGM37604A_REG_CURRENT		0x1b

#define SGM37604A_MAX_BRIGHTNESS	4095
#define SGM37604A_STARTUP_DELAY_MS	10

/* 0x11 = I2C x PWM dimming, ramp disabled, vendor reserved bits. */
#define SGM37604A_MODE			0x65
#define SGM37604A_DEV_EN		BIT(0)
/* LED4_EN at bit4 through LED1_EN at bit1. */
#define SGM37604A_SINK_MASK		GENMASK(4, 1)
/* The POR state enables all four LED strings. */
#define SGM37604A_POR_SINK_MASK		SGM37604A_SINK_MASK

struct sgm37604a {
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	bool hw_enabled;
	bool dev_enabled;
	u8 sink_mask;
};

static bool sgm37604a_reg_accessible(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case SGM37604A_REG_ENABLE:
	case SGM37604A_REG_MODE:
	case SGM37604A_REG_BRIGHTNESS_MSB:
	case SGM37604A_REG_BRIGHTNESS_LSB:
	case SGM37604A_REG_CURRENT:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config sgm37604a_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM37604A_REG_CURRENT,
	.cache_type = REGCACHE_NONE,
	.readable_reg = sgm37604a_reg_accessible,
	.writeable_reg = sgm37604a_reg_accessible,
};

static int sgm37604a_set_hwen(struct sgm37604a *priv, bool enable)
{
	int ret;

	ret = gpiod_direction_output(priv->enable_gpio, enable);
	if (ret)
		return ret;

	priv->hw_enabled = enable;

	return 0;
}

static int sgm37604a_write_brightness(struct sgm37604a *priv,
				      unsigned int brightness)
{
	int ret;

	ret = regmap_write(priv->regmap, SGM37604A_REG_BRIGHTNESS_LSB,
			   brightness & 0xf);
	if (ret)
		return ret;

	return regmap_write(priv->regmap, SGM37604A_REG_BRIGHTNESS_MSB,
			    brightness >> 4);
}

static void sgm37604a_force_off(struct sgm37604a *priv)
{
	regmap_write(priv->regmap, SGM37604A_REG_ENABLE, 0);
	gpiod_direction_output(priv->enable_gpio, 0);
	priv->hw_enabled = false;
	priv->dev_enabled = false;
}

static int sgm37604a_power_off(struct sgm37604a *priv)
{
	int ret, gpio_ret;

	if (!priv->hw_enabled)
		return 0;

	/* Preserve the sink bits while clearing only DEV_EN. */
	ret = regmap_update_bits(priv->regmap, SGM37604A_REG_ENABLE,
				 SGM37604A_DEV_EN, 0);
	gpio_ret = gpiod_direction_output(priv->enable_gpio, 0);
	priv->hw_enabled = false;
	priv->dev_enabled = false;

	if (ret)
		return ret;

	return gpio_ret;
}

static int sgm37604a_full_init(struct sgm37604a *priv,
			       unsigned int brightness)
{
	int ret;

	ret = sgm37604a_set_hwen(priv, true);
	if (ret)
		return ret;

	/* HWEN must be high for I2C; wait for the documented startup time. */
	msleep(SGM37604A_STARTUP_DELAY_MS);

	ret = regmap_update_bits(priv->regmap, SGM37604A_REG_ENABLE,
				 SGM37604A_DEV_EN, 0);
	if (ret)
		goto err_off;

	ret = regmap_write(priv->regmap, SGM37604A_REG_MODE, SGM37604A_MODE);
	if (ret)
		goto err_off;

	ret = regmap_write(priv->regmap, SGM37604A_REG_ENABLE,
			   priv->sink_mask);
	if (ret)
		goto err_off;

	ret = sgm37604a_write_brightness(priv, brightness);
	if (ret)
		goto err_off;

	ret = regmap_write(priv->regmap, SGM37604A_REG_ENABLE,
			   priv->sink_mask | SGM37604A_DEV_EN);
	if (ret)
		goto err_off;

	priv->dev_enabled = true;

	return 0;

err_off:
	sgm37604a_force_off(priv);
	return ret;
}

static int sgm37604a_update_status(struct backlight_device *bd)
{
	struct sgm37604a *priv = bl_get_data(bd);
	unsigned int brightness = backlight_get_brightness(bd);
	int ret;

	if (!brightness)
		return sgm37604a_power_off(priv);

	if (!priv->hw_enabled)
		return sgm37604a_full_init(priv, brightness);

	/* Already on: preserve mode/sinks and update only the brightness. */
	ret = sgm37604a_write_brightness(priv, brightness);
	if (ret)
		goto err_off;

	if (!priv->dev_enabled) {
		ret = regmap_write(priv->regmap, SGM37604A_REG_ENABLE,
				   priv->sink_mask | SGM37604A_DEV_EN);
		if (ret)
			goto err_off;
		priv->dev_enabled = true;
	}

	return 0;

err_off:
	sgm37604a_force_off(priv);
	return ret;
}

static int sgm37604a_get_brightness(struct backlight_device *bd)
{
	struct sgm37604a *priv = bl_get_data(bd);
	unsigned int enable, lsb, msb;
	int ret;

	if (!priv->hw_enabled)
		return 0;

	ret = regmap_read(priv->regmap, SGM37604A_REG_ENABLE, &enable);
	if (ret)
		return ret;

	if (!(enable & SGM37604A_DEV_EN))
		return 0;

	ret = regmap_read(priv->regmap, SGM37604A_REG_BRIGHTNESS_LSB, &lsb);
	if (ret)
		return ret;

	ret = regmap_read(priv->regmap, SGM37604A_REG_BRIGHTNESS_MSB, &msb);
	if (ret)
		return ret;

	return ((msb & 0xff) << 4) | (lsb & 0xf);
}

static const struct backlight_ops sgm37604a_backlight_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = sgm37604a_update_status,
	.get_brightness = sgm37604a_get_brightness,
};

static int sgm37604a_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct backlight_device *bd;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = SGM37604A_MAX_BRIGHTNESS,
	};
	struct sgm37604a *priv;
	unsigned int enable, lsb, msb;
	int active, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->regmap = devm_regmap_init_i2c(client, &sgm37604a_regmap_config);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(dev, PTR_ERR(priv->regmap),
				     "failed to initialize regmap\n");

	priv->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(priv->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->enable_gpio),
				     "failed to get enable GPIO\n");
	gpiod_set_consumer_name(priv->enable_gpio, dev_name(dev));

	active = gpiod_get_value_cansleep(priv->enable_gpio);
	if (active < 0)
		return dev_err_probe(dev, active, "failed to read enable GPIO\n");

	if (active) {
		/* Adopt the firmware's live state without changing it. */
		ret = regmap_read(priv->regmap, SGM37604A_REG_ENABLE, &enable);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read enable register\n");

		ret = regmap_read(priv->regmap,
				  SGM37604A_REG_BRIGHTNESS_LSB, &lsb);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read brightness LSB\n");

		ret = regmap_read(priv->regmap,
				  SGM37604A_REG_BRIGHTNESS_MSB, &msb);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read brightness MSB\n");

		priv->hw_enabled = true;
		priv->dev_enabled = !!(enable & SGM37604A_DEV_EN);
		priv->sink_mask = enable & SGM37604A_SINK_MASK;
		props.brightness = ((msb & 0xff) << 4) | (lsb & 0xf);
	} else {
		ret = gpiod_direction_output(priv->enable_gpio, 0);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to drive enable GPIO low\n");

		priv->sink_mask = SGM37604A_POR_SINK_MASK;
		props.brightness = 0;
	}

	bd = devm_backlight_device_register(dev, "sgm37604a", dev, priv,
					    &sgm37604a_backlight_ops, &props);
	if (IS_ERR(bd))
		return dev_err_probe(dev, PTR_ERR(bd),
				     "failed to register backlight\n");

	i2c_set_clientdata(client, bd);

	return 0;
}

static const struct of_device_id sgm37604a_of_match[] = {
	{ .compatible = "sgmicro,sgm37604a" },
	{ }
};
MODULE_DEVICE_TABLE(of, sgm37604a_of_match);

static const struct i2c_device_id sgm37604a_i2c_id[] = {
	{ "sgm37604a", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sgm37604a_i2c_id);

static struct i2c_driver sgm37604a_driver = {
	.driver = {
		.name = "sgm37604a",
		.of_match_table = sgm37604a_of_match,
	},
	.probe = sgm37604a_probe,
	.id_table = sgm37604a_i2c_id,
};
module_i2c_driver(sgm37604a_driver);

MODULE_DESCRIPTION("SGMicro SGM37604A backlight driver");
MODULE_LICENSE("GPL");
