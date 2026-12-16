// SPDX-License-Identifier: GPL-2.0-only
/*
 * SI-IN SIA8101 smart speaker amplifier driver.
 *
 * The amplifier is controlled through a shared reset/OWI pin and configured
 * over I2C.  Power-up uses OWI mode 1: the pin is held low for at least 1 ms
 * and then released high, after which the I2C interface is accessible and the
 * vendor playback register defaults are written.  Power-down asserts reset
 * by driving the pin low again.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define SIA8101_REG_CHIP_ID	0x00
#define SIA8101_REG_MOD_CFG	0x01
#define SIA8101_REG_SYS_EN	0x02
#define SIA8101_REG_X_DATA_A	0x03
#define SIA8101_REG_X_DATA_B	0x04
#define SIA8101_REG_X_DATA_C	0x05
#define SIA8101_REG_TEST_CFG	0x06

#define SIA8101_CHIP_ID_VAL	0x80
#define SIA8101_CHIP_ID_MASK	0xf0

/* Vendor sia8101 playback defaults, left channel (AUDIO_SCENE_PLAYBACK). */
static const u8 sia8101_playback_defaults[] = {
	0x08,	/* MOD_CFG */
	0xe0,	/* SYS_EN */
	0x00,	/* X_DATA_A */
	0x00,	/* X_DATA_B */
	0x00,	/* X_DATA_C */
	0x00,	/* TEST_CFG */
};

struct sia8101_priv {
	struct i2c_client *client;
	struct gpio_desc *enable;
};

static void sia8101_power_up(struct sia8101_priv *priv)
{
	struct device *dev = &priv->client->dev;
	unsigned int i;
	int ret, id;

	/* OWI mode 1: low for >= 1 ms, then release high, wait >= 45 ms. */
	gpiod_set_value_cansleep(priv->enable, 0);
	msleep(1);
	gpiod_set_value_cansleep(priv->enable, 1);
	msleep(45);

	id = i2c_smbus_read_byte_data(priv->client, SIA8101_REG_CHIP_ID);
	if (id < 0) {
		dev_err(dev, "failed to read chip id: %d\n", id);
		return;
	}

	if ((id & SIA8101_CHIP_ID_MASK) != SIA8101_CHIP_ID_VAL)
		dev_warn(dev, "unexpected chip id 0x%02x\n", id);
	else
		dev_info(dev, "SIA8101 chip id 0x%02x\n", id);

	for (i = 0; i < ARRAY_SIZE(sia8101_playback_defaults); i++) {
		ret = i2c_smbus_write_byte_data(priv->client,
						SIA8101_REG_MOD_CFG + i,
						sia8101_playback_defaults[i]);
		if (ret) {
			dev_err(dev, "failed to write reg 0x%02x: %d\n",
				SIA8101_REG_MOD_CFG + i, ret);
			return;
		}
	}
}

static void sia8101_power_down(struct sia8101_priv *priv)
{
	gpiod_set_value_cansleep(priv->enable, 0);
	msleep(1);
}

static int sia8101_drv_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct sia8101_priv *priv = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		sia8101_power_up(priv);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		sia8101_power_down(priv);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget sia8101_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	SND_SOC_DAPM_OUT_DRV_E("SPKR DRV", SND_SOC_NOPM, 0, 0, NULL, 0,
			       sia8101_drv_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPKR"),
};

static const struct snd_soc_dapm_route sia8101_dapm_routes[] = {
	{ "SPKR DRV", NULL, "IN" },
	{ "SPKR", NULL, "SPKR DRV" },
};

static const struct snd_soc_component_driver sia8101_component_driver = {
	.dapm_widgets = sia8101_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sia8101_dapm_widgets),
	.dapm_routes = sia8101_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(sia8101_dapm_routes),
};

static int sia8101_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sia8101_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->client = client;

	priv->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(priv->enable))
		return dev_err_probe(dev, PTR_ERR(priv->enable),
				     "failed to get enable gpio\n");

	i2c_set_clientdata(client, priv);
	sia8101_power_down(priv);

	ret = devm_snd_soc_register_component(dev, &sia8101_component_driver,
					      NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register component\n");

	dev_info(dev, "SIA8101 speaker amplifier probed\n");

	return 0;
}

static const struct i2c_device_id sia8101_i2c_id[] = {
	{ "sia8101", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sia8101_i2c_id);

static const struct of_device_id sia8101_of_match[] = {
	{ .compatible = "si,sia8101" },
	{ }
};
MODULE_DEVICE_TABLE(of, sia8101_of_match);

static struct i2c_driver sia8101_i2c_driver = {
	.driver = {
		.name = "sia8101",
		.of_match_table = sia8101_of_match,
	},
	.probe = sia8101_i2c_probe,
	.id_table = sia8101_i2c_id,
};
module_i2c_driver(sia8101_i2c_driver);

MODULE_DESCRIPTION("SI-IN SIA8101 smart speaker amplifier driver");
MODULE_LICENSE("GPL");
