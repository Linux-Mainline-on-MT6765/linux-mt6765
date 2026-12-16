// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 Sound Card driver
 *
 * Copyright (c) 2024 MediaTek Inc.
 * Authors: Nicolas Belin <nbelin@baylibre.com>
 */

#include <linux/array_size.h>
#include <linux/dev_printk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/types.h>

#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/pcm_params.h>

#include "mt6765-afe-common.h"
#include "../common/mtk-soc-card.h"
#include "../common/mtk-soundcard-driver.h"

enum pinctrl_pin_state {
	PIN_STATE_DEFAULT,
	PIN_STATE_DMIC,
	PIN_STATE_MISO_OFF,
	PIN_STATE_MISO_ON,
	PIN_STATE_MOSI_OFF,
	PIN_STATE_MOSI_ON,
	PIN_STATE_BOTH_ON,
	PIN_STATE_MAX
};

static const char * const mt6765_mt6357_pin_str[PIN_STATE_MAX] = {
	"default",
	"dmic",
	"miso_off",
	"miso_on",
	"mosi_off",
	"mosi_on",
	"aud_both_on",
};

struct mt6765_mt6357_priv {
	struct gpio_descs *speaker_amps;
	struct snd_soc_jack hp_jack;
	struct snd_soc_jack_pin hp_jack_pins[2];
	struct snd_soc_jack_gpio hp_jack_gpio;
	bool jack_gpio_added;
	/* Serializes playback and capture pin state updates. */
	struct mutex pin_lock;
	unsigned int playback_active;
	unsigned int capture_active;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pin_states[PIN_STATE_MAX];
};

enum {
	/* FE */
	DAI_LINK_DL1_PLAYBACK = 0,
	DAI_LINK_DL2_PLAYBACK,
	DAI_LINK_AWB_CAPTURE,
	DAI_LINK_VUL_CAPTURE,
	/* BE */
	DAI_LINK_2ND_I2S_INTF,
	DAI_LINK_DMIC,
	DAI_LINK_INT_ADDA,
	DAI_LINK_FM_I2S,
	DAI_LINK_NUM
};

static const struct snd_soc_dapm_widget mt6765_mt6357_widgets[] = {
	SND_SOC_DAPM_OUTPUT("HDMI Out"),
	SND_SOC_DAPM_SPK("Speaker", NULL),
};

static const struct snd_soc_dapm_route mt6765_mt6357_routes[] = {
	{"HDMI Out", NULL, "2ND I2S Playback"},
	{"DMIC In", NULL, "MICBIAS0"},
};

static int mt6765_mt6357_select_pins(struct device *dev,
				     struct mt6765_mt6357_priv *priv,
				     unsigned int state)
{
	int ret;

	if (!priv || !priv->pinctrl || IS_ERR_OR_NULL(priv->pin_states[state]))
		return 0;

	ret = pinctrl_select_state(priv->pinctrl, priv->pin_states[state]);
	if (ret)
		dev_err(dev, "failed to select %s: %d\n",
			mt6765_mt6357_pin_str[state], ret);

	return ret;
}

static int mt6765_mt6357_update_pins(struct device *dev,
				     struct mt6765_mt6357_priv *priv)
{
	int ret;

	if (priv->playback_active && priv->capture_active) {
		if (!IS_ERR_OR_NULL(priv->pin_states[PIN_STATE_BOTH_ON]))
			return mt6765_mt6357_select_pins(dev, priv, PIN_STATE_BOTH_ON);
		ret = mt6765_mt6357_select_pins(dev, priv, PIN_STATE_MOSI_ON);
		if (ret)
			return ret;
		return mt6765_mt6357_select_pins(dev, priv, PIN_STATE_MISO_ON);
	}
	ret = mt6765_mt6357_select_pins(dev, priv, priv->playback_active ?
					PIN_STATE_MOSI_ON : PIN_STATE_MOSI_OFF);
	if (ret)
		return ret;
	return mt6765_mt6357_select_pins(dev, priv, priv->capture_active ?
					PIN_STATE_MISO_ON : PIN_STATE_MISO_OFF);
}

static int mt6765_mt6357_adda_startup(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_card *card = rtd->card;
	struct mtk_soc_card_data *soc_card_data = snd_soc_card_get_drvdata(card);
	struct mt6765_mt6357_priv *priv = soc_card_data->mach_priv;
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	unsigned int *active;
	int ret = 0;

	if (!priv)
		return 0;

	active = playback ? &priv->playback_active : &priv->capture_active;

	mutex_lock(&priv->pin_lock);
	(*active)++;
	ret = mt6765_mt6357_update_pins(card->dev, priv);
	if (ret)
		(*active)--;
	mutex_unlock(&priv->pin_lock);

	return ret;
}

static void mt6765_mt6357_adda_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_card *card = rtd->card;
	struct mtk_soc_card_data *soc_card_data = snd_soc_card_get_drvdata(card);
	struct mt6765_mt6357_priv *priv = soc_card_data->mach_priv;
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	unsigned int *active;

	if (!priv)
		return;

	active = playback ? &priv->playback_active : &priv->capture_active;

	mutex_lock(&priv->pin_lock);
	if (*active) {
		(*active)--;
		mt6765_mt6357_update_pins(card->dev, priv);
	}
	mutex_unlock(&priv->pin_lock);
}

static const struct snd_soc_ops mt6765_mt6357_adda_ops = {
	.startup = mt6765_mt6357_adda_startup,
	.shutdown = mt6765_mt6357_adda_shutdown,
};

SND_SOC_DAILINK_DEFS(playback1,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));
SND_SOC_DAILINK_DEFS(playback2,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));
SND_SOC_DAILINK_DEFS(awb_capture,
		     DAILINK_COMP_ARRAY(COMP_CPU("AWB")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));
SND_SOC_DAILINK_DEFS(vul,
		     DAILINK_COMP_ARRAY(COMP_CPU("VUL")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(i2s3,
		     DAILINK_COMP_ARRAY(COMP_CPU("2ND I2S")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));
SND_SOC_DAILINK_DEFS(dmic,
		     DAILINK_COMP_ARRAY(COMP_CPU("DMIC")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));
SND_SOC_DAILINK_DEFS(fm_i2s,
		     DAILINK_COMP_ARRAY(COMP_CPU("CONNSYS_I2S")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));
SND_SOC_DAILINK_DEFS(primary_codec,
		     DAILINK_COMP_ARRAY(COMP_CPU("INT ADDA")),
		     DAILINK_COMP_ARRAY(COMP_CODEC("mt6357-sound", "mt6357-snd-codec-aif1")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* Digital audio interface glue - connects codec <---> CPU */
static const struct snd_kcontrol_new mt6765_mt6357_controls[] = {
	SOC_DAPM_PIN_SWITCH("Ext Spk"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
};

/*
 * The external speaker amplifiers are enabled by a 1-wire pulse-coded
 * sequence: three rising edges on each GPIO (mode 3).
 */
static int mt6765_mt6357_ext_spk_event(struct snd_soc_dapm_widget *w,
				       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_card *card = snd_soc_dapm_to_card(w->dapm);
	struct mtk_soc_card_data *soc_card_data = snd_soc_card_get_drvdata(card);
	struct mt6765_mt6357_priv *priv = soc_card_data->mach_priv;
	unsigned long flags;
	int i, j;

	if (!priv || !priv->speaker_amps)
		return 0;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		/* The external amps share the headphone output. */
		if (priv->hp_jack.status & SND_JACK_HEADPHONE)
			break;

		for (i = 0; i < priv->speaker_amps->ndescs; i++)
			gpiod_set_value_cansleep(priv->speaker_amps->desc[i],
						 0);
		usleep_range(1000, 2000);

		local_irq_save(flags);
		for (i = 0; i < priv->speaker_amps->ndescs; i++) {
			for (j = 0; j < 3; j++) {
				gpiod_set_value(priv->speaker_amps->desc[i], 0);
				udelay(1);
				gpiod_set_value(priv->speaker_amps->desc[i], 1);
			}
		}
		local_irq_restore(flags);

		usleep_range(5000, 10000);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		for (i = 0; i < priv->speaker_amps->ndescs; i++)
			gpiod_set_value_cansleep(priv->speaker_amps->desc[i],
						 0);
		usleep_range(500, 600);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget mt6765_mt6357_tb_widgets[] = {
	SND_SOC_DAPM_OUTPUT("HDMI Out"),
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_SPK("Ext Spk", mt6765_mt6357_ext_spk_event),
	SND_SOC_DAPM_HP("Headphone", NULL),
};

static const struct snd_soc_dapm_route mt6765_mt6357_tb_routes[] = {
	{"HDMI Out", NULL, "2ND I2S Playback"},
	{"DMIC In", NULL, "MICBIAS0"},
	{"Ext Spk", NULL, "Headphones"},
	{"Headphone", NULL, "Headphones"},
};

static int mt6765_mt6357_int_adda_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_card *card = rtd->card;
	struct mtk_soc_card_data *soc_card_data = snd_soc_card_get_drvdata(card);
	struct mt6765_mt6357_priv *priv = soc_card_data->mach_priv;
	int ret;

	if (!of_property_present(card->dev->of_node, "hp-det-gpios"))
		return 0;

	priv->hp_jack_pins[0].pin = "Headphone";
	priv->hp_jack_pins[0].mask = SND_JACK_HEADPHONE;

	/*
	 * The external speaker amplifiers are fed from the headphone
	 * output.  Disable them while a headphone is inserted so the
	 * jack gets the output instead of driving both loads.
	 */
	priv->hp_jack_pins[1].pin = "Ext Spk";
	priv->hp_jack_pins[1].mask = SND_JACK_HEADPHONE;
	priv->hp_jack_pins[1].invert = true;

	ret = snd_soc_card_jack_new_pins(card, "Headphone Jack",
					 SND_JACK_HEADPHONE, &priv->hp_jack,
					 priv->hp_jack_pins,
					 ARRAY_SIZE(priv->hp_jack_pins));
	if (ret) {
		dev_err(card->dev, "cannot create headphone jack: %d\n", ret);
		return ret;
	}

	priv->hp_jack_gpio.gpiod_dev = card->dev;
	priv->hp_jack_gpio.name = "hp-det";
	priv->hp_jack_gpio.report = SND_JACK_HEADPHONE;
	priv->hp_jack_gpio.debounce_time = 150;

	ret = snd_soc_jack_add_gpios(&priv->hp_jack, 1, &priv->hp_jack_gpio);
	if (ret) {
		dev_err(card->dev, "cannot add headphone jack GPIO: %d\n", ret);
		return ret;
	}

	priv->jack_gpio_added = true;
	return 0;
}

static void mt6765_mt6357_int_adda_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct mtk_soc_card_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct mt6765_mt6357_priv *priv = data->mach_priv;

	if (priv->jack_gpio_added) {
		snd_soc_jack_free_gpios(&priv->hp_jack, 1, &priv->hp_jack_gpio);
		priv->jack_gpio_added = false;
	}
}

static struct snd_soc_dai_link mt6765_mt6357_dais[] = {
	/* Front End DAI links */
	[DAI_LINK_DL1_PLAYBACK] = {
		.name = "DL1_FE",
		.stream_name = "MultiMedia1_PLayback",
		.id = DAI_LINK_DL1_PLAYBACK,
		.trigger = {
			SND_SOC_DPCM_TRIGGER_POST,
			SND_SOC_DPCM_TRIGGER_POST
		},
		.dynamic = 1,
		.playback_only = 1,
		.dpcm_merged_rate = 1,
		SND_SOC_DAILINK_REG(playback1),
	},
	[DAI_LINK_DL2_PLAYBACK] = {
		.name = "DL2_FE",
		.stream_name = "MultiMedia2_PLayback",
		.id = DAI_LINK_DL2_PLAYBACK,
		.trigger = {
			SND_SOC_DPCM_TRIGGER_POST,
			SND_SOC_DPCM_TRIGGER_POST
		},
		.dynamic = 1,
		.playback_only = 1,
		.dpcm_merged_rate = 1,
		SND_SOC_DAILINK_REG(playback2),
	},
	[DAI_LINK_AWB_CAPTURE] = {
		.name = "AWB_FE",
		.stream_name = "DL1_AWB_Record",
		.id = DAI_LINK_AWB_CAPTURE,
		.trigger = {
			SND_SOC_DPCM_TRIGGER_POST,
			SND_SOC_DPCM_TRIGGER_POST
		},
		.dynamic = 1,
		.capture_only = 1,
		.dpcm_merged_rate = 1,
		SND_SOC_DAILINK_REG(awb_capture),
	},
	[DAI_LINK_VUL_CAPTURE] = {
		.name = "VUL_FE",
		.stream_name = "MultiMedia1_Capture",
		.id = DAI_LINK_VUL_CAPTURE,
		.trigger = {
			SND_SOC_DPCM_TRIGGER_POST,
			SND_SOC_DPCM_TRIGGER_POST
		},
		.dynamic = 1,
		.capture_only = 1,
		.dpcm_merged_rate = 1,
		SND_SOC_DAILINK_REG(vul),
	},
	/* Back End DAI links */
	[DAI_LINK_2ND_I2S_INTF] = {
		.name = "I2S_OUT_BE",
		.no_pcm = 1,
		.id = DAI_LINK_2ND_I2S_INTF,
		.dai_fmt = SND_SOC_DAIFMT_I2S |
				SND_SOC_DAIFMT_NB_NF |
				SND_SOC_DAIFMT_CBC_CFC,
		SND_SOC_DAILINK_REG(i2s3),
	},
	[DAI_LINK_DMIC] = {
		.name = "DMIC_BE",
		.no_pcm = 1,
		.id = DAI_LINK_DMIC,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(dmic),
	},
	[DAI_LINK_INT_ADDA] = {
		.name = "MTK_Codec",
		.no_pcm = 1,
		.id = DAI_LINK_INT_ADDA,
		.init = mt6765_mt6357_int_adda_init,
		.exit = mt6765_mt6357_int_adda_exit,
		.ops = &mt6765_mt6357_adda_ops,
		SND_SOC_DAILINK_REG(primary_codec),
	},
	[DAI_LINK_FM_I2S] = {
		.name = "FM_I2S",
		.no_pcm = 1,
		.id = DAI_LINK_FM_I2S,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(fm_i2s),
	},
};

static int mt6765_mt6357_gpio_probe(struct snd_soc_card *card)
{
	struct mtk_soc_card_data *soc_card_data = snd_soc_card_get_drvdata(card);
	struct mt6765_mt6357_priv *priv = soc_card_data->mach_priv;
	int ret, i;

	priv->pinctrl = devm_pinctrl_get(card->dev);
	if (IS_ERR(priv->pinctrl)) {
		ret = PTR_ERR(priv->pinctrl);
		priv->pinctrl = NULL;
		return ret == -EPROBE_DEFER ? ret : 0;
	}
	for (i = 0; i < PIN_STATE_MAX; i++) {
		priv->pin_states[i] = pinctrl_lookup_state(priv->pinctrl,
							   mt6765_mt6357_pin_str[i]);
		if (IS_ERR(priv->pin_states[i]) && i >= PIN_STATE_MISO_OFF &&
		    i <= PIN_STATE_MOSI_ON) {
			char name[32];

			snprintf(name, sizeof(name), "aud_%s", mt6765_mt6357_pin_str[i]);
			priv->pin_states[i] = pinctrl_lookup_state(priv->pinctrl, name);
		}
	}
	if (!IS_ERR(priv->pin_states[PIN_STATE_DMIC])) {
		ret = pinctrl_select_state(priv->pinctrl, priv->pin_states[PIN_STATE_DMIC]);
		if (ret)
			return ret;
	}
	return mt6765_mt6357_update_pins(card->dev, priv);
}

static struct snd_soc_card mt6765_mt6357_soc_card = {
	.name = "mt6765-evk",
	.owner = THIS_MODULE,
	.dai_link = mt6765_mt6357_dais,
	.num_links = ARRAY_SIZE(mt6765_mt6357_dais),
	.dapm_widgets = mt6765_mt6357_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6765_mt6357_widgets),
	.dapm_routes = mt6765_mt6357_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6765_mt6357_routes),
};

static void mt6765_mt6357_put_aux_devs(void *data)
{
	struct snd_soc_card *card = data;
	struct snd_soc_aux_dev *aux;
	int i;

	for_each_card_pre_auxs(card, i, aux)
		of_node_put(aux->dlc.of_node);
	card->aux_dev = NULL;
	card->num_aux_devs = 0;
}

static int mt6765_mt6357_dev_probe(struct mtk_soc_card_data *soc_card_data, bool legacy)
{
	struct mtk_platform_card_data *card_data = soc_card_data->card_data;
	struct snd_soc_card *card = card_data->card;
	struct device *dev = card->dev;
	struct mt6765_mt6357_priv *mach_priv;
	int ret;

	card->dev = dev;
	if (legacy) {
		ret = parse_dai_link_info(card);
		if (ret)
			goto err;
	}

	if (of_property_present(dev->of_node, "aux-devs")) {
		ret = snd_soc_of_parse_aux_devs(card, "aux-devs");
		if (ret) {
			mt6765_mt6357_put_aux_devs(card);
			goto err;
		}
		ret = devm_add_action_or_reset(dev, mt6765_mt6357_put_aux_devs, card);
		if (ret)
			goto err;
	}

	mach_priv = devm_kzalloc(dev, sizeof(*mach_priv),
				 GFP_KERNEL);
	if (!mach_priv) {
		ret = -ENOMEM;
		goto err;
	}
	mutex_init(&mach_priv->pin_lock);
	mach_priv->speaker_amps = devm_gpiod_get_array_optional(dev, "speaker-amp", GPIOD_OUT_LOW);
	if (IS_ERR(mach_priv->speaker_amps)) {
		ret = PTR_ERR(mach_priv->speaker_amps);
		goto err;
	}
	for (int i = 0; mach_priv->speaker_amps && i < mach_priv->speaker_amps->ndescs; i++) {
		if (gpiod_cansleep(mach_priv->speaker_amps->desc[i])) {
			ret = -EINVAL;
			goto err;
		}
	}
	soc_card_data->mach_priv = mach_priv;
	snd_soc_card_set_drvdata(card, soc_card_data);
	ret = mt6765_mt6357_gpio_probe(card);
	if (ret)
		goto err;
	if (mach_priv->speaker_amps || of_property_present(dev->of_node, "hp-det-gpios")) {
		card->controls = mt6765_mt6357_controls;
		card->num_controls = ARRAY_SIZE(mt6765_mt6357_controls);
		card->dapm_widgets = mt6765_mt6357_tb_widgets;
		card->num_dapm_widgets = ARRAY_SIZE(mt6765_mt6357_tb_widgets);
		if (legacy) {
			card->dapm_routes = mt6765_mt6357_tb_routes;
			card->num_dapm_routes = ARRAY_SIZE(mt6765_mt6357_tb_routes);
		}
	}
	return 0;

err:
	return ret;
}

static const struct mtk_soundcard_pdata mt6765_mt6357_card = {
	.card_name = "mt6765-mt6357",
	.card_data = &(struct mtk_platform_card_data) {
		.card = &mt6765_mt6357_soc_card,
	},
	.soc_probe = mt6765_mt6357_dev_probe
};

static const struct of_device_id mt6765_mt6357_dt_match[] = {
	{ .compatible = "mediatek,mt6765-mt6357", .data = &mt6765_mt6357_card },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6765_mt6357_dt_match);

static int mt6765_mt6357_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_soundcard_pdata pdata = mt6765_mt6357_card;
	struct mtk_platform_card_data *card_data;
	struct snd_soc_dai_link *links;
	struct snd_soc_card *card;
	int i;

	card_data = devm_kmemdup(dev, pdata.card_data, sizeof(*card_data), GFP_KERNEL);
	card = devm_kmemdup(dev, &mt6765_mt6357_soc_card, sizeof(*card), GFP_KERNEL);
	links = devm_kmemdup(dev, mt6765_mt6357_dais, sizeof(mt6765_mt6357_dais),
			     GFP_KERNEL);
	if (!card_data || !card || !links)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mt6765_mt6357_dais); i++) {
		struct snd_soc_dai_link *link = &links[i];
		size_t size;

		if (link->num_cpus) {
			size = sizeof(*link->cpus) * link->num_cpus;
			link->cpus = devm_kmemdup(dev, link->cpus, size, GFP_KERNEL);
			if (!link->cpus)
				return -ENOMEM;
		}
		if (link->num_codecs) {
			size = sizeof(*link->codecs) * link->num_codecs;
			link->codecs = devm_kmemdup(dev, link->codecs, size, GFP_KERNEL);
			if (!link->codecs)
				return -ENOMEM;
		}
		if (link->num_platforms) {
			size = sizeof(*link->platforms) * link->num_platforms;
			link->platforms = devm_kmemdup(dev, link->platforms, size, GFP_KERNEL);
			if (!link->platforms)
				return -ENOMEM;
		}
	}
	card->dai_link = links;
	card->num_links =
		of_property_read_bool(pdev->dev.of_node, "mediatek,connsys-fm") ?
		ARRAY_SIZE(mt6765_mt6357_dais) : DAI_LINK_FM_I2S;
	card_data->card = card;
	pdata.card_data = card_data;
	return mtk_soundcard_probe_with_data(pdev, &pdata);
}

static struct platform_driver mt6765_mt6357_driver = {
	.driver = {
		   .name = "mt6765_mt6357",
		   .of_match_table = mt6765_mt6357_dt_match,
		   .pm = &snd_soc_pm_ops,
	},
	.probe = mt6765_mt6357_probe,
};

module_platform_driver(mt6765_mt6357_driver);

/* Module information */
MODULE_DESCRIPTION("MT6765 EVK SoC machine driver");
MODULE_AUTHOR("Nicolas Belin <nbelin@baylibre.com>");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform: mt6765_mt6357");
