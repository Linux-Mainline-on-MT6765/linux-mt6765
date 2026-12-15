// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 ALSA SoC CONNSYS I2S DAI.
 *
 * The MT6631 FM block provides 32 kHz, 16-bit I2S to the CONNSYS input.
 * The AFE ASRC converts it to the capture stream rate before the existing
 * AWB interconnect receives both channels.
 */

#include <linux/bitfield.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>

#include "mt6765-afe-common.h"
#include "mt6765-afe-clk.h"

/*
 * Vendor MT6765 ASRC coefficient and calibration writes.  CON16 is the
 * calibration/coefficient register and the 0xff5987/0xff5986/0xff5987
 * toggle is intentional; keep the sequence in the documented order.
 */
static const struct reg_sequence mt6765_connsys_asrc_coeffs[] = {
	{ AFE_ASRC_CONNSYS_CON15, 0x00140000 },
	{ AFE_ASRC_CONNSYS_CON16, 0x00ff5987 },
	{ AFE_ASRC_CONNSYS_CON17, 0x00007ef4 },
	{ AFE_ASRC_CONNSYS_CON16, 0x00ff5986 },
	{ AFE_ASRC_CONNSYS_CON16, 0x00ff5987 },
};

static const struct reg_sequence mt6765_connsys_asrc_cal[] = {
	{ AFE_ASRC_CONNSYS_CON20, 0x00036000 },
	{ AFE_ASRC_CONNSYS_CON21, 0x0002fc00 },
};

static int mt6765_dai_connsys_enable(struct mtk_base_afe *afe)
{
	int ret;

	/* Never bypass the ASRC while the CONNSYS input is running. */
	ret = regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				 AFE_CONNSYS_I2S_BYPSRC, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				 AFE_CONNSYS_I2S_EN, AFE_CONNSYS_I2S_EN);
	if (ret)
		return ret;

	ret = regmap_update_bits(afe->regmap, AFE_ASRC_CONNSYS_CON0,
				 AFE_ASRC_CONNSYS_ENABLE,
				 AFE_ASRC_CONNSYS_ENABLE);
	if (ret) {
		regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				   AFE_CONNSYS_I2S_EN, 0);
		regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				   AFE_CONNSYS_I2S_BYPSRC,
				   AFE_CONNSYS_I2S_BYPSRC);
	}

	return ret;
}

static int mt6765_dai_connsys_disable(struct mtk_base_afe *afe)
{
	int ret;
	int err;

	ret = regmap_update_bits(afe->regmap, AFE_ASRC_CONNSYS_CON0,
				 AFE_ASRC_CONNSYS_ENABLE, 0);

	err = regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				 AFE_CONNSYS_I2S_EN, 0);
	if (!ret)
		ret = err;

	err = regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				 AFE_CONNSYS_I2S_BYPSRC,
				 AFE_CONNSYS_I2S_BYPSRC);
	if (!ret)
		ret = err;

	return ret;
}

static int mt6765_dai_connsys_hw_params(struct snd_pcm_substream *substream,
					struct snd_pcm_hw_params *params,
					struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	unsigned int i2s_con;
	int rate_reg;
	int ret;

	if (params_format(params) != SNDRV_PCM_FORMAT_S16_LE)
		return -EINVAL;

	if (rate != 44100 && rate != 48000)
		return -EINVAL;

	rate_reg = mt6765_afe_fs_timing(rate);
	if (rate_reg < 0)
		return rate_reg;

	/*
	 * Select the CONNSYS pad, slave mode, I2S format, 16-bit samples and
	 * the ASRC output rate while keeping the block disabled.  Every other
	 * configuration bit stays cleared, matching the vendor register value.
	 */
	i2s_con = AFE_CONNSYS_I2S_FMT_I2S | AFE_CONNSYS_I2S_SRC |
		  FIELD_PREP(AFE_CONNSYS_I2S_MODE, rate_reg);
	ret = regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				 ~(u32)AFE_CONNSYS_I2S_EN, i2s_con);
	if (ret)
		return ret;

	ret = regmap_update_bits(afe->regmap, AFE_CONNSYS_I2S_CON,
				 AFE_CONNSYS_I2S_BYPSRC, 0);
	if (ret)
		return ret;

	/* 32 kHz input -> 44.1 or 48 kHz output. */
	ret = regmap_write(afe->regmap, AFE_ASRC_CONNSYS_CON14,
			   rate == 44100 ? 0x001b9000 : 0x001e0000);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(afe->regmap, mt6765_connsys_asrc_coeffs,
				     ARRAY_SIZE(mt6765_connsys_asrc_coeffs));
	if (ret)
		return ret;

	ret = regmap_update_bits(afe->regmap, AFE_ASRC_CONNSYS_CON13,
				 AFE_ASRC_CONNSYS_CHSET_IS_MONO, 0);
	if (ret)
		return ret;

	return regmap_multi_reg_write(afe->regmap, mt6765_connsys_asrc_cal,
				      ARRAY_SIZE(mt6765_connsys_asrc_cal));
}

static int mt6765_dai_connsys_trigger(struct snd_pcm_substream *substream,
				      int cmd, struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		return mt6765_dai_connsys_enable(afe);
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		return mt6765_dai_connsys_disable(afe);
	default:
		return -EINVAL;
	}
}

static int mt6765_connsys_startup(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6765_afe_private *priv = afe->platform_priv;
	int ret = mt6765_asrc_claim(priv, MT6765_ASRC_CONNSYS, substream);

	if (ret)
		return ret;
	ret = mt6765_afe_enable_main_clk(afe);
	if (ret) {
		mt6765_asrc_release(priv, MT6765_ASRC_CONNSYS, substream);
		return ret;
	}
	mt6765_afe_enable_top_cg(afe, MT6765_TOP_CG_CONNSYS_I2S_ASRC);
	return 0;
}

static void mt6765_connsys_shutdown(struct snd_pcm_substream *substream,
				    struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6765_afe_private *priv = afe->platform_priv;

	mt6765_dai_connsys_disable(afe);
	mt6765_afe_disable_top_cg(afe, MT6765_TOP_CG_CONNSYS_I2S_ASRC);
	mt6765_afe_disable_main_clk(afe);
	mt6765_asrc_release(priv, MT6765_ASRC_CONNSYS, substream);
}


static const struct snd_soc_dai_ops mt6765_dai_connsys_ops = {
	.startup = mt6765_connsys_startup,
	.shutdown = mt6765_connsys_shutdown,
	.hw_params = mt6765_dai_connsys_hw_params,
	.trigger = mt6765_dai_connsys_trigger,
};

static struct snd_soc_dai_driver mt6765_dai_connsys_driver[] = {
	{
		.name = "CONNSYS_I2S",
		.id = MT6765_AFE_IO_CONNSYS_I2S,
		.capture = {
			.stream_name = "Connsys I2S",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &mt6765_dai_connsys_ops,
	},
};

static const struct snd_soc_dapm_widget mt6765_dai_connsys_widgets[] = {
	SND_SOC_DAPM_INPUT("CONNSYS"),
};

static const struct snd_soc_dapm_route mt6765_dai_connsys_routes[] = {
	{"Connsys I2S", NULL, "CONNSYS"},
};

int mt6765_dai_connsys_register(struct mtk_base_afe *afe)
{
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc_obj(afe->dev, *dai);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);
	dai->dai_drivers = mt6765_dai_connsys_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mt6765_dai_connsys_driver);
	dai->dapm_widgets = mt6765_dai_connsys_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mt6765_dai_connsys_widgets);
	dai->dapm_routes = mt6765_dai_connsys_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mt6765_dai_connsys_routes);

	return 0;
}
