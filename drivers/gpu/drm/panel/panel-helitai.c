// SPDX-License-Identifier: GPL-2.0-only
/*
 * BOE / Helitai 720x1600 DSI video mode panel family, used on MediaTek
 * MT6765 phones (Redmi 9A/9C class).  Two different DDICs ship on the same
 * board wiring, selected by the panel supplier:
 *
 *   - FocalTech FT8006S  ("ft8006s_vdo_hdp_boe_helitai")
 *   - Novatek   NT36525B ("nt36525b_vdo_hdp_boe_helitai")
 *
 * Both use 4 lanes, RGB888, sync-pulse video mode, reset on the same GPIO,
 * the same LCM-owned backlight enable rail and the same TPS65132 bias.
 * They differ only in the DCS init/suspend sequence, the reset pulse and
 * the panel ID.
 *
 * The model is detected in .prepare() and not in .probe(): on MT6765 the
 * DSI host is only powered once the CRTC starts (mtk_dsi_bridge_atomic_
 * pre_enable(), which runs before the panel's prepare because of
 * prepare_prev_first).  At probe time mtk_dsi rejects DCS reads with
 * -EHOSTDOWN.  The display mode is shared by both panels, so the late
 * detection is enough to pick the right init sequence.
 *
 * Timings and sequences are taken from the vendor LCM drivers
 * ft8006s_vdo_hdp_boe_helitai.c and nt36525b_vdo_hdp_boe_helitai.c.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <linux/backlight.h>

#include <video/mipi_display.h>

enum helitai_model {
	HELITAI_AUTO = 0,
	HELITAI_FT8006S,
	HELITAI_NT36525B,
};

struct helitai_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *bl_gpio;
	struct backlight_device *backlight;
	bool enabled;
	enum helitai_model model;
};

static inline struct helitai_panel *to_helitai_panel(struct drm_panel *panel)
{
	return container_of(panel, struct helitai_panel, panel);
}

/*
 * Escape hatch: "panel_helitai.model=1" forces the FT8006S path and
 * "panel_helitai.model=2" the NT36525B one, skipping the ID read.  Useful
 * if a panel does not answer the detection read correctly.
 */
static int helitai_model_override;
module_param_named(model, helitai_model_override, int, 0444);
MODULE_PARM_DESC(model, "Panel model: 0=auto, 1=FT8006S, 2=NT36525B");

static int helitai_write_seq(struct helitai_panel *ctx, u8 cmd,
			     const u8 *data, size_t len)
{
	ssize_t err;

	err = mipi_dsi_dcs_write(ctx->dsi, cmd, data, len);
	if (err < 0)
		return err;

	return 0;
}

/* ------------------------------------------------------------------ */
/* FocalTech FT8006S                                                  */
/* ------------------------------------------------------------------ */

static int ft8006s_init_sequence(struct helitai_panel *ctx)
{
	int err;

	err = helitai_write_seq(ctx, 0x41, (const u8[]){ 0x5a, 0x19 }, 2);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0xa0,
				(const u8[]){ 0x05, 0x05, 0x02, 0x00 }, 4);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x41, (const u8[]){ 0x5a, 0x24 }, 2);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x42, (const u8[]){ 0x24 }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x8d, (const u8[]){ 0x5a }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x41, (const u8[]){ 0x5a, 0x2f }, 2);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x19, (const u8[]){ 0x01 }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x4c, (const u8[]){ 0x03 }, 1);
	if (err)
		return err;

	err = mipi_dsi_dcs_exit_sleep_mode(ctx->dsi);
	if (err < 0)
		return err;
	msleep(120);

	err = mipi_dsi_dcs_set_display_on(ctx->dsi);
	if (err < 0)
		return err;

	err = mipi_dsi_dcs_set_display_brightness(ctx->dsi, 0x00);
	if (err < 0)
		return err;
	err = helitai_write_seq(ctx, 0x53, (const u8[]){ 0x2c }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x55, (const u8[]){ 0x00 }, 1);
	if (err)
		return err;

	msleep(10);

	return 0;
}

/* ------------------------------------------------------------------ */
/* Novatek NT36525B                                                   */
/* ------------------------------------------------------------------ */

static int nt36525b_init_sequence(struct helitai_panel *ctx)
{
	int err;

	/* Backlight PWM setup (vendor init_setting[], 8-bit brightness). */
	err = helitai_write_seq(ctx, 0xff, (const u8[]){ 0x23 }, 1);
	if (err)
		return err;
	msleep(1);
	err = helitai_write_seq(ctx, 0xfb, (const u8[]){ 0x01 }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x07, (const u8[]){ 0x20 }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x08, (const u8[]){ 0x07 }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x09, (const u8[]){ 0x02 }, 1);
	if (err)
		return err;

	err = helitai_write_seq(ctx, 0xff, (const u8[]){ 0x10 }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0xfb, (const u8[]){ 0x01 }, 1);
	if (err)
		return err;
	/* Set tear on. */
	err = helitai_write_seq(ctx, 0x35, (const u8[]){ 0x00 }, 1);
	if (err)
		return err;
	/* Brightness stays off until .enable(). */
	err = mipi_dsi_dcs_set_display_brightness(ctx->dsi, 0x00);
	if (err < 0)
		return err;
	err = helitai_write_seq(ctx, 0x53, (const u8[]){ 0x2c }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x55, (const u8[]){ 0x00 }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x68, (const u8[]){ 0x02, 0x01 }, 2);
	if (err)
		return err;

	/* Vendor order: display on, then sleep out, then settle. */
	err = mipi_dsi_dcs_set_display_on(ctx->dsi);
	if (err < 0)
		return err;
	err = mipi_dsi_dcs_exit_sleep_mode(ctx->dsi);
	if (err < 0)
		return err;
	msleep(100);

	return 0;
}

/* ------------------------------------------------------------------ */
/* Reset / detection                                                  */
/* ------------------------------------------------------------------ */

/*
 * reset-gpios is GPIO_ACTIVE_LOW: logical 1 asserts the reset (physical
 * low), logical 0 releases it (physical high).
 */

static void ft8006s_reset(struct helitai_panel *ctx)
{
	if (!ctx->reset_gpio) {
		msleep(35);
		return;
	}

	/* Vendor lcm_init(): release, assert 1 ms, release 35 ms. */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(35);
}

static void nt36525b_reset(struct helitai_panel *ctx)
{
	int i;

	if (!ctx->reset_gpio) {
		msleep(16);
		return;
	}

	/* Vendor lcm_init(): two 4 ms low/high pulses. */
	for (i = 0; i < 2; i++) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		msleep(4);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		msleep(4);
	}
}

/*
 * Panel ID, as measured on this board.
 *
 * Neither DDIC matches the vendor lcm_compare_id() tables here: an FT8006S
 * board answers DCS 0x04 with ff 00 00 (never the NT36525B value 00 80 00)
 * and does not implement the 0xDA/0xDB/0xDC manufacturer reads at all - they
 * return an unrelated status byte (7f/83/3b) whether they are sent as DCS
 * reads or as generic reads, with a 1-byte or a 2-byte return length.
 *
 * So the measured triple *is* the ID: ff 00 00 identifies the FocalTech
 * FT8006S, and any other answer is the other panel, the Novatek NT36525B.
 * The panel is reset before the read (vendor lcm_compare_id() does the same),
 * and a read that never answers falls back to the FT8006S sequence, which is
 * the one validated on hardware.
 */
static enum helitai_model helitai_detect(struct helitai_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	u8 id[3];
	ssize_t err = -EIO;
	int i;

	for (i = 0; i < 3; i++) {
		memset(id, 0, sizeof(id));
		err = mipi_dsi_dcs_read(ctx->dsi, 0x04, id, sizeof(id));
		dev_info(dev, "panel ID 0x04 #%d: err=%zd data=%02x %02x %02x\n",
			 i, err, id[0], id[1], id[2]);
		if (err == (ssize_t)sizeof(id))
			break;
		msleep(20);
	}

	if (err != (ssize_t)sizeof(id)) {
		dev_info(dev, "panel ID read failed (%zd), assuming FocalTech FT8006S\n",
			 err);
		return HELITAI_FT8006S;
	}

	if (id[0] == 0xff && id[1] == 0x00 && id[2] == 0x00) {
		dev_info(dev, "detected FocalTech FT8006S panel\n");
		return HELITAI_FT8006S;
	}

	dev_info(dev, "detected Novatek NT36525B panel (ID %02x %02x %02x)\n",
		 id[0], id[1], id[2]);
	return HELITAI_NT36525B;
}

/* ------------------------------------------------------------------ */
/* drm_panel callbacks                                                */
/* ------------------------------------------------------------------ */

static int helitai_prepare(struct drm_panel *panel)
{
	struct helitai_panel *ctx = to_helitai_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int err;

	/*
	 * The first prepare() is also the only chance to tell the two panels
	 * apart: reset both the same way (the FT8006S sequence is harmless for
	 * the NT36525B) and read the ID while the DSI link is up.  The result
	 * is cached, later prepare() calls only re-run the model sequence.
	 */
	if (ctx->model == HELITAI_AUTO) {
		ft8006s_reset(ctx);
		ctx->model = helitai_detect(ctx);
	}

	if (ctx->model == HELITAI_NT36525B) {
		nt36525b_reset(ctx);
		err = nt36525b_init_sequence(ctx);
	} else {
		ft8006s_reset(ctx);
		err = ft8006s_init_sequence(ctx);
	}

	if (err < 0) {
		dev_err(dev, "failed to initialize panel: %d\n", err);
		if (ctx->reset_gpio)
			gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		return err;
	}

	return 0;
}

static int helitai_enable(struct drm_panel *panel)
{
	struct helitai_panel *ctx = to_helitai_panel(panel);
	int brightness = ctx->backlight ? backlight_get_brightness(ctx->backlight) : 180;
	int err;

	ctx->enabled = true;

	/* Vendor enables the backlight rail before applying brightness. */
	if (ctx->bl_gpio)
		gpiod_set_value_cansleep(ctx->bl_gpio, brightness > 0);

	err = mipi_dsi_dcs_set_display_brightness(ctx->dsi, brightness);
	if (err < 0)
		return err;

	return 0;
}

static int helitai_disable(struct drm_panel *panel)
{
	struct helitai_panel *ctx = to_helitai_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	int err;

	ctx->enabled = false;
	if (ctx->bl_gpio)
		gpiod_set_value_cansleep(ctx->bl_gpio, 0);

	if (ctx->model == HELITAI_NT36525B) {
		/* Vendor lcm_suspend_setting[]. */
		err = mipi_dsi_dcs_set_display_off(dsi);
		if (err < 0)
			return err;
		msleep(2);
		err = mipi_dsi_dcs_enter_sleep_mode(dsi);
		if (err < 0)
			return err;
		msleep(145);
		return 0;
	}

	err = mipi_dsi_dcs_set_display_off(dsi);
	if (err < 0)
		return err;
	msleep(20);

	err = mipi_dsi_dcs_enter_sleep_mode(dsi);
	if (err < 0)
		return err;
	msleep(120);

	err = helitai_write_seq(ctx, 0x17, (const u8[]){ 0x5a }, 1);
	if (err)
		return err;
	err = helitai_write_seq(ctx, 0x18, (const u8[]){ 0x5a }, 1);
	if (err)
		return err;

	msleep(150);

	return 0;
}

static int helitai_unprepare(struct drm_panel *panel)
{
	struct helitai_panel *ctx = to_helitai_panel(panel);

	/* Assert reset (physical low) while the panel is off. */
	if (ctx->reset_gpio)
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

/*
 * Both panels are driven with the FT8006S timing.  The DSI bit rate is
 * derived from .clock by the host (pixelclock * bpp / lanes), so 95000 kHz
 * with 4 lanes at RGB888 gives 570 Mbit/s per lane == the vendor
 * ft8006s PLL_CLOCK (285 MHz) * 2.
 *
 * The vendor NT36525B driver asks for 277 MHz * 2 = 554 Mbit/s, i.e. ~3%
 * less, with htotal 894 / vtotal 1620.  Keeping the slower vertical
 * blanking of the FT8006S is the safe direction: the NT36525B then runs at
 * 64.8 Hz with more blanking than it needs instead of less.  Keeping one
 * mode also means the mode can be served before the panel is identified
 * (get_modes() runs before the first prepare()).
 */
static const struct drm_display_mode helitai_mode = {
	.clock = 95000,
	.hdisplay = 720,
	.hsync_start = 720 + 48,
	.hsync_end = 720 + 48 + 16,
	.htotal = 720 + 48 + 16 + 45,
	.vdisplay = 1600,
	.vsync_start = 1600 + 115,
	.vsync_end = 1600 + 115 + 8,
	.vtotal = 1600 + 115 + 8 + 45,
	.width_mm = 68,
	.height_mm = 151,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int helitai_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &helitai_mode);
}

static int helitai_backlight_update(struct backlight_device *bl)
{
	struct helitai_panel *ctx = bl_get_data(bl);
	int brightness = backlight_get_brightness(bl);

	if (!ctx->enabled)
		return 0;

	if (ctx->bl_gpio)
		gpiod_set_value_cansleep(ctx->bl_gpio, brightness > 0);

	return mipi_dsi_dcs_set_display_brightness(ctx->dsi, brightness);
}

static const struct backlight_ops helitai_backlight_ops = {
	.update_status = helitai_backlight_update,
};

static const struct drm_panel_funcs helitai_panel_funcs = {
	.prepare = helitai_prepare,
	.enable = helitai_enable,
	.disable = helitai_disable,
	.unprepare = helitai_unprepare,
	.get_modes = helitai_get_modes,
};

static int helitai_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct helitai_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct helitai_panel, panel,
				   &helitai_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->model = (enum helitai_model)(uintptr_t)
		of_device_get_match_data(dev);

	if (helitai_model_override == HELITAI_FT8006S ||
	    helitai_model_override == HELITAI_NT36525B) {
		ctx->model = (enum helitai_model)helitai_model_override;
		dev_info(dev, "panel model forced to %s by module parameter\n",
			 ctx->model == HELITAI_NT36525B ? "NT36525B" : "FT8006S");
	}

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->bl_gpio = devm_gpiod_get_optional(dev, "backlight", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->bl_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->bl_gpio),
				     "failed to get backlight-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	{
		struct backlight_properties props = {
			.type = BACKLIGHT_RAW,
			.brightness = 180,
			.max_brightness = 255,
		};

		ctx->backlight = devm_backlight_device_register(dev, "panel-helitai",
							       dev, ctx,
							       &helitai_backlight_ops,
							       &props);
		if (IS_ERR(ctx->backlight))
			return dev_err_probe(dev, PTR_ERR(ctx->backlight),
					     "failed to register backlight\n");
	}

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE;

	ctx->panel.prepare_prev_first = true;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);

	return ret;
}

static void helitai_remove(struct mipi_dsi_device *dsi)
{
	struct helitai_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id helitai_of_match[] = {
	/* Generic compatible: detect the panel at prepare() time. */
	{ .compatible = "boe,helitai" },
	/* Specific compatibles force one model (e.g. older DTBs). */
	{ .compatible = "boe,ft8006s", .data = (void *)HELITAI_FT8006S },
	{ .compatible = "boe,nt36525b", .data = (void *)HELITAI_NT36525B },
	{ }
};
MODULE_DEVICE_TABLE(of, helitai_of_match);

static struct mipi_dsi_driver helitai_driver = {
	.probe = helitai_probe,
	.remove = helitai_remove,
	.driver = {
		.name = "panel-helitai",
		.of_match_table = helitai_of_match,
	},
};
module_mipi_dsi_driver(helitai_driver);

MODULE_AUTHOR("uniloader");
MODULE_DESCRIPTION("BOE Helitai FT8006S / NT36525B 720x1600 DSI panel");
MODULE_LICENSE("GPL");
