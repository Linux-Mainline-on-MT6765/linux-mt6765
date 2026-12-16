// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lenovo TB-X606F FT8201 1200x1920 MIPI-DSI panel
 *
 * Derived from the vendor panel_mipi_ft8201_video_1200p reference.  The
 * positive/negative panel bias (OCP2131 GPIOs 167/168) and its voltage
 * registers are firmware-owned and are deliberately not modelled here.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

struct lenovo_tb_x606f_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
};

static inline struct lenovo_tb_x606f_panel *
to_lenovo_tb_x606f_panel(struct drm_panel *panel)
{
	return container_of(panel, struct lenovo_tb_x606f_panel, panel);
}

static int lenovo_tb_x606f_panel_reset(struct lenovo_tb_x606f_panel *ctx)
{
	int ret;

	/* Logical 0 is physically high (deasserted) for GPIO_ACTIVE_LOW. */
	ret = gpiod_direction_output(ctx->reset_gpio, 0);
	if (ret)
		return ret;
	usleep_range(5000, 7000);

	ret = gpiod_direction_output(ctx->reset_gpio, 1);
	if (ret)
		return ret;
	usleep_range(5000, 7000);

	ret = gpiod_direction_output(ctx->reset_gpio, 0);
	if (ret)
		return ret;
	msleep(40);

	return 0;
}

static void lenovo_tb_x606f_panel_assert_reset(struct lenovo_tb_x606f_panel *ctx)
{
	int ret = gpiod_direction_output(ctx->reset_gpio, 1);

	if (ret)
		dev_err(&ctx->dsi->dev, "failed to assert panel reset: %d\n",
			ret);
}

static int lenovo_tb_x606f_panel_on(struct lenovo_tb_x606f_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 power_mode;
	ssize_t ret;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 30);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x50, 0x5a, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x00, 0x00, 0x34);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x50, 0x5a, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x00, 0x00, 0x00,
				     0x00, 0x2c, 0x01);

	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	ret = mipi_dsi_set_maximum_return_packet_size(dsi, 1);
	if (ret < 0)
		dev_warn(&dsi->dev,
			 "failed to request one-byte DCS maximum return size: %zd\n",
			 ret);

	ret = mipi_dsi_dcs_read(dsi, MIPI_DCS_GET_POWER_MODE, &power_mode, 1);
	if (ret == 1)
		dev_info(&dsi->dev, "DCS power mode 0x%02x\n", power_mode);
	else if (ret < 0)
		dev_warn(&dsi->dev,
			 "DCS 0x0a power-mode read failed: %zd\n", ret);
	else
		dev_warn(&dsi->dev,
			 "DCS 0x0a power-mode read returned %zd bytes, expected exactly 1\n",
			 ret);

	/*
	 * The vendor backlight path selects page 0x23 and then sends a
	 * separate short 0x90 duty.  The seven-byte init write above is not
	 * that duty, so replay the stock 0x7a level after every reset while
	 * DSI is still in command mode.
	 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x50, 0x5a, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x7a);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	return 0;
}

static int lenovo_tb_x606f_panel_off(struct lenovo_tb_x606f_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	mipi_dsi_msleep(&dsi_ctx, 30);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x04, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x05, 0x5a);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int lenovo_tb_x606f_panel_prepare(struct drm_panel *panel)
{
	struct lenovo_tb_x606f_panel *ctx = to_lenovo_tb_x606f_panel(panel);
	int ret;

	ret = lenovo_tb_x606f_panel_reset(ctx);
	if (ret) {
		dev_err(&ctx->dsi->dev, "failed to pulse panel reset: %d\n",
			ret);
		lenovo_tb_x606f_panel_assert_reset(ctx);
		return ret;
	}

	ret = lenovo_tb_x606f_panel_on(ctx);
	if (ret < 0) {
		dev_err(&ctx->dsi->dev, "failed to initialize panel: %d\n", ret);
		lenovo_tb_x606f_panel_assert_reset(ctx);
		return ret;
	}

	return 0;
}

static int lenovo_tb_x606f_panel_unprepare(struct drm_panel *panel)
{
	struct lenovo_tb_x606f_panel *ctx = to_lenovo_tb_x606f_panel(panel);
	int ret;

	ret = lenovo_tb_x606f_panel_off(ctx);
	if (ret) {
		dev_warn(&ctx->dsi->dev,
			 "failed to put panel into sleep: %d, asserting reset\n",
			 ret);
		lenovo_tb_x606f_panel_assert_reset(ctx);
		return ret;
	}

	/* The vendor suspend leaves reset deasserted (physical high). */
	ret = gpiod_direction_output(ctx->reset_gpio, 0);
	if (ret) {
		dev_warn(&ctx->dsi->dev, "failed to deassert panel reset: %d\n",
			 ret);
		return ret;
	}

	return 0;
}

/*
 * The vendor PLL_CLOCK is 508 MHz DDR, i.e. 1016 Mbps per lane.  mtk_dsi.c
 * derives the HS rate from mode.clock * 24 / 4, so 169333 kHz reproduces the
 * stock wire rate.  With the vendor 1232x2137 raster the nominal refresh is
 * about 64.3 Hz; the vendor LK log reports 60.52 Hz at PLL_CLOCK 513 MHz.
 * Neither value is a measured refresh rate for this kernel.
 */
static const struct drm_display_mode lenovo_tb_x606f_panel_mode = {
	.clock = 169333,
	.hdisplay = 1200,
	.hsync_start = 1200 + 12,
	.hsync_end = 1200 + 12 + 8,
	.htotal = 1200 + 12 + 8 + 12,
	.vdisplay = 1920,
	.vsync_start = 1920 + 177,
	.vsync_end = 1920 + 177 + 8,
	.vtotal = 1920 + 177 + 8 + 32,
	.width_mm = 139,
	.height_mm = 222,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int lenovo_tb_x606f_panel_get_modes(struct drm_panel *panel,
					   struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector,
						    &lenovo_tb_x606f_panel_mode);
}

static const struct drm_panel_funcs lenovo_tb_x606f_panel_funcs = {
	.prepare = lenovo_tb_x606f_panel_prepare,
	.unprepare = lenovo_tb_x606f_panel_unprepare,
	.get_modes = lenovo_tb_x606f_panel_get_modes,
};

static int lenovo_tb_x606f_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct lenovo_tb_x606f_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct lenovo_tb_x606f_panel, panel,
				   &lenovo_tb_x606f_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	/*
	 * Do not drive reset here: the firmware panel is live and must stay
	 * untouched until the atomic prepare path pulses it.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get panel reset GPIO\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void lenovo_tb_x606f_panel_remove(struct mipi_dsi_device *dsi)
{
	struct lenovo_tb_x606f_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id lenovo_tb_x606f_panel_of_match[] = {
	{ .compatible = "lenovo,tb-x606f-ft8201-panel" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lenovo_tb_x606f_panel_of_match);

static struct mipi_dsi_driver lenovo_tb_x606f_panel_driver = {
	.probe = lenovo_tb_x606f_panel_probe,
	.remove = lenovo_tb_x606f_panel_remove,
	.driver = {
		.name = "panel-lenovo-tb-x606f-ft8201",
		.of_match_table = lenovo_tb_x606f_panel_of_match,
	},
};
module_mipi_dsi_driver(lenovo_tb_x606f_panel_driver);

MODULE_DESCRIPTION("Lenovo TB-X606F FT8201 1200x1920 DSI panel");
MODULE_LICENSE("GPL");
