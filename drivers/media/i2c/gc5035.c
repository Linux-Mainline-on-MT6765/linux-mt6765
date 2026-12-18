// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC5035 5MP CMOS image sensor.
 *
 * The sensor exposes an 8-bit paged register space over a MIPI CCI
 * (I2C-compatible) control bus and a 2-lane MIPI CSI-2 output.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/minmax.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define GC5035_REG_PAGE_SELECT		CCI_REG8(0xfe)
#define GC5035_PAGE_0			0x00
#define GC5035_PAGE_1			0x01

#define GC5035_REG_CHIP_ID_H		CCI_REG8(0xf0)
#define GC5035_REG_CHIP_ID_L		CCI_REG8(0xf1)
#define GC5035_CHIP_ID			0x5035

#define GC5035_REG_STREAMING		CCI_REG8(0x3e)
#define GC5035_STREAM_ON		0x91
#define GC5035_STREAM_OFF		0x01

#define GC5035_REG_EXPOSURE_H		CCI_REG8(0x03)
#define GC5035_REG_EXPOSURE_L		CCI_REG8(0x04)
#define GC5035_REG_VTS_H		CCI_REG8(0x41)
#define GC5035_REG_VTS_L		CCI_REG8(0x42)
#define GC5035_REG_GAIN_ANALOG		CCI_REG8(0xb6)
#define GC5035_REG_GAIN_DIGITAL_H	CCI_REG8(0xb1)
#define GC5035_REG_GAIN_DIGITAL_L	CCI_REG8(0xb2)
#define GC5035_REG_TEST_PATTERN		CCI_REG8(0x8c)

#define GC5035_EXPOSURE_MIN		4
#define GC5035_EXPOSURE_MARGIN		16
#define GC5035_EXPOSURE_DEFAULT		600
#define GC5035_EXPOSURE_STEP		4
#define GC5035_GAIN_MIN			256
#define GC5035_GAIN_MAX			4096
#define GC5035_GAIN_DEFAULT		256
#define GC5035_VTS_MAX			0x3fff
#define GC5035_VTS_STEP			4
#define GC5035_MBUS_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
#define GC5035_DATA_LANES		2
#define GC5035_RGB_DEPTH		10
#define GC5035_DEFAULT_CLK_FREQ		(24 * HZ_PER_MHZ)
#define GC5035_LINK_FREQ_FULL		(438 * HZ_PER_MHZ)
#define GC5035_LINK_FREQ_BINNED		(219 * HZ_PER_MHZ)
#define GC5035_PIXEL_RATE_FULL		175200000
#define GC5035_PIXEL_RATE_BINNED	87600000
#define GC5035_NATIVE_WIDTH		2592
#define GC5035_NATIVE_HEIGHT		1944
#define GC5035_SLEEP_US			(1 * USEC_PER_MSEC)
#define GC5035_WAKE_US			(5 * USEC_PER_MSEC)

static const char *const gc5035_supply_name[] = {
	"dovdd",
	"dvdd",
	"avdd",
};

static const char *const gc5035_test_pattern_menu[] = {
	"Disabled",
	"Color bars",
};

static const s64 gc5035_link_freq_menu[] = {
	GC5035_LINK_FREQ_FULL,
	GC5035_LINK_FREQ_BINNED,
};

static const struct cci_reg_sequence gc5035_init_regs[] = {
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x40 },
	{ CCI_REG8(0xf5), 0xe9 },
	{ CCI_REG8(0xf6), 0x14 },
	{ CCI_REG8(0xf8), 0x49 },
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x36), 0x01 },
	{ CCI_REG8(0xd3), 0x87 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0xe7 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xee), 0x30 },
	{ CCI_REG8(0x87), 0x18 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0xda },
	{ CCI_REG8(0x9d), 0x0c },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x03 },
	{ CCI_REG8(0x0d), 0x07 },
	{ CCI_REG8(0x0e), 0xa8 },
	{ CCI_REG8(0x0f), 0x0a },
	{ CCI_REG8(0x10), 0x30 },
	{ CCI_REG8(0x11), 0x02 },
	{ CCI_REG8(0x17), 0x80 },
	{ CCI_REG8(0x19), 0x05 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x30), 0x03 },
	{ CCI_REG8(0x31), 0x03 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xd9), 0xc0 },
	{ CCI_REG8(0x1b), 0x20 },
	{ CCI_REG8(0x21), 0x48 },
	{ CCI_REG8(0x28), 0x22 },
	{ CCI_REG8(0x29), 0x58 },
	{ CCI_REG8(0x44), 0x20 },
	{ CCI_REG8(0x4b), 0x10 },
	{ CCI_REG8(0x4e), 0x1a },
	{ CCI_REG8(0x50), 0x11 },
	{ CCI_REG8(0x52), 0x33 },
	{ CCI_REG8(0x53), 0x44 },
	{ CCI_REG8(0x55), 0x10 },
	{ CCI_REG8(0x5b), 0x11 },
	{ CCI_REG8(0xc5), 0x02 },
	{ CCI_REG8(0x8c), 0x1a },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x33), 0x05 },
	{ CCI_REG8(0x32), 0x38 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x91), 0x80 },
	{ CCI_REG8(0x92), 0x28 },
	{ CCI_REG8(0x93), 0x20 },
	{ CCI_REG8(0x95), 0xa0 },
	{ CCI_REG8(0x96), 0xe0 },
	{ CCI_REG8(0xd5), 0xfc },
	{ CCI_REG8(0x97), 0x28 },
	{ CCI_REG8(0x16), 0x0c },
	{ CCI_REG8(0x1a), 0x1a },
	{ CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0x20), 0x10 },
	{ CCI_REG8(0x46), 0xe3 },
	{ CCI_REG8(0x4a), 0x04 },
	{ CCI_REG8(0x54), 0x02 },
	{ CCI_REG8(0x62), 0x00 },
	{ CCI_REG8(0x72), 0xcf },
	{ CCI_REG8(0x73), 0xc9 },
	{ CCI_REG8(0x7a), 0x05 },
	{ CCI_REG8(0x7d), 0xcc },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0xce), 0x98 },
	{ CCI_REG8(0xd0), 0xb2 },
	{ CCI_REG8(0xd2), 0x40 },
	{ CCI_REG8(0xe6), 0xe0 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x12), 0x01 },
	{ CCI_REG8(0x13), 0x01 },
	{ CCI_REG8(0x14), 0x01 },
	{ CCI_REG8(0x15), 0x02 },
	{ CCI_REG8(0x22), 0x7c },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x00 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xb0), 0x6e },
	{ CCI_REG8(0xb1), 0x01 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb3), 0x00 },
	{ CCI_REG8(0xb4), 0x00 },
	{ CCI_REG8(0xb6), 0x00 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x53), 0x00 },
	{ CCI_REG8(0x89), 0x03 },
	{ CCI_REG8(0x60), 0x40 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x42), 0x21 },
	{ CCI_REG8(0x49), 0x03 },
	{ CCI_REG8(0x4a), 0xff },
	{ CCI_REG8(0x4b), 0xc0 },
	{ CCI_REG8(0x55), 0x00 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x41), 0x28 },
	{ CCI_REG8(0x4c), 0x00 },
	{ CCI_REG8(0x4d), 0x00 },
	{ CCI_REG8(0x4e), 0x3c },
	{ CCI_REG8(0x44), 0x08 },
	{ CCI_REG8(0x48), 0x01 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x08 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x07 },
	{ CCI_REG8(0x95), 0x07 },
	{ CCI_REG8(0x96), 0x98 },
	{ CCI_REG8(0x97), 0x0a },
	{ CCI_REG8(0x98), 0x20 },
	{ CCI_REG8(0x99), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x02), 0x57 },
	{ CCI_REG8(0x03), 0xb7 },
	{ CCI_REG8(0x15), 0x14 },
	{ CCI_REG8(0x18), 0x0f },
	{ CCI_REG8(0x21), 0x22 },
	{ CCI_REG8(0x22), 0x06 },
	{ CCI_REG8(0x23), 0x48 },
	{ CCI_REG8(0x24), 0x12 },
	{ CCI_REG8(0x25), 0x28 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x58 },
	{ CCI_REG8(0x2b), 0x08 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x01 },
};

static const struct cci_reg_sequence gc5035_preview_regs[] = {
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x01 },
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x40 },
	{ CCI_REG8(0xf5), 0xe4 },
	{ CCI_REG8(0xf6), 0x14 },
	{ CCI_REG8(0xf8), 0x49 },
	{ CCI_REG8(0xf9), 0x12 },
	{ CCI_REG8(0xfa), 0x01 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x36), 0x01 },
	{ CCI_REG8(0xd3), 0x87 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x33), 0x20 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x87 },
	{ CCI_REG8(0xf7), 0x11 },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xee), 0x30 },
	{ CCI_REG8(0x87), 0x18 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0xda },
	{ CCI_REG8(0x9d), 0x0c },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x03 },
	{ CCI_REG8(0x0d), 0x07 },
	{ CCI_REG8(0x0e), 0xa8 },
	{ CCI_REG8(0x0f), 0x0a },
	{ CCI_REG8(0x10), 0x30 },
	{ CCI_REG8(0x21), 0x60 },
	{ CCI_REG8(0x29), 0x30 },
	{ CCI_REG8(0x44), 0x18 },
	{ CCI_REG8(0x4e), 0x20 },
	{ CCI_REG8(0x8c), 0x20 },
	{ CCI_REG8(0x91), 0x15 },
	{ CCI_REG8(0x92), 0x3a },
	{ CCI_REG8(0x93), 0x20 },
	{ CCI_REG8(0x95), 0x45 },
	{ CCI_REG8(0x96), 0x35 },
	{ CCI_REG8(0xd5), 0xf0 },
	{ CCI_REG8(0x97), 0x20 },
	{ CCI_REG8(0x1f), 0x19 },
	{ CCI_REG8(0xce), 0x9b },
	{ CCI_REG8(0xd0), 0xb3 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x14), 0x02 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x49), 0x00 },
	{ CCI_REG8(0x4a), 0x01 },
	{ CCI_REG8(0x4b), 0xf8 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x4e), 0x06 },
	{ CCI_REG8(0x44), 0x02 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x04 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x03 },
	{ CCI_REG8(0x95), 0x03 },
	{ CCI_REG8(0x96), 0xcc },
	{ CCI_REG8(0x97), 0x05 },
	{ CCI_REG8(0x98), 0x10 },
	{ CCI_REG8(0x99), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x02), 0x58 },
	{ CCI_REG8(0x22), 0x03 },
	{ CCI_REG8(0x26), 0x06 },
	{ CCI_REG8(0x29), 0x03 },
	{ CCI_REG8(0x2b), 0x06 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
};

static const struct cci_reg_sequence gc5035_capture_regs[] = {
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x01 },
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xf4), 0x40 },
	{ CCI_REG8(0xf5), 0xe9 },
	{ CCI_REG8(0xf6), 0x14 },
	{ CCI_REG8(0xf8), 0x49 },
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfc), 0x81 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x36), 0x01 },
	{ CCI_REG8(0xd3), 0x87 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0xe7 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8f },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xee), 0x30 },
	{ CCI_REG8(0x87), 0x18 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0xda },
	{ CCI_REG8(0x9d), 0x0c },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x03 },
	{ CCI_REG8(0x0d), 0x07 },
	{ CCI_REG8(0x0e), 0xa8 },
	{ CCI_REG8(0x0f), 0x0a },
	{ CCI_REG8(0x10), 0x30 },
	{ CCI_REG8(0x21), 0x48 },
	{ CCI_REG8(0x29), 0x58 },
	{ CCI_REG8(0x44), 0x20 },
	{ CCI_REG8(0x4e), 0x1a },
	{ CCI_REG8(0x8c), 0x1a },
	{ CCI_REG8(0x91), 0x80 },
	{ CCI_REG8(0x92), 0x28 },
	{ CCI_REG8(0x93), 0x20 },
	{ CCI_REG8(0x95), 0xa0 },
	{ CCI_REG8(0x96), 0xe0 },
	{ CCI_REG8(0xd5), 0xfc },
	{ CCI_REG8(0x97), 0x28 },
	{ CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0xce), 0x98 },
	{ CCI_REG8(0xd0), 0xb2 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x14), 0x01 },
	{ CCI_REG8(0x15), 0x02 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 },
	{ CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x49), 0x03 },
	{ CCI_REG8(0x4a), 0xff },
	{ CCI_REG8(0x4b), 0xc0 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x4e), 0x3c },
	{ CCI_REG8(0x44), 0x08 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x08 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x07 },
	{ CCI_REG8(0x95), 0x07 },
	{ CCI_REG8(0x96), 0x98 },
	{ CCI_REG8(0x97), 0x0a },
	{ CCI_REG8(0x98), 0x20 },
	{ CCI_REG8(0x99), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x02), 0x57 },
	{ CCI_REG8(0x22), 0x06 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2b), 0x08 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 },
	{ CCI_REG8(0xfe), 0x00 },
};

static const struct gc5035_agc {
	u16 gain;
	u8 reg;
} gc5035_agc_params[] = {
	{ 256, 0 },
	{ 302, 1 },
	{ 358, 2 },
	{ 425, 3 },
	{ 502, 8 },
	{ 599, 9 },
	{ 717, 10 },
	{ 845, 11 },
	{ 998, 12 },
	{ 1203, 13 },
	{ 1434, 14 },
	{ 1710, 15 },
	{ 1997, 16 },
	{ 2355, 17 },
	{ 2816, 18 },
	{ 3318, 19 },
	{ 3994, 20 },
};

struct gc5035_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_def;
	u32 vts_min;
	u64 pixel_rate;
	u8 link_freq_index;
	const struct cci_reg_sequence *regs;
	u32 num_regs;
};

static const struct gc5035_mode gc5035_modes[] = {
	{
		.width = GC5035_NATIVE_WIDTH,
		.height = GC5035_NATIVE_HEIGHT,
		.hts = 2920,
		.vts_def = 2008,
		.vts_min = 2008,
		.pixel_rate = GC5035_PIXEL_RATE_FULL,
		.link_freq_index = 0,
		.regs = gc5035_capture_regs,
		.num_regs = ARRAY_SIZE(gc5035_capture_regs),
	}, {
		.width = 1296,
		.height = 972,
		.hts = 1460,
		.vts_def = 2008,
		.vts_min = 2008,
		.pixel_rate = GC5035_PIXEL_RATE_BINNED,
		.link_freq_index = 1,
		.regs = gc5035_preview_regs,
		.num_regs = ARRAY_SIZE(gc5035_preview_regs),
	},
};

struct gc5035 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;

	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc5035_supply_name)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct gc5035_mode *cur_mode;
};

static inline struct gc5035 *to_gc5035(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc5035, sd);
}

static int gc5035_select_page(struct gc5035 *sensor, u8 page)
{
	return cci_write(sensor->regmap, GC5035_REG_PAGE_SELECT, page, NULL);
}

static int gc5035_write_regs(struct gc5035 *sensor, u8 page,
			     const struct cci_reg_sequence *regs,
			     unsigned int num_regs)
{
	struct cci_reg_sequence seq[4];
	unsigned int i;

	if (num_regs > ARRAY_SIZE(seq) - 1)
		return -EINVAL;

	seq[0].reg = GC5035_REG_PAGE_SELECT;
	seq[0].val = page;
	for (i = 0; i < num_regs; i++)
		seq[i + 1] = regs[i];

	return cci_multi_reg_write(sensor->regmap, seq, num_regs + 1, NULL);
}

static int gc5035_write_reg(struct gc5035 *sensor, u8 page, u32 reg, u64 val)
{
	const struct cci_reg_sequence seq = {
		.reg = reg,
		.val = val,
	};

	return gc5035_write_regs(sensor, page, &seq, 1);
}

static int gc5035_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5035 *sensor = to_gc5035(sd);
	struct clk *parent;
	int ret;

	/*
	 * Vendor PASCALD_HLT_FRONT_GC5035 sequence: PDN low, RST low, then
	 * DOVDD/DVDD/AVDD, MIPI switch high (pinctrl default), RST high,
	 * PDN high, and only then MCLK.
	 */
	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 1);
	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(3000, 3500);

	ret = regulator_enable(sensor->supplies[0].consumer);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = regulator_enable(sensor->supplies[1].consumer);
	if (ret)
		goto err_dvdd;
	usleep_range(1000, 1500);
	ret = regulator_enable(sensor->supplies[2].consumer);
	if (ret)
		goto err_avdd;
	usleep_range(3000, 3500);

	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(3000, 3500);
	if (sensor->pwdn_gpio) {
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 0);
		usleep_range(3000, 3500);
	}

	/*
	 * CMMCLK1 comes from topckgen CAMTG1_SEL only. The camsys CAMTG gate
	 * runs off mm_ck (273 MHz) and is not in the sensor MCLK path; make
	 * sure xclk is at 24 MHz before enabling it.
	 */
	ret = clk_set_rate(sensor->xclk, GC5035_DEFAULT_CLK_FREQ);
	if (ret)
		dev_warn(dev, "power_on: xclk set_rate ret=%d\n", ret);
	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto err_clk;
	usleep_range(3000, 3500);

	parent = clk_get_parent(sensor->xclk);
	dev_info(dev,
		 "power_on: rails %d/%d/%d xclk=%lu parent=%lu reset=%d pwdn=%d\n",
		 regulator_is_enabled(sensor->supplies[0].consumer),
		 regulator_is_enabled(sensor->supplies[1].consumer),
		 regulator_is_enabled(sensor->supplies[2].consumer),
		 clk_get_rate(sensor->xclk),
		 parent ? clk_get_rate(parent) : 0,
		 gpiod_get_value_cansleep(sensor->reset_gpio),
		 sensor->pwdn_gpio ?
			 gpiod_get_value_cansleep(sensor->pwdn_gpio) : -1);
	return 0;

err_clk:
	regulator_disable(sensor->supplies[2].consumer);
err_avdd:
	regulator_disable(sensor->supplies[1].consumer);
err_dvdd:
	regulator_disable(sensor->supplies[0].consumer);
	return ret;
}

static int gc5035_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5035 *sensor = to_gc5035(sd);

	clk_disable_unprepare(sensor->xclk);
	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 1);
	usleep_range(GC5035_SLEEP_US, GC5035_SLEEP_US + 500);

	regulator_disable(sensor->supplies[2].consumer);
	regulator_disable(sensor->supplies[1].consumer);
	regulator_disable(sensor->supplies[0].consumer);

	return 0;
}

static int gc5035_identify(struct gc5035 *sensor)
{
	u64 id_high, id_low, chip_id;
	int ret;

	ret = gc5035_select_page(sensor, GC5035_PAGE_0);
	if (ret)
		return ret;

	ret = cci_read(sensor->regmap, GC5035_REG_CHIP_ID_H, &id_high, NULL);
	if (ret)
		return ret;

	ret = cci_read(sensor->regmap, GC5035_REG_CHIP_ID_L, &id_low, NULL);
	if (ret)
		return ret;

	chip_id = (id_high << 8) | id_low;
	if (chip_id != GC5035_CHIP_ID) {
		dev_err(sensor->dev, "chip id mismatch: 0x%04llx != 0x%04x\n",
			chip_id, GC5035_CHIP_ID);
		return -ENXIO;
	}

	dev_info(sensor->dev, "chip id 0x%04llx\n", chip_id);

	return 0;
}

static int gc5035_set_gain(struct gc5035 *sensor, u32 gain)
{
	struct cci_reg_sequence regs[3];
	u32 digital_gain;
	unsigned int i;

	for (i = ARRAY_SIZE(gc5035_agc_params) - 1; i > 0; i--)
		if (gain >= gc5035_agc_params[i].gain)
			break;

	digital_gain = gain * 256 / gc5035_agc_params[i].gain;

	regs[0].reg = GC5035_REG_GAIN_ANALOG;
	regs[0].val = gc5035_agc_params[i].reg;
	regs[1].reg = GC5035_REG_GAIN_DIGITAL_H;
	regs[1].val = (digital_gain >> 8) & 0x0f;
	regs[2].reg = GC5035_REG_GAIN_DIGITAL_L;
	regs[2].val = digital_gain & 0xfc;

	return gc5035_write_regs(sensor, GC5035_PAGE_0, regs, 3);
}

static int gc5035_start_streaming(struct gc5035 *sensor)
{
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(sensor->regmap, gc5035_init_regs,
				  ARRAY_SIZE(gc5035_init_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = cci_multi_reg_write(sensor->regmap, sensor->cur_mode->regs,
				  sensor->cur_mode->num_regs, NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_rpm_put;

	ret = gc5035_write_reg(sensor, GC5035_PAGE_0, GC5035_REG_STREAMING,
			       GC5035_STREAM_ON);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int gc5035_stop_streaming(struct gc5035 *sensor)
{
	int ret;

	ret = gc5035_write_reg(sensor, GC5035_PAGE_0, GC5035_REG_STREAMING,
			       GC5035_STREAM_OFF);
	if (ret)
		dev_err(sensor->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put(sensor->dev);
	return ret;
}

static int gc5035_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct gc5035 *sensor = to_gc5035(sd);
	struct v4l2_subdev_state *state;
	int ret;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (enable)
		ret = gc5035_start_streaming(sensor);
	else
		ret = gc5035_stop_streaming(sensor);

	v4l2_subdev_unlock_state(state);

	return ret;
}

static int gc5035_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = GC5035_MBUS_CODE;

	return 0;
}

static int gc5035_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != GC5035_MBUS_CODE)
		return -EINVAL;

	if (fse->index >= ARRAY_SIZE(gc5035_modes))
		return -EINVAL;

	fse->min_width = gc5035_modes[fse->index].width;
	fse->max_width = gc5035_modes[fse->index].width;
	fse->min_height = gc5035_modes[fse->index].height;
	fse->max_height = gc5035_modes[fse->index].height;

	return 0;
}

static void gc5035_update_pad_format(const struct gc5035_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = GC5035_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->colorspace);
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc5035_update_cur_mode_controls(struct gc5035 *sensor,
					   const struct gc5035_mode *mode)
{
	s64 exposure_max, h_blank, v_blank_max;
	int ret;

	v_blank_max = (GC5035_VTS_MAX - mode->height) &
		      ~(GC5035_VTS_STEP - 1);
	ret = __v4l2_ctrl_modify_range(sensor->vblank,
				       mode->vts_min - mode->height,
				       v_blank_max, GC5035_VTS_STEP,
				       mode->vts_def - mode->height);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->vblank,
				 mode->vts_def - mode->height);
	if (ret)
		return ret;

	h_blank = mode->hts - mode->width;
	ret = __v4l2_ctrl_s_ctrl(sensor->hblank, h_blank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl_int64(sensor->pixel_rate, mode->pixel_rate);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	exposure_max = mode->vts_def - GC5035_EXPOSURE_MARGIN;
	return __v4l2_ctrl_modify_range(sensor->exposure,
					GC5035_EXPOSURE_MIN, exposure_max,
					GC5035_EXPOSURE_STEP,
					min_t(s64, GC5035_EXPOSURE_DEFAULT,
					      exposure_max));
}

static int gc5035_set_format(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	struct gc5035 *sensor = to_gc5035(sd);
	struct v4l2_mbus_framefmt *mbus_fmt;
	struct v4l2_rect *crop;
	const struct gc5035_mode *mode;

	mode = v4l2_find_nearest_size(gc5035_modes, ARRAY_SIZE(gc5035_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);

	crop = v4l2_subdev_state_get_crop(state, 0);
	crop->width = mode->width;
	crop->height = mode->height;

	gc5035_update_pad_format(mode, &fmt->format);
	mbus_fmt = v4l2_subdev_state_get_format(state, 0);
	*mbus_fmt = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	sensor->cur_mode = mode;

	return gc5035_update_cur_mode_controls(sensor, mode);
}

static int gc5035_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		break;
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = GC5035_NATIVE_WIDTH;
		sel->r.height = GC5035_NATIVE_HEIGHT;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int gc5035_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.code = GC5035_MBUS_CODE,
			.width = GC5035_NATIVE_WIDTH,
			.height = GC5035_NATIVE_HEIGHT,
		},
	};

	return gc5035_set_format(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops gc5035_video_ops = {
	.s_stream = gc5035_s_stream,
};

static const struct v4l2_subdev_pad_ops gc5035_pad_ops = {
	.enum_mbus_code = gc5035_enum_mbus_code,
	.enum_frame_size = gc5035_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc5035_set_format,
	.get_selection = gc5035_get_selection,
};

static const struct v4l2_subdev_ops gc5035_subdev_ops = {
	.video = &gc5035_video_ops,
	.pad = &gc5035_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc5035_internal_ops = {
	.init_state = gc5035_init_state,
};

static int gc5035_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc5035 *sensor = container_of(ctrl->handler, struct gc5035,
					     ctrls);
	struct cci_reg_sequence regs[2];
	s64 exposure_max;
	u32 val;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = sensor->cur_mode->height + ctrl->val -
			       GC5035_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(sensor->exposure,
					 GC5035_EXPOSURE_MIN, exposure_max,
					 GC5035_EXPOSURE_STEP,
					 min_t(s64, GC5035_EXPOSURE_DEFAULT,
					       exposure_max));
	}

	if (pm_runtime_get_if_active(sensor->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		val = ctrl->val & ~(GC5035_EXPOSURE_STEP - 1);
		regs[0].reg = GC5035_REG_EXPOSURE_H;
		regs[0].val = (val >> 8) & 0x3f;
		regs[1].reg = GC5035_REG_EXPOSURE_L;
		regs[1].val = val & 0xff;
		ret = gc5035_write_regs(sensor, GC5035_PAGE_0, regs, 2);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc5035_set_gain(sensor, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		val = (sensor->cur_mode->height + ctrl->val) &
		      ~(GC5035_VTS_STEP - 1);
		regs[0].reg = GC5035_REG_VTS_H;
		regs[0].val = (val >> 8) & 0x3f;
		regs[1].reg = GC5035_REG_VTS_L;
		regs[1].val = val & 0xff;
		ret = gc5035_write_regs(sensor, GC5035_PAGE_0, regs, 2);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = gc5035_write_reg(sensor, GC5035_PAGE_1,
				       GC5035_REG_TEST_PATTERN,
				       ctrl->val ? 0x11 : 0x10);
		break;
	default:
		break;
	}

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc5035_ctrl_ops = {
	.s_ctrl = gc5035_set_ctrl,
};

static int gc5035_init_controls(struct gc5035 *sensor)
{
	const struct gc5035_mode *mode = &gc5035_modes[0];
	const struct v4l2_ctrl_ops *ops = &gc5035_ctrl_ops;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *ctrl_hdlr = &sensor->ctrls;
	s64 exposure_max, h_blank, v_blank_max;
	int ret;

	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 10);
	if (ret)
		return ret;

	sensor->pixel_rate =
		v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_PIXEL_RATE,
				  GC5035_PIXEL_RATE_BINNED,
				  GC5035_PIXEL_RATE_FULL, 1,
				  mode->pixel_rate);
	if (sensor->pixel_rate)
		sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, ops, V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(gc5035_link_freq_menu) - 1,
				       0, gc5035_link_freq_menu);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	h_blank = mode->hts - mode->width;
	sensor->hblank = v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_HBLANK,
					   0, 0x1fff, 1, h_blank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v_blank_max = (GC5035_VTS_MAX - mode->height) &
		      ~(GC5035_VTS_STEP - 1);
	sensor->vblank = v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   v_blank_max, GC5035_VTS_STEP,
					   mode->vts_def - mode->height);

	exposure_max = mode->vts_def - GC5035_EXPOSURE_MARGIN;
	sensor->exposure =
		v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_EXPOSURE,
				  GC5035_EXPOSURE_MIN, exposure_max,
				  GC5035_EXPOSURE_STEP,
				  min_t(s64, GC5035_EXPOSURE_DEFAULT,
					exposure_max));

	v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_ANALOGUE_GAIN,
			  GC5035_GAIN_MIN, GC5035_GAIN_MAX, 1,
			  GC5035_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(gc5035_test_pattern_menu) - 1,
				     0, 0, gc5035_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		goto error_ctrls;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, ops, &props);
	if (ret)
		goto error_ctrls;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_ctrls;
	}

	sensor->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_ctrls:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static int gc5035_parse_fwnode(struct gc5035 *sensor)
{
	struct device *dev = sensor->dev;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	unsigned long link_freq_bitmap;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0,
						   FWNODE_GRAPH_ENDPOINT_NEXT |
						   FWNODE_GRAPH_DEVICE_DISABLED);
	if (!endpoint) {
		dev_warn(dev, "no CSI-2 endpoint, using 2 lanes / 438 MHz defaults\n");
		return 0;
	}

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	if (ret) {
		dev_err_probe(dev, ret, "failed to parse CSI-2 endpoint\n");
		goto out;
	}

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != GC5035_DATA_LANES) {
		dev_err(dev, "only %u-lane CSI-2 is supported\n",
			GC5035_DATA_LANES);
		ret = -EINVAL;
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       gc5035_link_freq_menu,
				       ARRAY_SIZE(gc5035_link_freq_menu),
				       &link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
out:
	fwnode_handle_put(endpoint);
	return ret;
}

static int gc5035_get_regulators(struct device *dev, struct gc5035 *sensor)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gc5035_supply_name); i++)
		sensor->supplies[i].supply = gc5035_supply_name[i];

	return devm_regulator_bulk_get(dev, ARRAY_SIZE(gc5035_supply_name),
				       sensor->supplies);
}

static int gc5035_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc5035 *sensor;
	int ret;

	sensor = devm_kzalloc_obj(dev, *sensor);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;

	ret = gc5035_parse_fwnode(sensor);
	if (ret)
		return ret;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init CCI\n");

	sensor->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC5035_DEFAULT_CLK_FREQ);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get xclk\n");


	ret = gc5035_get_regulators(dev, sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	sensor->pwdn_gpio = devm_gpiod_get_optional(dev, "pwdn",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->pwdn_gpio),
				     "failed to get pwdn gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc5035_subdev_ops);
	sensor->sd.internal_ops = &gc5035_internal_ops;
	sensor->cur_mode = &gc5035_modes[0];

	ret = gc5035_init_controls(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init controls\n");

	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sensor->sd.dev = dev;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_media;

	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto err_pm;

	dev_info(dev, "probe: resume ret=%d xclk=%lu reset=%d pwdn=%d\n",
		 ret, clk_get_rate(sensor->xclk),
		 gpiod_get_value_cansleep(sensor->reset_gpio),
		 sensor->pwdn_gpio ?
			 gpiod_get_value_cansleep(sensor->pwdn_gpio) : -1);

	ret = gc5035_identify(sensor);
	pm_runtime_put_autosuspend(dev);
	if (ret)
		goto err_pm;

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		gc5035_power_off(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_media:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	return ret;
}

static void gc5035_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc5035 *sensor = to_gc5035(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc5035_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id gc5035_of_match[] = {
	{ .compatible = "galaxycore,gc5035" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc5035_of_match);

static const struct dev_pm_ops gc5035_pm_ops = {
	RUNTIME_PM_OPS(gc5035_power_off, gc5035_power_on, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static struct i2c_driver gc5035_i2c_driver = {
	.driver = {
		.name = "gc5035",
		.of_match_table = gc5035_of_match,
		.pm = pm_ptr(&gc5035_pm_ops),
	},
	.probe = gc5035_probe,
	.remove = gc5035_remove,
};
module_i2c_driver(gc5035_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC5035 camera sensor driver");
MODULE_LICENSE("GPL");
