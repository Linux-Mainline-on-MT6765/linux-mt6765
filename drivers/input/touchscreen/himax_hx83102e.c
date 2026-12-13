// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Himax hx83102e touchscreens
 *
 * Copyright (C) 2022 Job Noorman <job@noorman.info>
 *
 * HX83102E support
 * Copyright (C) 2026 Anaël Rosset <bakoubak85@gmail.com>
 * Copyright (C) 2024 Felix Kaechele <felix@kaechele.ca>
 *
 * This code is based on "Himax Android Driver Sample Code for QCT platform":
 *
 * Copyright (C) 2017 Himax Corporation.
 */

#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/string.h>

#define HIMAX_MAX_POINTS			10
/* Stock defined 10 touch points. */
#define HIMAX_EVENT_ALL_SIZE			128
#define HIMAX_I2C_RETRY_TIMES			3
/* The I2C retry count is set to 3 on stock. */

#define HIMAX_AHB_ADDR_BYTE_0			0x00
#define HIMAX_AHB_ADDR_WDATA_BYTE_0		0x04
#define HIMAX_AHB_ADDR_RDATA_BYTE_0		0x08
#define HIMAX_AHB_ADDR_ACCESS_DIRECTION		0x0c
#define HIMAX_AHB_ADDR_INCR4			0x0d
#define HIMAX_AHB_ADDR_CONTI			0x13
#define HIMAX_AHB_ADDR_EVENT_STACK		0x30
#define HIMAX_AHB_ADDR_I2C_PSW_LB		0x31
#define HIMAX_AHB_ADDR_I2C_PSW_UB		0x32

#define HIMAX_AHB_CMD_ACCESS_DIRECTION_READ	0x00
#define HIMAX_AHB_CMD_INCR4			0x10
#define HIMAX_AHB_CMD_CONTI			0x31
#define HIMAX_AHB_CMD_I2C_PSW_LB		0x27
#define HIMAX_AHB_CMD_I2C_PSW_UB		0x95

#define HIMAX_REG_ADDR_ICID			0x900000d0
#define HX83102E_REG_CTRL_FW_ISR		0x9000005c
#define HX83102E_REG_CS_CENTRAL_STATE		0x900000a8
#define HX83102E_REG_TCON_RST			0x80020020
#define HX83102E_REG_FW_VER			0x10007004
#define HX83102E_REG_FLASH_RELOAD_2		0x100072c0
#define HX83102E_REG_RAW_OUT_SEL		0x100072ec
#define HX83102E_REG_FLASH_RELOAD_1		0x10007f00
#define HX83102E_REG_SORTING_MODE_EN		0x10007f04

#define HX83102E_CMD_FW_STOP			0x000000a5
#define HX83102E_STATE_ACTIVE			0x05
#define HX83102E_STATE_SAFE_MODE		0x0c
#define HX83102E_RELOAD_MARKER_1		0x3aa3
#define HX83102E_RELOAD_MARKER_2		0xc072

#define HIMAX_EVENT_POINTS_MASK			GENMASK(3, 0)
#define HIMAX_EVENT_RAW_SEL_SHIFT		4
#define HIMAX_EVENT_RAW_SEL_COORD_ONLY		0x0f
#define HIMAX_EVENT_NO_TOUCH			0xff

#define HIMAX_INVALID_COORD			0xffff

/* Above values are extraced from Lenovo Tab M10HD's downstream Linux 4.19. */

struct __attribute__((packed)) himax_event_point {
	__be16 x;
	__be16 y;
};

struct __attribute__((packed)) himax_event {
	struct himax_event_point points[HIMAX_MAX_POINTS];
	u8 majors[HIMAX_MAX_POINTS];
	u8 pad0[2];
	u8 num_points;
	u8 pad1[2];
	u8 checksum_fix;
};

/* Assert here so it does not produce a sneaky bug if the structure happens to be modified */
static_assert(sizeof(struct himax_event) == 56);

struct himax_ts_data;
struct himax_chip {
	u32 id;
	u32 id_mask;
	int (*check_id)(struct himax_ts_data *ts);
	int (*power_on_init)(struct himax_ts_data *ts);
	int (*read_events)(struct himax_ts_data *ts, void *buf, size_t length);
};

struct himax_ts_data {
	const struct himax_chip *chip;
	struct gpio_desc *gpiod_rst;
	struct input_dev *input_dev;
	struct i2c_client *client;
	struct touchscreen_properties props;
	struct drm_panel_follower panel_follower;
	struct mutex state_lock;
	bool is_panel_follower;
	bool prepared;
	bool suspended;
	bool irq_enabled;
	bool touch_down;
};

static int himax_i2c_send(struct himax_ts_data *ts, const u8 *buf, size_t len)
{
	int retry;
	int ret = -EIO;

	for (retry = 0; retry < HIMAX_I2C_RETRY_TIMES; retry++) {
		ret = i2c_master_send(ts->client, buf, len);
		if (ret == len)
			return 0;
		if (ret >= 0)
			ret = -EIO;

		if (retry + 1 < HIMAX_I2C_RETRY_TIMES)
			usleep_range(1000, 1500);
	}

	return ret;
}

static int himax_write_reg8(struct himax_ts_data *ts, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };

	return himax_i2c_send(ts, buf, sizeof(buf));
}

static int himax_read_reg(struct himax_ts_data *ts, u8 reg, void *buf,
			  size_t length)
{
	int retry;
	int ret = -EIO;

	struct i2c_msg msgs[] = {
		{
			.addr = ts->client->addr,
			.flags = 0,
			.len = sizeof(reg),
			.buf = &reg,
		},
		{
			.addr = ts->client->addr,
			.flags = I2C_M_RD,
			.len = length,
			.buf = buf,
		},
	};

	for (retry = 0; retry < HIMAX_I2C_RETRY_TIMES; retry++) {
		ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));
		if (ret == ARRAY_SIZE(msgs))
			return 0;
		if (ret >= 0)
			ret = -EIO;

		if (retry + 1 < HIMAX_I2C_RETRY_TIMES)
			usleep_range(1000, 1500);
	}

	return ret;
}

static int himax_bus_enable_burst(struct himax_ts_data *ts, bool auto_incr4)
{
	int error;

	error = himax_write_reg8(ts, HIMAX_AHB_ADDR_CONTI,
				 HIMAX_AHB_CMD_CONTI);
	if (error)
		return error;

	return himax_write_reg8(ts, HIMAX_AHB_ADDR_INCR4,
				HIMAX_AHB_CMD_INCR4 | (auto_incr4 ? 1 : 0));
}

static int himax_ahb_read32(struct himax_ts_data *ts, u32 address, u32 *val)
{
	__le32 addr_le = cpu_to_le32(address);
	__le32 val_le;
	u8 addr_buf[5];
	int error;

	error = himax_bus_enable_burst(ts, false);
	if (error)
		return error;

	addr_buf[0] = HIMAX_AHB_ADDR_BYTE_0;
	memcpy(&addr_buf[1], &addr_le, sizeof(addr_le));

	error = himax_i2c_send(ts, addr_buf, sizeof(addr_buf));
	if (error)
		return error;

	error = himax_write_reg8(ts, HIMAX_AHB_ADDR_ACCESS_DIRECTION,
				 HIMAX_AHB_CMD_ACCESS_DIRECTION_READ);
	if (error)
		return error;

	error = himax_read_reg(ts, HIMAX_AHB_ADDR_RDATA_BYTE_0, &val_le,
			       sizeof(val_le));
	if (error)
		return error;

	*val = le32_to_cpu(val_le);
	return 0;
}

/* Write 4-byte AHB address (0x00..0x03) and 4-byte data (0x04..0x07). */
static int himax_ahb_write32(struct himax_ts_data *ts, u32 address, u32 val)
{
	__le32 addr_le = cpu_to_le32(address);
	__le32 val_le = cpu_to_le32(val);
	u8 buf[9];
	int error;

	error = himax_bus_enable_burst(ts, false);
	if (error)
		return error;

	buf[0] = HIMAX_AHB_ADDR_BYTE_0;
	memcpy(&buf[1], &addr_le, sizeof(addr_le));
	memcpy(&buf[1 + HIMAX_AHB_ADDR_WDATA_BYTE_0], &val_le, sizeof(val_le));

	return himax_i2c_send(ts, buf, sizeof(buf));
}

static void himax_reset(struct himax_ts_data *ts)
{
	/* Reset sequence extracted from stock driver. */
	gpiod_set_value_cansleep(ts->gpiod_rst, 1);
	msleep(20);
	gpiod_set_value_cansleep(ts->gpiod_rst, 0);
	msleep(50);
}

static int himax_interface_on(struct himax_ts_data *ts)
{
	u32 dummy;
	u8 conti, incr4;
	int cnt = 0;
	int error;

	/* Dummy read to wake I2C before enabling continuous/incr4 mode. */
	error = himax_read_reg(ts, HIMAX_AHB_ADDR_RDATA_BYTE_0, &dummy,
			       sizeof(dummy));
	if (error)
		return error;

	do {
		error = himax_bus_enable_burst(ts, false);
		if (error)
			return error;

		error = himax_read_reg(ts, HIMAX_AHB_ADDR_CONTI, &conti,
				       sizeof(conti));
		if (error)
			return error;

		error = himax_read_reg(ts, HIMAX_AHB_ADDR_INCR4, &incr4,
				       sizeof(incr4));
		if (error)
			return error;

		if (conti == HIMAX_AHB_CMD_CONTI &&
		    incr4 == HIMAX_AHB_CMD_INCR4)
			return 0;

		usleep_range(1000, 1100);
	} while (++cnt < 10);

	return -ETIMEDOUT;
}

static int hx83102e_sense_off(struct himax_ts_data *ts, bool check_en)
{
	u32 ctrl_fw = 0;
	u32 state = 0;
	int cnt = 0;
	int error;

	do {
		u8 ctrl_lsb = ctrl_fw & 0xff;

		if (cnt == 0 ||
		    (ctrl_lsb != 0xa5 && ctrl_lsb != 0x00 && ctrl_lsb != 0x87)) {
			error = himax_ahb_write32(ts, HX83102E_REG_CTRL_FW_ISR,
						  HX83102E_CMD_FW_STOP);
			if (error)
				return error;
		}

		usleep_range(10000, 11000);

		error = himax_ahb_read32(ts, HX83102E_REG_CS_CENTRAL_STATE,
					 &state);
		if (error)
			return error;

		if ((state & 0xff) != HX83102E_STATE_ACTIVE)
			break;

		error = himax_ahb_read32(ts, HX83102E_REG_CTRL_FW_ISR,
					 &ctrl_fw);
		if (error)
			return error;
	} while ((ctrl_fw & 0xff) != 0x87 && ++cnt < 10 && check_en);

	for (cnt = 0; cnt < 5; cnt++) {
		error = himax_write_reg8(ts, HIMAX_AHB_ADDR_I2C_PSW_LB,
					 HIMAX_AHB_CMD_I2C_PSW_LB);
		if (error)
			return error;

		error = himax_write_reg8(ts, HIMAX_AHB_ADDR_I2C_PSW_UB,
					 HIMAX_AHB_CMD_I2C_PSW_UB);
		if (error)
			return error;

		error = himax_ahb_read32(ts, HX83102E_REG_CS_CENTRAL_STATE,
					 &state);
		if (error)
			return error;

		if ((state & 0xff) == HX83102E_STATE_SAFE_MODE) {
			error = himax_ahb_write32(ts, HX83102E_REG_TCON_RST, 0);
			if (error)
				return error;

			usleep_range(1000, 1100);
			return 0;
		}

		usleep_range(5000, 5500);
		himax_reset(ts);
	}

	dev_err(&ts->client->dev, "Failed to enter safe mode\n");
	return -ETIMEDOUT;
}

static int hx83102e_sense_on(struct himax_ts_data *ts)
{
	int error;

	error = himax_interface_on(ts);
	if (error)
		return error;

	error = himax_ahb_write32(ts, HX83102E_REG_CTRL_FW_ISR, 0);
	if (error)
		return error;

	usleep_range(10000, 11000);
	himax_reset(ts);

	return 0;
}

static int hx83102e_wait_fw_reload(struct himax_ts_data *ts)
{
	u32 reload1, reload2, state, fw_ver;
	int i;
	int error;

	for (i = 0; i < 200; i++) {
		error = himax_ahb_read32(ts, HX83102E_REG_FLASH_RELOAD_1,
					 &reload1);
		if (error)
			return error;

		error = himax_ahb_read32(ts, HX83102E_REG_FLASH_RELOAD_2,
					 &reload2);
		if (error)
			return error;

		if ((reload1 & 0xffff) == HX83102E_RELOAD_MARKER_1 ||
		    (reload2 & 0xffff) == HX83102E_RELOAD_MARKER_2)
			return 0;

		/*
		 * Some flash firmwares do not retain the reload handshake words
		 * once active; exit early once FW is running and reports a ver.
		 */
		if (i >= 5) {
			error = himax_ahb_read32(ts,
						 HX83102E_REG_CS_CENTRAL_STATE,
						 &state);
			if (error)
				return error;

			error = himax_ahb_read32(ts, HX83102E_REG_FW_VER,
						 &fw_ver);
			if (error)
				return error;

			if ((state & 0xff) == HX83102E_STATE_ACTIVE &&
			    fw_ver != 0 && fw_ver != U32_MAX)
				return 0;
		}

		usleep_range(10000, 11000);
	}

	dev_warn(&ts->client->dev, "Timed out waiting for flash FW reload\n");
	return 0;
}

static int himax_read_product_id(struct himax_ts_data *ts, u32 *product_id)
{
	int error;

	error = himax_ahb_read32(ts, HIMAX_REG_ADDR_ICID, product_id);
	if (error)
		return error;

	*product_id >>= 8;
	return 0;
}

static int himax_check_product_id(struct himax_ts_data *ts)
{
	int error;
	u32 product_id;
	u32 mask = ts->chip->id_mask ? ts->chip->id_mask : GENMASK(31, 0);

	error = himax_read_product_id(ts, &product_id);
	if (error)
		return error;

	dev_dbg(&ts->client->dev, "Product id: %x\n", product_id);

	if ((product_id & mask) == (ts->chip->id & mask))
		return 0;

	dev_err(&ts->client->dev, "Unknown product id: %x\n", product_id);
	return -EINVAL;
}

static int hx83102e_power_on_init(struct himax_ts_data *ts)
{
	u8 conti;
	int error;

	himax_reset(ts);

	error = himax_read_reg(ts, HIMAX_AHB_ADDR_CONTI, &conti, sizeof(conti));
	if (error)
		return error;

	error = hx83102e_sense_off(ts, false);
	if (error)
		return error;

	if (ts->chip->check_id) {
		error = ts->chip->check_id(ts);
		if (error)
			return error;
	}

	error = hx83102e_sense_on(ts);
	if (error)
		return error;

	error = hx83102e_wait_fw_reload(ts);
	if (error)
		return error;

	error = hx83102e_sense_off(ts, true);
	if (error)
		return error;

	error = himax_ahb_write32(ts, HX83102E_REG_RAW_OUT_SEL, 0);
	if (error)
		return error;

	error = himax_ahb_write32(ts, HX83102E_REG_SORTING_MODE_EN, 0);
	if (error)
		return error;

	return hx83102e_sense_on(ts);
}

static int himax_input_register(struct himax_ts_data *ts)
{
	int error;

	ts->input_dev = devm_input_allocate_device(&ts->client->dev);
	if (!ts->input_dev) {
		dev_err(&ts->client->dev, "Failed to allocate input device\n");
		return -ENOMEM;
	}

	ts->input_dev->name = "Himax Touchscreen";

	input_set_capability(ts->input_dev, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input_dev, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(ts->input_dev, ABS_MT_WIDTH_MAJOR, 0, 200, 0, 0);
	input_set_abs_params(ts->input_dev, ABS_MT_TOUCH_MAJOR, 0, 200, 0, 0);

	touchscreen_parse_properties(ts->input_dev, true, &ts->props);

	error = input_mt_init_slots(ts->input_dev, HIMAX_MAX_POINTS,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error) {
		dev_err(&ts->client->dev,
			"Failed to initialize MT slots: %d\n", error);
		return error;
	}

	error = input_register_device(ts->input_dev);
	if (error) {
		dev_err(&ts->client->dev,
			"Failed to register input device: %d\n", error);
		return error;
	}

	return 0;
}

static void himax_release_all_touches(struct himax_ts_data *ts)
{
	ts->touch_down = false;
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
}

static bool himax_process_event_point(struct himax_ts_data *ts,
				      const struct himax_event *event,
				      int point_index, u16 max_x, u16 max_y)
{
	const struct himax_event_point *point = &event->points[point_index];
	u16 x = be16_to_cpu(point->x);
	u16 y = be16_to_cpu(point->y);
	u8 w = event->majors[point_index] ? event->majors[point_index] : 1;

	if (x == HIMAX_INVALID_COORD || y == HIMAX_INVALID_COORD)
		return false;

	if ((max_x && x > max_x) || (max_y && y > max_y)) {
		dev_dbg_ratelimited(&ts->client->dev,
				    "Point %d out of bounds: (%u, %u)\n",
				    point_index, x, y);
		return false;
	}

	input_mt_slot(ts->input_dev, point_index);
	input_mt_report_slot_state(ts->input_dev, MT_TOOL_FINGER, true);
	touchscreen_report_pos(ts->input_dev, &ts->props, x, y, true);
	input_report_abs(ts->input_dev, ABS_MT_TOUCH_MAJOR, w);
	input_report_abs(ts->input_dev, ABS_MT_WIDTH_MAJOR, w);

	return true;
}

static void himax_process_event(struct himax_ts_data *ts,
				const struct himax_event *event)
{
	u16 max_x = input_abs_get_max(ts->input_dev, ABS_MT_POSITION_X);
	u16 max_y = input_abs_get_max(ts->input_dev, ABS_MT_POSITION_Y);
	u8 active;
	bool reported = false;
	int i;

	if (event->num_points == HIMAX_EVENT_NO_TOUCH ||
	    !(event->num_points & HIMAX_EVENT_POINTS_MASK)) {
		himax_release_all_touches(ts);
		return;
	}

	active = min_t(u8, event->num_points & HIMAX_EVENT_POINTS_MASK,
		       HIMAX_MAX_POINTS);

	for (i = 0; i < HIMAX_MAX_POINTS && active; i++) {
		if (himax_process_event_point(ts, event, i, max_x, max_y)) {
			reported = true;
			active--;
		}
	}

	ts->touch_down = reported;
	input_mt_sync_frame(ts->input_dev);
	input_sync(ts->input_dev);
}

static bool himax_verify_checksum(struct himax_ts_data *ts,
				  const struct himax_event *event)
{
	const u8 *data = (const u8 *)event;
	u16 checksum = 0;
	int i;

	if (!memchr_inv(data, 0x00, sizeof(*event))) {
		dev_dbg_ratelimited(&ts->client->dev, "All-zero event packet\n");
		return false;
	}

	if (!memchr_inv(data, 0xff, sizeof(*event))) {
		dev_dbg_ratelimited(&ts->client->dev, "All-0xff event packet\n");
		if (ts->touch_down)
			himax_release_all_touches(ts);
		/*
		 * INT stays low while the stack returns 0xff; pace level-IRQ
		 * re-entry so we do not flood the I2C bus during recovery.
		 */
		usleep_range(5000, 6000);
		return false;
	}

	for (i = 0; i < sizeof(*event); i++)
		checksum += data[i];

	if ((checksum & 0x00ff) != 0) {
		dev_dbg_ratelimited(&ts->client->dev,
				    "Wrong event checksum: %04x (num_points=%02x)\n",
				    checksum, event->num_points);
		return false;
	}

	return true;
}

static int hx83102e_read_events(struct himax_ts_data *ts, void *buf,
				size_t length)
{
	return himax_read_reg(ts, HIMAX_AHB_ADDR_EVENT_STACK, buf, length);
}

static int himax_handle_input(struct himax_ts_data *ts)
{
	struct himax_event event;
	u8 drain[HIMAX_EVENT_ALL_SIZE - sizeof(event)];
	int error;

	error = ts->chip->read_events(ts, &event, sizeof(event));
	if (error) {
		dev_err_ratelimited(&ts->client->dev,
				    "Failed to read input event: %d\n", error);
		return error;
	}

	/*
	 * Only process the current event when it has a valid checksum but
	 * don't consider it a fatal error when it doesn't.
	 */
	if (!himax_verify_checksum(ts, &event))
		return 0;

	if ((event.num_points >> HIMAX_EVENT_RAW_SEL_SHIFT) !=
	    HIMAX_EVENT_RAW_SEL_COORD_ONLY)
		return ts->chip->read_events(ts, drain, sizeof(drain));

	himax_process_event(ts, &event);
	return 0;
}

static irqreturn_t himax_irq_handler(int irq, void *dev_id)
{
	struct himax_ts_data *ts = dev_id;

	himax_handle_input(ts);
	return IRQ_HANDLED;
}

static void himax_update_irq_locked(struct himax_ts_data *ts)
{
	bool want = ts->prepared && !ts->suspended;

	if (want == ts->irq_enabled)
		return;

	if (want)
		enable_irq(ts->client->irq);
	else
		disable_irq(ts->client->irq);

	ts->irq_enabled = want;
}

static int himax_panel_prepared(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts =
		container_of(follower, struct himax_ts_data, panel_follower);
	int error = 0;

	mutex_lock(&ts->state_lock);
	if (ts->chip->power_on_init)
		error = ts->chip->power_on_init(ts);
	if (!error) {
		ts->prepared = true;
		himax_update_irq_locked(ts);
	}
	mutex_unlock(&ts->state_lock);

	return error;
}

static int himax_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct himax_ts_data *ts =
		container_of(follower, struct himax_ts_data, panel_follower);

	mutex_lock(&ts->state_lock);
	ts->prepared = false;
	himax_update_irq_locked(ts);
	himax_release_all_touches(ts);
	mutex_unlock(&ts->state_lock);

	return 0;
}

static const struct drm_panel_follower_funcs himax_panel_follower_funcs = {
	.panel_prepared = himax_panel_prepared,
	.panel_unpreparing = himax_panel_unpreparing,
};

static int himax_probe(struct i2c_client *client)
{
	int error;
	struct device *dev = &client->dev;
	struct himax_ts_data *ts;
	unsigned long irq_flags = IRQF_ONESHOT;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(dev, "I2C check functionality failed\n");
		return -ENXIO;
	}

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	i2c_set_clientdata(client, ts);
	ts->client = client;
	ts->chip = i2c_get_match_data(client);
	mutex_init(&ts->state_lock);

	ts->gpiod_rst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	error = PTR_ERR_OR_ZERO(ts->gpiod_rst);
	if (error) {
		dev_err(dev, "Failed to get reset GPIO: %d\n", error);
		return error;
	}

	ts->is_panel_follower = drm_is_panel_follower(dev);
	if (ts->is_panel_follower) {
		struct device_node *panel_node;
		struct drm_panel *panel;

		/*
		 * Defer before input/IRQ registration so input_register_device
		 * and devm_request_threaded_irq execute only once.
		 */
		panel_node = of_parse_phandle(dev->of_node, "panel", 0);
		if (panel_node) {
			panel = of_drm_find_panel(panel_node);
			of_node_put(panel_node);
			if (IS_ERR(panel))
				return dev_err_probe(dev, PTR_ERR(panel),
						     "Panel not ready\n");
		}
	} else if (ts->chip->power_on_init) {
		error = ts->chip->power_on_init(ts);
		if (error)
			return error;
	}

	error = himax_input_register(ts);
	if (error)
		return error;

	ts->prepared = !ts->is_panel_follower;
	ts->irq_enabled = !ts->is_panel_follower;
	if (ts->is_panel_follower)
		irq_flags |= IRQF_NO_AUTOEN;

	error = devm_request_threaded_irq(dev, client->irq, NULL,
					  himax_irq_handler, irq_flags,
					  client->name, ts);
	if (error)
		return error;

	if (ts->is_panel_follower) {
		ts->panel_follower.funcs = &himax_panel_follower_funcs;
		error = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (error)
			return dev_err_probe(dev, error,
					     "Failed to add panel follower\n");
	}

	return 0;
}

static int himax_suspend(struct device *dev)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);

	mutex_lock(&ts->state_lock);
	ts->suspended = true;
	himax_update_irq_locked(ts);
	mutex_unlock(&ts->state_lock);

	return 0;
}

static int himax_resume(struct device *dev)
{
	struct himax_ts_data *ts = dev_get_drvdata(dev);

	mutex_lock(&ts->state_lock);
	ts->suspended = false;
	himax_update_irq_locked(ts);
	mutex_unlock(&ts->state_lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(himax_pm_ops, himax_suspend, himax_resume);

static const struct himax_chip hx83102e_chip = {
	.id = 0x00102e,
	.id_mask = 0x00ffff,
	.check_id = himax_check_product_id,
	.power_on_init = hx83102e_power_on_init,
	.read_events = hx83102e_read_events,
};

static const struct i2c_device_id himax_ts_id[] = {
	{ "hx83102e", (kernel_ulong_t)&hx83102e_chip },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, himax_ts_id);

#ifdef CONFIG_OF
static const struct of_device_id himax_of_match[] = {
	{ .compatible = "himax,hx83102e", .data = &hx83102e_chip },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, himax_of_match);
#endif

static struct i2c_driver himax_ts_driver = {
	.probe = himax_probe,
	.id_table = himax_ts_id,
	.driver = {
		.name = "Himax-hx83102e-TS",
		.of_match_table = of_match_ptr(himax_of_match),
		.pm = pm_sleep_ptr(&himax_pm_ops),
	},
};
module_i2c_driver(himax_ts_driver);

MODULE_AUTHOR("Anaël Rosset <bakoubak85@gmail.com>");
MODULE_DESCRIPTION("Himax hx83102e touchscreen driver");
MODULE_LICENSE("GPL");
