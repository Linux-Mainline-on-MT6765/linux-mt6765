// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sensortek STK33562 ambient light and proximity sensor
 *
 * Copyright (c) 2026 legion1581 (RoboLegion)
 *
 * 7-bit I2C address 0x46, product ID 0x51. The sibling parts STK33502,
 * STK33512 and STK33519 (Sensortek's internal family name is "STK3A5x")
 * report the same product ID and share the register map.
 *
 * Datasheet: STK33562 Rev 1.1, Sensortek Technology Corp.
 *
 * The chip has three 16-bit channels: the photopic light channel (lux),
 * an unfiltered clear channel and proximity, measured with the built-in
 * 940 nm IR LED. Data is read on demand; proximity threshold events are
 * delivered through the interrupt pin.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <asm/byteorder.h>

#include <linux/iio/events.h>
#include <linux/iio/iio.h>

#define STK33562_REG_STATE		0x00
#define STK33562_REG_PSCTRL		0x01
#define STK33562_REG_ALSCTRL1		0x02
#define STK33562_REG_LEDCTRL		0x03
#define STK33562_REG_INTCTRL1		0x04
#define STK33562_REG_THDH_PS		0x06
#define STK33562_REG_THDL_PS		0x08
#define STK33562_REG_FLAG		0x10
#define STK33562_REG_DATA_PS		0x11
#define STK33562_REG_DATA_ALS		0x13
#define STK33562_REG_DATA_C		0x1b
#define STK33562_REG_PDT_ID		0x3e
#define STK33562_REG_INTELLI_WAIT_PS	0x4f
#define STK33562_REG_SOFT_RESET		0x80
#define STK33562_REG_SYSCTRL1		0xa0
#define STK33562_REG_PDCTRL		0xa1
#define STK33562_REG_THD_BGIR		0xaa
#define STK33562_REG_AGCTRL		0xdb
#define STK33562_REG_MID		0xe0
#define STK33562_REG_F6			0xf6
#define STK33562_REG_PRST_CNT_RST_SEL	0xfa

#define STK33562_STATE_EN_PS		BIT(0)
#define STK33562_STATE_EN_ALS		BIT(1)
#define STK33562_STATE_ON		(STK33562_STATE_EN_ALS | \
					 STK33562_STATE_EN_PS)

/* PSCTRL and ALSCTRL1 share the layout: persistence, gain, integration time */
#define STK33562_GAIN_MASK		GENMASK(5, 4)
#define STK33562_IT_MASK		GENMASK(3, 0)
#define STK33562_LED_IRDR_MASK		GENMASK(7, 4)
#define STK33562_INT_PS_MASK		GENMASK(2, 0)
/* EN_PS_INT=1, PS_NF_MODE=0 (NF in FLAG[0]), PS_INT_MODE=0 (NF change) */
#define STK33562_INT_PS_MODE1		0x01
#define STK33562_FLAG_PSINT		BIT(4)	/* write 0 to clear */
#define STK33562_FLAG_NF		BIT(0)	/* 0 = near, 1 = far */

#define STK33562_SYSCTRL1_EN_BGIR	BIT(4)

#define STK33562_PDT_ID_VAL		0x51

/*
 * Light gain of the analogue front end, AGCTRL[3:2] (clear: [5:4], PS:
 * [1:0]): 2'b00 = x2, 2'b01 = x1.  The power-on value 0x15 is x1 for all
 * three.  Keep the reset x1 on light/clear so the 50 ms default reaches
 * ~8.4 klux full scale instead of ~4.2 klux; PS stays at x1 either way.
 */
#define STK33562_AGCTRL_VAL		0x15
#define STK33562_AGCTRL_ALS_GAIN	1

/*
 * Defaults: ALS x1 / 50 ms (effective x1, ~0.1275 lux/count through a
 * 98 % window, 65535 counts = ~8.4 klux), PS x8 / 768 us
 */
#define STK33562_ALS_GAIN_DEF		0
#define STK33562_ALS_IT_DEF		1
#define STK33562_PS_GAIN_DEF		3
#define STK33562_PS_IT_DEF		3
#define STK33562_LED_UA_DEF		100000
#define STK33562_PS_THD_MAX		0xffff
/* Fallback thresholds when the DT sets no proximity-near-level */
#define STK33562_NEAR_LEVEL_DEF		7000
#define STK33562_PS_HYST_DEF		500

/*
 * Lux per count at ALS gain x1, 25 ms, AGCTRL x1 and a bare sensor, in
 * nano-lux. The datasheet gives 0.0625 lux/LSB at x1 / 100 ms.
 */
#define STK33562_ALS_NLUX_BASE		250000000ULL
#define STK33562_BP_FULL		10000	/* 100 % in basis points */

static const int stk33562_als_gain[] = { 1, 4, 16, 64 };

static const int stk33562_als_it[][2] = {
	{ 0, 25000 }, { 0, 50000 }, { 0, 100000 }, { 0, 200000 },
	{ 0, 400000 }, { 0, 800000 }, { 1, 600000 },
};

static const int stk33562_ps_gain[] = { 1, 2, 4, 8 };

static const int stk33562_ps_it[][2] = {
	{ 0, 96 }, { 0, 192 }, { 0, 384 }, { 0, 768 },
	{ 0, 1536 }, { 0, 3072 }, { 0, 6144 },
};

/* IR LED sink current, LEDCTRL[7:4] */
static const u32 stk33562_led_ua[] = {
	3125, 6250, 12500, 25000, 50000, 75000,
	100000, 125000, 150000, 175000, 200000,
};

struct stk33562_data {
	struct regmap *regmap;
	/* Serialises register updates and the cached settings below */
	struct mutex lock;
	unsigned int als_gain;		/* index into stk33562_als_gain */
	unsigned int als_it;		/* index into stk33562_als_it */
	unsigned int ps_gain;
	unsigned int ps_it;
	unsigned int led;		/* index into stk33562_led_ua */
	u32 transmittance_bp;		/* cover window, 1..10000 */
	u32 near_level;
	u16 ps_thdh;
	u16 ps_thdl;
	bool ps_int_enabled;
	int irq;
	int als_scale_avail[ARRAY_SIZE(stk33562_als_gain)][2];
};

static u64 stk33562_als_scale_nano(struct stk33562_data *data,
				   unsigned int gain, unsigned int it)
{
	u64 nlux = STK33562_ALS_NLUX_BASE * STK33562_BP_FULL;

	nlux = div_u64(nlux, data->transmittance_bp);
	return div_u64(nlux, stk33562_als_gain[gain] * (1U << it) *
			     STK33562_AGCTRL_ALS_GAIN);
}

static ssize_t stk33562_read_near_level(struct iio_dev *indio_dev,
					uintptr_t priv,
					const struct iio_chan_spec *chan,
					char *buf)
{
	struct stk33562_data *data = iio_priv(indio_dev);

	return sprintf(buf, "%u\n", data->near_level);
}

static const struct iio_chan_spec_ext_info stk33562_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = stk33562_read_near_level,
	},
	{ }
};

static const struct iio_event_spec stk33562_events[] = {
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_RISING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE) |
				 BIT(IIO_EV_INFO_ENABLE),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE) |
				 BIT(IIO_EV_INFO_ENABLE),
	},
};

static const struct iio_chan_spec stk33562_channels[] = {
	{
		.type = IIO_LIGHT,
		.address = STK33562_REG_DATA_ALS,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_INT_TIME),
		.info_mask_separate_available = BIT(IIO_CHAN_INFO_SCALE) |
						BIT(IIO_CHAN_INFO_INT_TIME),
	},
	{
		.type = IIO_INTENSITY,
		.modified = 1,
		.channel2 = IIO_MOD_LIGHT_CLEAR,
		.address = STK33562_REG_DATA_C,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
	{
		.type = IIO_PROXIMITY,
		.address = STK33562_REG_DATA_PS,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
				      BIT(IIO_CHAN_INFO_INT_TIME),
		.info_mask_separate_available = BIT(IIO_CHAN_INFO_HARDWAREGAIN) |
						BIT(IIO_CHAN_INFO_INT_TIME),
		.ext_info = stk33562_ext_info,
		.event_spec = stk33562_events,
		.num_event_specs = ARRAY_SIZE(stk33562_events),
	},
};

static int stk33562_read_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int *val, int *val2, long mask)
{
	struct stk33562_data *data = iio_priv(indio_dev);
	__be16 buf;
	u64 nlux;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = regmap_bulk_read(data->regmap, chan->address,
				       &buf, sizeof(buf));
		if (ret)
			return ret;
		*val = be16_to_cpu(buf);
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		mutex_lock(&data->lock);
		nlux = stk33562_als_scale_nano(data, data->als_gain,
					       data->als_it);
		mutex_unlock(&data->lock);
		*val = div_u64_rem(nlux, NSEC_PER_SEC, val2);
		return IIO_VAL_INT_PLUS_NANO;

	case IIO_CHAN_INFO_INT_TIME:
		mutex_lock(&data->lock);
		if (chan->type == IIO_PROXIMITY) {
			*val = stk33562_ps_it[data->ps_it][0];
			*val2 = stk33562_ps_it[data->ps_it][1];
		} else {
			*val = stk33562_als_it[data->als_it][0];
			*val2 = stk33562_als_it[data->als_it][1];
		}
		mutex_unlock(&data->lock);
		return IIO_VAL_INT_PLUS_MICRO;

	case IIO_CHAN_INFO_HARDWAREGAIN:
		*val = stk33562_ps_gain[data->ps_gain];
		return IIO_VAL_INT;
	}

	return -EINVAL;
}

static int stk33562_read_avail(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       const int **vals, int *type, int *length,
			       long mask)
{
	struct stk33562_data *data = iio_priv(indio_dev);
	unsigned int i;
	u64 nlux;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		/* The scale depends on the integration time in use */
		mutex_lock(&data->lock);
		for (i = 0; i < ARRAY_SIZE(stk33562_als_gain); i++) {
			nlux = stk33562_als_scale_nano(data, i, data->als_it);
			data->als_scale_avail[i][0] =
				div_u64_rem(nlux, NSEC_PER_SEC,
					    &data->als_scale_avail[i][1]);
		}
		mutex_unlock(&data->lock);
		*vals = (const int *)data->als_scale_avail;
		*length = 2 * ARRAY_SIZE(stk33562_als_gain);
		*type = IIO_VAL_INT_PLUS_NANO;
		return IIO_AVAIL_LIST;

	case IIO_CHAN_INFO_INT_TIME:
		if (chan->type == IIO_PROXIMITY) {
			*vals = (const int *)stk33562_ps_it;
			*length = 2 * ARRAY_SIZE(stk33562_ps_it);
		} else {
			*vals = (const int *)stk33562_als_it;
			*length = 2 * ARRAY_SIZE(stk33562_als_it);
		}
		*type = IIO_VAL_INT_PLUS_MICRO;
		return IIO_AVAIL_LIST;

	case IIO_CHAN_INFO_HARDWAREGAIN:
		*vals = stk33562_ps_gain;
		*length = ARRAY_SIZE(stk33562_ps_gain);
		*type = IIO_VAL_INT;
		return IIO_AVAIL_LIST;
	}

	return -EINVAL;
}

static int stk33562_find_pair(const int (*tbl)[2], unsigned int len,
			      int val, int val2)
{
	unsigned int i;

	for (i = 0; i < len; i++)
		if (tbl[i][0] == val && tbl[i][1] == val2)
			return i;

	return -EINVAL;
}

static int stk33562_update(struct stk33562_data *data, unsigned int reg,
			   unsigned int mask, unsigned int index,
			   unsigned int *cache)
{
	int ret;

	ret = regmap_update_bits(data->regmap, reg, mask,
				 index << __ffs(mask));
	if (!ret)
		*cache = index;

	return ret;
}

static int stk33562_write_raw(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan,
			      int val, int val2, long mask)
{
	struct stk33562_data *data = iio_priv(indio_dev);
	s64 want, best_diff = S64_MAX, diff;
	int i, index = -EINVAL, ret;

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		if (chan->type != IIO_LIGHT)
			return -EINVAL;
		/* Pick the gain whose scale is within 1 % of the request */
		want = (s64)val * NSEC_PER_SEC + val2;
		mutex_lock(&data->lock);
		for (i = 0; i < ARRAY_SIZE(stk33562_als_gain); i++) {
			diff = abs((s64)stk33562_als_scale_nano(data, i,
								data->als_it)
				   - want);
			if (diff < best_diff) {
				best_diff = diff;
				index = i;
			}
		}
		if (index < 0 || best_diff * 100 > want)
			ret = -EINVAL;
		else
			ret = stk33562_update(data, STK33562_REG_ALSCTRL1,
					      STK33562_GAIN_MASK, index,
					      &data->als_gain);
		mutex_unlock(&data->lock);
		return ret;

	case IIO_CHAN_INFO_INT_TIME:
		mutex_lock(&data->lock);
		if (chan->type == IIO_PROXIMITY) {
			index = stk33562_find_pair(stk33562_ps_it,
						   ARRAY_SIZE(stk33562_ps_it),
						   val, val2);
			ret = index < 0 ? index :
			      stk33562_update(data, STK33562_REG_PSCTRL,
					      STK33562_IT_MASK, index,
					      &data->ps_it);
		} else {
			index = stk33562_find_pair(stk33562_als_it,
						   ARRAY_SIZE(stk33562_als_it),
						   val, val2);
			ret = index < 0 ? index :
			      stk33562_update(data, STK33562_REG_ALSCTRL1,
					      STK33562_IT_MASK, index,
					      &data->als_it);
		}
		mutex_unlock(&data->lock);
		return ret;

	case IIO_CHAN_INFO_HARDWAREGAIN:
		for (i = 0; i < ARRAY_SIZE(stk33562_ps_gain); i++)
			if (stk33562_ps_gain[i] == val && !val2)
				index = i;
		if (index < 0)
			return -EINVAL;
		mutex_lock(&data->lock);
		ret = stk33562_update(data, STK33562_REG_PSCTRL,
				      STK33562_GAIN_MASK, index, &data->ps_gain);
		mutex_unlock(&data->lock);
		return ret;
	}

	return -EINVAL;
}

static int stk33562_write_raw_get_fmt(struct iio_dev *indio_dev,
				      struct iio_chan_spec const *chan,
				      long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_HARDWAREGAIN:
		return IIO_VAL_INT;
	default:
		return IIO_VAL_INT_PLUS_MICRO;
	}
}

static int stk33562_write_ps_thd(struct stk33562_data *data, unsigned int reg,
				 u16 thd)
{
	__be16 buf = cpu_to_be16(thd);

	return regmap_bulk_write(data->regmap, reg, &buf, sizeof(buf));
}

static int stk33562_read_event(struct iio_dev *indio_dev,
			       const struct iio_chan_spec *chan,
			       enum iio_event_type type,
			       enum iio_event_direction dir,
			       enum iio_event_info info,
			       int *val, int *val2)
{
	struct stk33562_data *data = iio_priv(indio_dev);
	unsigned int reg;
	__be16 buf;
	int ret;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH ||
	    info != IIO_EV_INFO_VALUE)
		return -EINVAL;

	if (dir == IIO_EV_DIR_RISING)
		reg = STK33562_REG_THDH_PS;
	else if (dir == IIO_EV_DIR_FALLING)
		reg = STK33562_REG_THDL_PS;
	else
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = regmap_bulk_read(data->regmap, reg, &buf, sizeof(buf));
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	*val = be16_to_cpu(buf);
	return IIO_VAL_INT;
}

static int stk33562_write_event(struct iio_dev *indio_dev,
				const struct iio_chan_spec *chan,
				enum iio_event_type type,
				enum iio_event_direction dir,
				enum iio_event_info info,
				int val, int val2)
{
	struct stk33562_data *data = iio_priv(indio_dev);
	unsigned int reg;
	int ret;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH ||
	    info != IIO_EV_INFO_VALUE || val2 || val < 0 ||
	    val > STK33562_PS_THD_MAX)
		return -EINVAL;

	if (dir == IIO_EV_DIR_RISING)
		reg = STK33562_REG_THDH_PS;
	else if (dir == IIO_EV_DIR_FALLING)
		reg = STK33562_REG_THDL_PS;
	else
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = stk33562_write_ps_thd(data, reg, val);
	if (!ret) {
		if (dir == IIO_EV_DIR_RISING)
			data->ps_thdh = val;
		else
			data->ps_thdl = val;
	}
	mutex_unlock(&data->lock);

	return ret;
}

static int stk33562_read_event_config(struct iio_dev *indio_dev,
				      const struct iio_chan_spec *chan,
				      enum iio_event_type type,
				      enum iio_event_direction dir)
{
	struct stk33562_data *data = iio_priv(indio_dev);
	unsigned int val;
	int ret;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	mutex_lock(&data->lock);
	ret = regmap_read(data->regmap, STK33562_REG_INTCTRL1, &val);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return !!(val & STK33562_INT_PS_MASK);
}

static int stk33562_write_event_config(struct iio_dev *indio_dev,
				       const struct iio_chan_spec *chan,
				       enum iio_event_type type,
				       enum iio_event_direction dir,
				       bool state)
{
	struct stk33562_data *data = iio_priv(indio_dev);
	int ret;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	mutex_lock(&data->lock);
	if (state) {
		ret = stk33562_write_ps_thd(data, STK33562_REG_THDH_PS,
					    data->ps_thdh);
		if (!ret)
			ret = stk33562_write_ps_thd(data, STK33562_REG_THDL_PS,
						    data->ps_thdl);
		if (!ret)
			ret = regmap_update_bits(data->regmap,
						 STK33562_REG_FLAG,
						 STK33562_FLAG_PSINT, 0);
		if (!ret)
			ret = regmap_update_bits(data->regmap,
						 STK33562_REG_INTCTRL1,
						 STK33562_INT_PS_MASK,
						 STK33562_INT_PS_MODE1);
	} else {
		ret = regmap_update_bits(data->regmap, STK33562_REG_INTCTRL1,
					 STK33562_INT_PS_MASK, 0);
	}
	if (!ret)
		data->ps_int_enabled = state;
	mutex_unlock(&data->lock);

	return ret;
}

static irqreturn_t stk33562_irq_thread(int irq, void *arg)
{
	struct iio_dev *indio_dev = arg;
	struct stk33562_data *data = iio_priv(indio_dev);
	unsigned int flag = 0;
	unsigned int dir;
	u64 event;
	int ret;

	mutex_lock(&data->lock);
	ret = regmap_read(data->regmap, STK33562_REG_FLAG, &flag);
	if (!ret && (flag & STK33562_FLAG_PSINT))
		ret = regmap_update_bits(data->regmap, STK33562_REG_FLAG,
					 STK33562_FLAG_PSINT, 0);
	mutex_unlock(&data->lock);

	if (ret || !(flag & STK33562_FLAG_PSINT))
		return IRQ_HANDLED;

	dir = (flag & STK33562_FLAG_NF) ? IIO_EV_DIR_FALLING :
					  IIO_EV_DIR_RISING;
	event = IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0, IIO_EV_TYPE_THRESH, dir);
	iio_push_event(indio_dev, event, iio_get_time_ns(indio_dev));

	return IRQ_HANDLED;
}

static const struct iio_info stk33562_info = {
	.read_raw = stk33562_read_raw,
	.read_avail = stk33562_read_avail,
	.write_raw = stk33562_write_raw,
	.write_raw_get_fmt = stk33562_write_raw_get_fmt,
	.read_event_value = stk33562_read_event,
	.write_event_value = stk33562_write_event,
	.read_event_config = stk33562_read_event_config,
	.write_event_config = stk33562_write_event_config,
};

static int stk33562_chip_init(struct stk33562_data *data)
{
	struct regmap *map = data->regmap;
	unsigned int mid;
	int ret;

	ret = regmap_write(map, STK33562_REG_SOFT_RESET, 0);
	if (ret)
		return ret;
	usleep_range(10000, 15000);

	/*
	 * Trim values used by Sensortek's reference driver and the vendor
	 * firmware of the Sonoff NSPanel Pro. 0xA0 bit 4 enables the
	 * background IR rejection, 0xAA is its threshold, 0x4F = 0x3F gives
	 * a 25 ms intelligent PS wait, 0xA1 is the power-on PDCTRL value.
	 * 0xF6 is not documented; every known driver writes 0x82.
	 */
	ret = regmap_write(map, STK33562_REG_INTELLI_WAIT_PS, 0x3f);
	if (!ret)
		ret = regmap_write(map, STK33562_REG_SYSCTRL1,
				   STK33562_SYSCTRL1_EN_BGIR);
	if (!ret)
		ret = regmap_write(map, STK33562_REG_THD_BGIR, 0x64);
	if (!ret)
		ret = regmap_write(map, STK33562_REG_PDCTRL, 0x7f);
	if (!ret)
		ret = regmap_write(map, STK33562_REG_AGCTRL,
				   STK33562_AGCTRL_VAL);
	if (!ret)
		ret = regmap_write(map, STK33562_REG_F6, 0x82);
	if (ret)
		return ret;

	/* Persistence-counter reset select, needed on revisions with MID[0] = 0 */
	ret = regmap_read(map, STK33562_REG_MID, &mid);
	if (ret)
		return ret;
	ret = regmap_write(map, STK33562_REG_PRST_CNT_RST_SEL,
			   (mid & BIT(0)) ? 0x00 : 0x01);
	if (ret)
		return ret;

	ret = regmap_write(map, STK33562_REG_PSCTRL,
			   FIELD_PREP(STK33562_GAIN_MASK, data->ps_gain) |
			   FIELD_PREP(STK33562_IT_MASK, data->ps_it));
	if (!ret)
		ret = regmap_write(map, STK33562_REG_ALSCTRL1,
				   FIELD_PREP(STK33562_GAIN_MASK, data->als_gain) |
				   FIELD_PREP(STK33562_IT_MASK, data->als_it));
	if (!ret)
		ret = regmap_write(map, STK33562_REG_LEDCTRL,
				   FIELD_PREP(STK33562_LED_IRDR_MASK, data->led));
	if (!ret)
		ret = stk33562_write_ps_thd(data, STK33562_REG_THDH_PS,
					    data->ps_thdh);
	if (!ret)
		ret = stk33562_write_ps_thd(data, STK33562_REG_THDL_PS,
					    data->ps_thdl);
	if (!ret)
		ret = regmap_write(map, STK33562_REG_INTCTRL1, 0);
	if (ret)
		return ret;

	return regmap_write(map, STK33562_REG_STATE, STK33562_STATE_ON);
}

static void stk33562_standby(void *arg)
{
	struct stk33562_data *data = arg;

	regmap_write(data->regmap, STK33562_REG_STATE, 0);
}

static int stk33562_parse_properties(struct device *dev,
				     struct stk33562_data *data)
{
	u32 ua = STK33562_LED_UA_DEF;
	u32 near;
	unsigned int i;

	device_property_read_u32(dev, "proximity-near-level",
				 &data->near_level);
	near = data->near_level ?: STK33562_NEAR_LEVEL_DEF;
	data->ps_thdh = near;
	data->ps_thdl = near > STK33562_PS_HYST_DEF ?
			near - STK33562_PS_HYST_DEF : 0;

	data->transmittance_bp = STK33562_BP_FULL;
	device_property_read_u32(dev, "sensortek,cover-transmittance-bp",
				 &data->transmittance_bp);
	if (!data->transmittance_bp ||
	    data->transmittance_bp > STK33562_BP_FULL)
		return dev_err_probe(dev, -EINVAL,
				     "invalid cover transmittance %u bp\n",
				     data->transmittance_bp);

	device_property_read_u32(dev, "sensortek,led-current-microamp", &ua);
	for (i = 0; i < ARRAY_SIZE(stk33562_led_ua); i++)
		if (stk33562_led_ua[i] == ua)
			break;
	if (i == ARRAY_SIZE(stk33562_led_ua))
		return dev_err_probe(dev, -EINVAL,
				     "unsupported LED current %u uA\n", ua);
	data->led = i;

	return 0;
}

static void stk33562_disable_regulators(void *arg)
{
	struct regulator_bulk_data *supplies = arg;

	regulator_bulk_disable(2, supplies);
}

static const struct regmap_config stk33562_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int stk33562_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_bulk_data *supplies;
	struct stk33562_data *data;
	struct iio_dev *indio_dev;
	unsigned int id;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	i2c_set_clientdata(client, indio_dev);
	mutex_init(&data->lock);

	data->regmap = devm_regmap_init_i2c(client, &stk33562_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "regmap init failed\n");

	supplies = devm_kcalloc(dev, 2, sizeof(*supplies), GFP_KERNEL);
	if (!supplies)
		return -ENOMEM;
	supplies[0].supply = "vdd";
	supplies[1].supply = "leda";
	ret = devm_regulator_bulk_get(dev, 2, supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");
	ret = regulator_bulk_enable(2, supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable regulators\n");
	ret = devm_add_action_or_reset(dev, stk33562_disable_regulators,
				       supplies);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = stk33562_parse_properties(dev, data);
	if (ret)
		return ret;

	ret = regmap_read(data->regmap, STK33562_REG_PDT_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read product ID\n");
	if (id != STK33562_PDT_ID_VAL)
		dev_info(dev, "unknown product ID 0x%02x\n", id);

	data->als_gain = STK33562_ALS_GAIN_DEF;
	data->als_it = STK33562_ALS_IT_DEF;
	data->ps_gain = STK33562_PS_GAIN_DEF;
	data->ps_it = STK33562_PS_IT_DEF;

	ret = stk33562_chip_init(data);
	if (ret)
		return dev_err_probe(dev, ret, "chip init failed\n");

	ret = devm_add_action_or_reset(dev, stk33562_standby, data);
	if (ret)
		return ret;

	indio_dev->name = "stk33562";
	indio_dev->info = &stk33562_info;
	indio_dev->channels = stk33562_channels;
	indio_dev->num_channels = ARRAY_SIZE(stk33562_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	if (client->irq > 0) {
		data->irq = client->irq;
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						stk33562_irq_thread,
						IRQF_ONESHOT |
						IRQF_TRIGGER_LOW,
						"stk33562", indio_dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request IRQ\n");
	}

	return devm_iio_device_register(dev, indio_dev);
}

static int stk33562_suspend(struct device *dev)
{
	struct stk33562_data *data = iio_priv(dev_get_drvdata(dev));
	int ret;

	if (data->irq > 0)
		disable_irq(data->irq);

	mutex_lock(&data->lock);
	ret = regmap_write(data->regmap, STK33562_REG_STATE, 0);
	mutex_unlock(&data->lock);

	return ret;
}

static int stk33562_resume(struct device *dev)
{
	struct stk33562_data *data = iio_priv(dev_get_drvdata(dev));
	int ret;

	mutex_lock(&data->lock);
	ret = regmap_write(data->regmap, STK33562_REG_STATE,
			   STK33562_STATE_ON);
	if (!ret)
		ret = regmap_update_bits(data->regmap, STK33562_REG_FLAG,
					 STK33562_FLAG_PSINT, 0);
	mutex_unlock(&data->lock);

	if (data->irq > 0)
		enable_irq(data->irq);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(stk33562_pm_ops, stk33562_suspend,
				stk33562_resume);

static const struct i2c_device_id stk33562_i2c_id[] = {
	{ "stk33562" },
	{ "stk33502" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, stk33562_i2c_id);

static const struct of_device_id stk33562_of_match[] = {
	{ .compatible = "sensortek,stk33562" },
	{ .compatible = "sensortek,stk33502" },
	{ }
};
MODULE_DEVICE_TABLE(of, stk33562_of_match);

static struct i2c_driver stk33562_driver = {
	.driver = {
		.name = "stk33562",
		.of_match_table = stk33562_of_match,
		.pm = pm_sleep_ptr(&stk33562_pm_ops),
	},
	.probe = stk33562_probe,
	.id_table = stk33562_i2c_id,
};
module_i2c_driver(stk33562_driver);

MODULE_AUTHOR("legion1581");
MODULE_DESCRIPTION("Sensortek STK33562 ambient light and proximity sensor");
MODULE_LICENSE("GPL");
