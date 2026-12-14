// SPDX-License-Identifier: GPL-2.0-only
/*
 * IIO driver for Lite-On LTR-578 ambient light and proximity sensor
 * Based on downstream 4.19 kernel (Lenovo TB-X306X)
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include <linux/iio/events.h>
#include <linux/iio/iio.h>

#define LTR578_MAIN_CTRL		0x00
#define LTR578_PS_LED			0x01
#define LTR578_PS_PULSES		0x02
#define LTR578_PS_MEAS_RATE		0x03
#define LTR578_ALS_MEAS_RATE		0x04
#define LTR578_ALS_GAIN			0x05
#define LTR578_PART_ID			0x06
#define LTR578_MAIN_STATUS		0x07
#define LTR578_PS_DATA_0		0x08
#define LTR578_PS_DATA_1		0x09
#define LTR578_ALS_CLEAR_DATA_0		0x0a
#define LTR578_ALS_CLEAR_DATA_1		0x0b
#define LTR578_ALS_CLEAR_DATA_2		0x0c
#define LTR578_ALS_DATA_0		0x0d
#define LTR578_ALS_DATA_1		0x0e
#define LTR578_ALS_DATA_2		0x0f
#define LTR578_INT_CFG			0x19
#define LTR578_INT_PST			0x1a
#define LTR578_PS_THRES_UP_0		0x1b
#define LTR578_PS_THRES_UP_1		0x1c
#define LTR578_PS_THRES_LOW_0		0x1d
#define LTR578_PS_THRES_LOW_1		0x1e

#define LTR578_MAIN_CTRL_PS_EN		BIT(0)
#define LTR578_MAIN_CTRL_ALS_EN		BIT(1)
#define LTR578_MAIN_CTRL_SW_RESET	BIT(4)

#define LTR578_PART_ID_MASK		GENMASK(7, 4)
#define LTR578_PART_ID_LTR578		0xb

#define LTR578_MAIN_STATUS_PS_LOGIC	BIT(2)
#define LTR578_MAIN_STATUS_PS_INT	BIT(5)

#define LTR578_INT_CFG_PS_EN		BIT(0)
#define LTR578_INT_CFG_PS_MODE		BIT(4)

#define LTR578_PS_DATA_MASK		GENMASK(10, 0)

#define LTR578_PS_LED_DEFAULT		0x37 /* 60 kHz pulse, 100 mA */
#define LTR578_PS_PULSES_DEFAULT	0x40 /* 64 pulses */
#define LTR578_PS_MEAS_RATE_DEFAULT	0x5a /* 11-bit, 50 ms */
#define LTR578_ALS_GAIN_18X		0x04
#define LTR578_INT_PST_DEFAULT		0x03

#define LTR578_PS_THRES_UP_DEFAULT	320
#define LTR578_PS_THRES_LOW_DEFAULT	300

static const int ltr578_int_time_available[][2] = {
	{ 0, 400000 },
	{ 0, 200000 },
	{ 0, 100000 },
	{ 0,  50000 },
	{ 0,  25000 },
};

static const struct {
	u16 time_ms;
	u8 reg_val;
} ltr578_int_time_map[] = {
	{ 400, 0x03 },
	{ 200, 0x13 },
	{ 100, 0x22 },
	{  50, 0x31 },
	{  25, 0x40 },
};

struct ltr578_data {
	struct regmap *regmap;
	struct i2c_client *client;
	/* Protects device register sequences and sensor configuration */
	struct mutex lock;
	u32 near_level;
	u16 int_time_ms;
	u16 ps_thresh_high;
	u16 ps_thresh_low;
	u8 int_time_reg;
	bool ps_irq_enabled;
};

static bool ltr578_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case LTR578_MAIN_STATUS:
	case LTR578_PS_DATA_0:
	case LTR578_PS_DATA_1:
	case LTR578_ALS_CLEAR_DATA_0:
	case LTR578_ALS_CLEAR_DATA_1:
	case LTR578_ALS_CLEAR_DATA_2:
	case LTR578_ALS_DATA_0:
	case LTR578_ALS_DATA_1:
	case LTR578_ALS_DATA_2:
		return true;
	default:
		return false;
	}
}

static bool ltr578_precious_reg(struct device *dev, unsigned int reg)
{
	return reg == LTR578_MAIN_STATUS;
}

static const struct regmap_config ltr578_regmap_config = {
	.name = "ltr578",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = LTR578_PS_THRES_LOW_1,
	.volatile_reg = ltr578_volatile_reg,
	.precious_reg = ltr578_precious_reg,
};

static ssize_t ltr578_read_near_level(struct iio_dev *indio_dev,
				      uintptr_t priv,
				      const struct iio_chan_spec *chan,
				      char *buf)
{
	struct ltr578_data *data = iio_priv(indio_dev);

	return sysfs_emit(buf, "%u\n", data->near_level);
}

static const struct iio_chan_spec_ext_info ltr578_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = ltr578_read_near_level,
	},
	{ }
};

static const struct iio_event_spec ltr578_ps_event_spec[] = {
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_RISING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_EITHER,
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
};

static const struct iio_chan_spec ltr578_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_PROCESSED) |
				      BIT(IIO_CHAN_INFO_INT_TIME),
		.info_mask_separate_available = BIT(IIO_CHAN_INFO_INT_TIME),
	},
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.event_spec = ltr578_ps_event_spec,
		.num_event_specs = ARRAY_SIZE(ltr578_ps_event_spec),
		.ext_info = ltr578_ext_info,
	},
};

static int ltr578_write_ps_thresh(struct ltr578_data *data, u8 reg, u16 val)
{
	u8 buf[2];

	put_unaligned_le16(val & LTR578_PS_DATA_MASK, buf);
	return regmap_bulk_write(data->regmap, reg, buf, sizeof(buf));
}

static int ltr578_read_ps_thresh(struct ltr578_data *data, u8 reg, int *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(data->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_le16(buf) & LTR578_PS_DATA_MASK;
	return IIO_VAL_INT;
}

static int ltr578_init_device(struct ltr578_data *data)
{
	u8 int_cfg = LTR578_INT_CFG_PS_MODE;
	int ret;

	if (data->ps_irq_enabled)
		int_cfg |= LTR578_INT_CFG_PS_EN;

	ret = regmap_write(data->regmap, LTR578_PS_LED, LTR578_PS_LED_DEFAULT);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, LTR578_PS_PULSES,
			   LTR578_PS_PULSES_DEFAULT);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, LTR578_PS_MEAS_RATE,
			   LTR578_PS_MEAS_RATE_DEFAULT);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, LTR578_INT_CFG, int_cfg);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, LTR578_INT_PST, LTR578_INT_PST_DEFAULT);
	if (ret)
		return ret;

	ret = ltr578_write_ps_thresh(data, LTR578_PS_THRES_UP_0,
				     data->ps_thresh_high);
	if (ret)
		return ret;

	ret = ltr578_write_ps_thresh(data, LTR578_PS_THRES_LOW_0,
				     data->ps_thresh_low);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, LTR578_ALS_GAIN, LTR578_ALS_GAIN_18X);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, LTR578_ALS_MEAS_RATE,
			   data->int_time_reg);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, LTR578_MAIN_CTRL,
			   LTR578_MAIN_CTRL_ALS_EN | LTR578_MAIN_CTRL_PS_EN);
	if (ret)
		return ret;

	/* Allow initial ALS and PS conversions to settle */
	msleep(50);

	return 0;
}

static int ltr578_read_als_lux(struct ltr578_data *data, int *lux)
{
	u32 als_val, ir_val, ratio, coeff;
	u8 buf[3];
	int ret;

	ret = regmap_bulk_read(data->regmap, LTR578_ALS_DATA_0,
			       buf, sizeof(buf));
	if (ret)
		return ret;
	als_val = get_unaligned_le24(buf);

	ret = regmap_bulk_read(data->regmap, LTR578_ALS_CLEAR_DATA_0,
			       buf, sizeof(buf));
	if (ret)
		return ret;
	ir_val = get_unaligned_le24(buf);

	if (als_val == 0) {
		*lux = 0;
		return 0;
	}

	ratio = div_u64((u64)ir_val * 10, als_val);
	if (ratio <= 13)
		coeff = 165;
	else if (ratio <= 34)
		coeff = 223;
	else if (ratio <= 184)
		coeff = 133;
	else
		coeff = 139;

	*lux = div_u64((u64)als_val * coeff * 25, 100 * data->int_time_ms);
	return 0;
}

static int ltr578_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct ltr578_data *data = iio_priv(indio_dev);
	u8 buf[3];
	int ret;

	guard(mutex)(&data->lock);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		switch (chan->type) {
		case IIO_LIGHT:
			ret = regmap_bulk_read(data->regmap, LTR578_ALS_DATA_0,
					       buf, sizeof(buf));
			if (ret)
				return ret;
			*val = get_unaligned_le24(buf);
			return IIO_VAL_INT;
		case IIO_PROXIMITY:
			ret = regmap_bulk_read(data->regmap, LTR578_PS_DATA_0,
					       buf, 2);
			if (ret)
				return ret;
			*val = get_unaligned_le16(buf) & LTR578_PS_DATA_MASK;
			return IIO_VAL_INT;
		default:
			return -EINVAL;
		}
	case IIO_CHAN_INFO_PROCESSED:
		if (chan->type != IIO_LIGHT)
			return -EINVAL;
		ret = ltr578_read_als_lux(data, val);
		if (ret)
			return ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_INT_TIME:
		if (chan->type != IIO_LIGHT)
			return -EINVAL;
		*val = 0;
		*val2 = data->int_time_ms * 1000;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static int ltr578_write_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int val, int val2, long mask)
{
	struct ltr578_data *data = iio_priv(indio_dev);
	unsigned int i;
	int ret;

	if (chan->type != IIO_LIGHT || mask != IIO_CHAN_INFO_INT_TIME || val != 0)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(ltr578_int_time_map); i++) {
		if (ltr578_int_time_map[i].time_ms * 1000 == val2)
			break;
	}
	if (i == ARRAY_SIZE(ltr578_int_time_map))
		return -EINVAL;

	guard(mutex)(&data->lock);
	ret = regmap_write(data->regmap, LTR578_ALS_MEAS_RATE,
			   ltr578_int_time_map[i].reg_val);
	if (ret)
		return ret;

	data->int_time_ms = ltr578_int_time_map[i].time_ms;
	data->int_time_reg = ltr578_int_time_map[i].reg_val;
	return 0;
}

static int ltr578_read_avail(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     const int **vals, int *type, int *length,
			     long mask)
{
	if (chan->type != IIO_LIGHT || mask != IIO_CHAN_INFO_INT_TIME)
		return -EINVAL;

	*vals = (const int *)ltr578_int_time_available;
	*type = IIO_VAL_INT_PLUS_MICRO;
	*length = ARRAY_SIZE(ltr578_int_time_available) * 2;
	return IIO_AVAIL_LIST;
}

static int ltr578_read_event_value(struct iio_dev *indio_dev,
				   const struct iio_chan_spec *chan,
				   enum iio_event_type type,
				   enum iio_event_direction dir,
				   enum iio_event_info info,
				   int *val, int *val2)
{
	struct ltr578_data *data = iio_priv(indio_dev);

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH ||
	    info != IIO_EV_INFO_VALUE)
		return -EINVAL;

	guard(mutex)(&data->lock);

	switch (dir) {
	case IIO_EV_DIR_RISING:
		return ltr578_read_ps_thresh(data, LTR578_PS_THRES_UP_0, val);
	case IIO_EV_DIR_FALLING:
		return ltr578_read_ps_thresh(data, LTR578_PS_THRES_LOW_0, val);
	default:
		return -EINVAL;
	}
}

static int ltr578_write_event_value(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir,
				    enum iio_event_info info,
				    int val, int val2)
{
	struct ltr578_data *data = iio_priv(indio_dev);
	int ret;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH ||
	    info != IIO_EV_INFO_VALUE || val < 0 || val > LTR578_PS_DATA_MASK ||
	    val2 != 0)
		return -EINVAL;

	guard(mutex)(&data->lock);

	switch (dir) {
	case IIO_EV_DIR_RISING:
		ret = ltr578_write_ps_thresh(data, LTR578_PS_THRES_UP_0, val);
		if (!ret)
			data->ps_thresh_high = val;
		return ret;
	case IIO_EV_DIR_FALLING:
		ret = ltr578_write_ps_thresh(data, LTR578_PS_THRES_LOW_0, val);
		if (!ret)
			data->ps_thresh_low = val;
		return ret;
	default:
		return -EINVAL;
	}
}

static int ltr578_read_event_config(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir)
{
	struct ltr578_data *data = iio_priv(indio_dev);

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH)
		return -EINVAL;

	guard(mutex)(&data->lock);
	return data->ps_irq_enabled;
}

static int ltr578_write_event_config(struct iio_dev *indio_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir,
				     bool state)
{
	struct ltr578_data *data = iio_priv(indio_dev);
	int ret;

	if (chan->type != IIO_PROXIMITY || type != IIO_EV_TYPE_THRESH ||
	    data->client->irq <= 0)
		return -EINVAL;

	guard(mutex)(&data->lock);

	if (state)
		ret = regmap_set_bits(data->regmap, LTR578_INT_CFG,
				      LTR578_INT_CFG_PS_EN);
	else
		ret = regmap_clear_bits(data->regmap, LTR578_INT_CFG,
					LTR578_INT_CFG_PS_EN);
	if (ret)
		return ret;

	data->ps_irq_enabled = state;
	return 0;
}

static const struct iio_info ltr578_info = {
	.read_raw = ltr578_read_raw,
	.write_raw = ltr578_write_raw,
	.read_avail = ltr578_read_avail,
	.read_event_value = ltr578_read_event_value,
	.write_event_value = ltr578_write_event_value,
	.read_event_config = ltr578_read_event_config,
	.write_event_config = ltr578_write_event_config,
};

static irqreturn_t ltr578_irq_handler(int irq, void *private)
{
	struct iio_dev *indio_dev = private;
	struct ltr578_data *data = iio_priv(indio_dev);
	enum iio_event_direction dir;
	unsigned int status;
	int ret;

	ret = regmap_read(data->regmap, LTR578_MAIN_STATUS, &status);
	if (ret)
		return IRQ_NONE;

	if (!(status & LTR578_MAIN_STATUS_PS_INT))
		return IRQ_NONE;

	dir = (status & LTR578_MAIN_STATUS_PS_LOGIC) ?
	      IIO_EV_DIR_RISING : IIO_EV_DIR_FALLING;

	iio_push_event(indio_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
					    IIO_EV_TYPE_THRESH, dir),
		       iio_get_time_ns(indio_dev));

	return IRQ_HANDLED;
}

static void ltr578_disable_action(void *priv)
{
	struct ltr578_data *data = priv;

	regmap_write(data->regmap, LTR578_MAIN_CTRL, 0);
}

static int ltr578_probe(struct i2c_client *client)
{
	static const char * const regulators[] = { "vdd", "vddio" };
	struct device *dev = &client->dev;
	struct ltr578_data *data;
	struct iio_dev *indio_dev;
	unsigned int part_id;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);

	data->regmap = devm_regmap_init_i2c(client, &ltr578_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to initialize regmap\n");

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(regulators),
					     regulators);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable regulators\n");

	ret = regmap_read(data->regmap, LTR578_PART_ID, &part_id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read part ID\n");

	if (FIELD_GET(LTR578_PART_ID_MASK, part_id) != LTR578_PART_ID_LTR578)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected part ID 0x%02x\n", part_id);

	/* Reset sensor; chip may NACK the reset write, so ignore errors */
	regmap_write(data->regmap, LTR578_MAIN_CTRL, LTR578_MAIN_CTRL_SW_RESET);
	usleep_range(1000, 2000);

	device_property_read_u32(dev, "proximity-near-level", &data->near_level);
	if (data->near_level > 0 && data->near_level <= LTR578_PS_DATA_MASK) {
		data->ps_thresh_high = data->near_level;
		data->ps_thresh_low = data->near_level > 20 ?
				      data->near_level - 20 : 0;
	} else {
		data->ps_thresh_high = LTR578_PS_THRES_UP_DEFAULT;
		data->ps_thresh_low = LTR578_PS_THRES_LOW_DEFAULT;
	}

	/* Set the default integration time to 25ms according to downstream kernel. */
	data->int_time_ms = 25;
	data->int_time_reg = 0x40;

	ret = ltr578_init_device(data);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize sensor\n");

	ret = devm_add_action_or_reset(dev, ltr578_disable_action, data);
	if (ret)
		return ret;

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq,
						NULL, ltr578_irq_handler,
						IRQF_ONESHOT, "ltr578",
						indio_dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request IRQ\n");
	}

	i2c_set_clientdata(client, indio_dev);
	indio_dev->info = &ltr578_info;
	indio_dev->name = "ltr578";
	indio_dev->channels = ltr578_channels;
	indio_dev->num_channels = ARRAY_SIZE(ltr578_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	return devm_iio_device_register(dev, indio_dev);
}

static int ltr578_suspend(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct ltr578_data *data = iio_priv(indio_dev);

	guard(mutex)(&data->lock);
	return regmap_write(data->regmap, LTR578_MAIN_CTRL, 0);
}

static int ltr578_resume(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct ltr578_data *data = iio_priv(indio_dev);

	guard(mutex)(&data->lock);
	return ltr578_init_device(data);
}

static DEFINE_SIMPLE_DEV_PM_OPS(ltr578_pm_ops, ltr578_suspend, ltr578_resume);

static const struct i2c_device_id ltr578_id[] = {
	{ "ltr578" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ltr578_id);

static const struct of_device_id ltr578_of_match[] = {
	{ .compatible = "liteon,ltr578" },
	{ }
};
MODULE_DEVICE_TABLE(of, ltr578_of_match);

static struct i2c_driver ltr578_driver = {
	.driver = {
		.name = "ltr578",
		.of_match_table = ltr578_of_match,
		.pm = pm_sleep_ptr(&ltr578_pm_ops),
	},
	.probe = ltr578_probe,
	.id_table = ltr578_id,
};
module_i2c_driver(ltr578_driver);

MODULE_AUTHOR("Anaël Rosset <bakoubak85@gmail.com>");
MODULE_DESCRIPTION("Lite-On LTR-578 ambient light and proximity sensor driver");
MODULE_LICENSE("GPL");
