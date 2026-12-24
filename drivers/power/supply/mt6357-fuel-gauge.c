// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6357 fuel gauge driver
 *
 * The MT6357 integrates a current sense amplifier and a coulomb counter
 * behind the PMIC wrapper.  The battery voltage is provided by the PMIC
 * auxiliary ADC, while current and charge are latched from the gauge.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#include <linux/mfd/mt6357/registers.h>

#define MT6357_FG_MANUFACTURER			"MediaTek"
#define MT6357_FG_MODEL_NAME			"MT6357"

/* Sane room temperature reported when the NTC thermal zone is absent. */
#define MT6357_FG_DEFAULT_TEMP_TENTHS	250

#define MT6357_FGADC_CON0_FG_ON			BIT(0)

#define MT6357_FGADC_CON1_CMD			GENMASK(3, 0)
#define MT6357_FGADC_CON1_CMD_READ		0x1
#define MT6357_FGADC_CON1_CMD_CLEAR		0x8
#define MT6357_FGADC_CON1_LATCH			BIT(15)

#define MT6357_BM_TOP_CKPDN_CON0_FGADC_DIG_CK	BIT(3)
#define MT6357_BM_TOP_CKPDN_CON0_FGADC_ANA_CK	BIT(4)

#define MT6357_FG_ADC_POLL_US			1000
#define MT6357_FG_ADC_TIMEOUT_US		500000

#define MT6357_FG_AVG_SAMPLES			4
#define MT6357_FG_AVG_DELAY_US			1000

/*
 * The hardware reports current and charge in units defined for a 10 mOhm
 * sense resistor.  Scale the readings for the shunt described by the board.
 */
#define MT6357_FG_REFERENCE_SHUNT_UOHM		10000
#define MT6357_FG_CURRENT_LSB_NA		314331
#define MT6357_FG_CHARGE_LSB_NAH		11176

#define MT6357_FG_CURRENT_MASK			GENMASK(15, 0)
#define MT6357_FG_CURRENT_SIGN			BIT(15)
#define MT6357_FG_CHARGE_MASK			GENMASK(20, 0)
#define MT6357_FG_CHARGE_SIGN			BIT(20)

struct mt6357_fg {
	struct regmap *regmap;
	struct iio_channel *voltage;
	struct thermal_zone_device *tz;
	/* protects snapshot reads and cached state */
	struct mutex lock;
	u32 shunt_uohm;
	struct power_supply_battery_info *bat_info;
};

static s64 mt6357_fg_scale(s64 raw, s64 lsb, u32 shunt_uohm)
{
	return div64_s64(raw * lsb * MT6357_FG_REFERENCE_SHUNT_UOHM,
			 1000 * (s64)shunt_uohm);
}

static s64 mt6357_fg_decode_current(u32 raw)
{
	raw &= MT6357_FG_CURRENT_MASK;

	if (raw & MT6357_FG_CURRENT_SIGN)
		return -(s64)(MT6357_FG_CURRENT_MASK - raw);

	return raw;
}

static s64 mt6357_fg_decode_charge(u32 car0, u32 car1)
{
	/*
	 * CAR_CON1[15:0]:CAR_CON0[15:0] expose the charge counter in
	 * bits [31:11]; bit 31 is the sign bit.
	 */
	u32 raw = (((u32)car1 << 16) | car0) >> 11;

	if (raw & MT6357_FG_CHARGE_SIGN)
		return -(s64)(MT6357_FG_CHARGE_MASK - raw);

	return raw;
}

static int mt6357_fg_read_voltage(struct mt6357_fg *fg, int *voltage_uv)
{
	int voltage_mv;
	int ret;

	ret = iio_read_channel_processed(fg->voltage, &voltage_mv);
	if (ret)
		return ret;

	if (voltage_mv < 0)
		return -ERANGE;

	*voltage_uv = voltage_mv * 1000;

	return 0;
}

/* Each channel starts at its first latched data register. */
enum mt6357_fg_channel {
	MT6357_FG_CURRENT = MT6357_FGADC_CUR_CON0,
	MT6357_FG_CHARGE = MT6357_FGADC_CAR_CON0,
};

static int mt6357_fg_read_gauge(struct mt6357_fg *fg,
				enum mt6357_fg_channel channel, s64 *value)
{
	unsigned int status, low, high;
	int ret, release_ret, restore_ret;

	mutex_lock(&fg->lock);

	ret = regmap_update_bits(fg->regmap, MT6357_FGADC_CON1,
				 MT6357_FGADC_CON1_CMD,
				 MT6357_FGADC_CON1_CMD_READ);
	if (ret)
		goto release;

	ret = regmap_read_poll_timeout(fg->regmap, MT6357_FGADC_CON1, status,
				       status & MT6357_FGADC_CON1_LATCH,
				       MT6357_FG_ADC_POLL_US,
				       MT6357_FG_ADC_TIMEOUT_US);
	if (ret)
		goto release;

	ret = regmap_read(fg->regmap, channel, &low);
	if (!ret && channel == MT6357_FG_CHARGE)
		ret = regmap_read(fg->regmap, MT6357_FGADC_CAR_CON1, &high);

release:
	release_ret = regmap_update_bits(fg->regmap, MT6357_FGADC_CON1,
					 MT6357_FGADC_CON1_CMD,
					 MT6357_FGADC_CON1_CMD_CLEAR);
	if (!release_ret)
		release_ret = regmap_read_poll_timeout(fg->regmap,
						       MT6357_FGADC_CON1,
						       status,
						       !(status & MT6357_FGADC_CON1_LATCH),
						       MT6357_FG_ADC_POLL_US,
						       MT6357_FG_ADC_TIMEOUT_US);

	restore_ret = regmap_update_bits(fg->regmap, MT6357_FGADC_CON1,
					 MT6357_FGADC_CON1_CMD, 0);
	if (!release_ret)
		release_ret = restore_ret;
	if (!ret)
		ret = release_ret;

	if (!ret) {
		if (channel == MT6357_FG_CHARGE)
			*value = mt6357_fg_scale(mt6357_fg_decode_charge(low, high),
						 MT6357_FG_CHARGE_LSB_NAH,
						 fg->shunt_uohm);
		else
			*value = mt6357_fg_scale(mt6357_fg_decode_current(low),
						 MT6357_FG_CURRENT_LSB_NA,
						 fg->shunt_uohm);
	}

	mutex_unlock(&fg->lock);

	return ret;
}

enum mt6357_fg_avg_mode {
	MT6357_FG_AVG_VOLTAGE,
	MT6357_FG_AVG_CURRENT,
	MT6357_FG_AVG_POWER,
};

static int mt6357_fg_read_avg_sample(struct mt6357_fg *fg,
				     enum mt6357_fg_avg_mode mode,
				     s64 *sample)
{
	s64 current_ua;
	int voltage_uv;
	int ret;

	switch (mode) {
	case MT6357_FG_AVG_VOLTAGE:
		ret = mt6357_fg_read_voltage(fg, &voltage_uv);
		if (ret)
			return ret;
		*sample = voltage_uv;
		return 0;
	case MT6357_FG_AVG_CURRENT:
		return mt6357_fg_read_gauge(fg, MT6357_FG_CURRENT, sample);
	case MT6357_FG_AVG_POWER:
		ret = mt6357_fg_read_voltage(fg, &voltage_uv);
		if (ret)
			return ret;
		ret = mt6357_fg_read_gauge(fg, MT6357_FG_CURRENT, &current_ua);
		if (ret)
			return ret;
		*sample = (s64)voltage_uv * current_ua / 1000000;
		return 0;
	}

	return -EINVAL;
}

static int mt6357_fg_read_avg(struct mt6357_fg *fg,
			      enum mt6357_fg_avg_mode mode, int *value)
{
	s64 sum = 0;
	int ret;
	int i;

	/*
	 * A short bounded burst of samples: four reads over a few
	 * milliseconds, without a worker or any ADC configuration change.
	 */
	for (i = 0; i < MT6357_FG_AVG_SAMPLES; i++) {
		s64 sample;

		ret = mt6357_fg_read_avg_sample(fg, mode, &sample);
		if (ret)
			return ret;

		sum += sample;

		if (i + 1 < MT6357_FG_AVG_SAMPLES)
			usleep_range(MT6357_FG_AVG_DELAY_US,
				     MT6357_FG_AVG_DELAY_US * 2);
	}

	*value = clamp_t(s64, div_s64(sum, MT6357_FG_AVG_SAMPLES),
			 INT_MIN, INT_MAX);

	return 0;
}

static int mt6357_fg_read_capacity(struct mt6357_fg *fg, int *capacity)
{
	int voltage_uv;
	int temp_mc;
	int temp_c = 25;
	int cap;
	int ret;

	if (!fg->bat_info)
		return -ENODEV;

	ret = mt6357_fg_read_avg(fg, MT6357_FG_AVG_VOLTAGE, &voltage_uv);
	if (ret)
		return ret;

	if (fg->tz && !thermal_zone_get_temp(fg->tz, &temp_mc))
		temp_c = temp_mc / 1000;

	cap = power_supply_batinfo_ocv2cap(fg->bat_info, voltage_uv, temp_c);
	if (cap < 0)
		return cap;

	*capacity = clamp(cap, 0, 100);

	return 0;
}

static int mt6357_fg_read_power(struct mt6357_fg *fg, int *power_uw)
{
	s64 current_ua;
	int voltage_uv;
	int ret;

	ret = mt6357_fg_read_voltage(fg, &voltage_uv);
	if (ret)
		return ret;

	ret = mt6357_fg_read_gauge(fg, MT6357_FG_CURRENT, &current_ua);
	if (ret)
		return ret;

	*power_uw = clamp_t(s64, (s64)voltage_uv * current_ua / 1000000,
			    INT_MIN, INT_MAX);

	return 0;
}

static int mt6357_fg_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct mt6357_fg *fg = power_supply_get_drvdata(psy);
	s64 current_ua, charge_uah;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = MT6357_FG_MANUFACTURER;
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = MT6357_FG_MODEL_NAME;
		return 0;
	case POWER_SUPPLY_PROP_STATUS: {
		int capacity;

		if (power_supply_am_i_supplied(psy) <= 0) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}

		ret = mt6357_fg_read_gauge(fg, MT6357_FG_CURRENT, &current_ua);
		if (ret)
			return ret;

		if (current_ua > 0) {
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
			return 0;
		}

		ret = mt6357_fg_read_capacity(fg, &capacity);
		if (ret)
			return ret;

		if (capacity >= 98)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (current_ua < 0)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6357_fg_read_voltage(fg, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		return mt6357_fg_read_avg(fg, MT6357_FG_AVG_VOLTAGE,
					  &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		return mt6357_fg_read_capacity(fg, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL: {
		int capacity;

		ret = mt6357_fg_read_capacity(fg, &capacity);
		if (ret)
			return ret;

		if (capacity >= 98)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
		else if (capacity >= 70)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
		else if (capacity >= 20)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
		else if (capacity >= 5)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
		else
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
		return 0;
	}
	case POWER_SUPPLY_PROP_PRESENT:
		ret = mt6357_fg_read_voltage(fg, &val->intval);
		if (ret)
			return ret;

		if (val->intval <= 0)
			return -ENODATA;

		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = mt6357_fg_read_gauge(fg, MT6357_FG_CURRENT, &current_ua);
		if (ret)
			return ret;

		val->intval = clamp_t(s64, current_ua, INT_MIN, INT_MAX);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		return mt6357_fg_read_avg(fg, MT6357_FG_AVG_CURRENT,
					  &val->intval);
	case POWER_SUPPLY_PROP_POWER_NOW:
		return mt6357_fg_read_power(fg, &val->intval);
	case POWER_SUPPLY_PROP_POWER_AVG:
		return mt6357_fg_read_avg(fg, MT6357_FG_AVG_POWER,
					  &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = mt6357_fg_read_gauge(fg, MT6357_FG_CHARGE, &charge_uah);
		if (ret)
			return ret;

		val->intval = clamp_t(s64, charge_uah, INT_MIN, INT_MAX);
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		if (fg->tz && !thermal_zone_get_temp(fg->tz, &val->intval)) {
			/* The thermal zone reports milliCelsius. */
			val->intval /= 100;
		} else {
			/* No usable NTC: report a sane fallback. */
			val->intval = MT6357_FG_DEFAULT_TEMP_TENTHS;
		}
		return 0;
	case POWER_SUPPLY_PROP_TEMP_MIN:
	case POWER_SUPPLY_PROP_TEMP_MAX:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		if (!fg->bat_info)
			return -ENODEV;

		ret = power_supply_battery_info_get_prop(fg->bat_info, psp, val);
		if (ret)
			return ret;

		/* Battery info is in degrees Celsius; sysfs uses tenths. */
		val->intval *= 10;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		if (!fg->bat_info)
			return -ENODEV;

		return power_supply_battery_info_get_prop(fg->bat_info, psp, val);
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property mt6357_fg_properties[] = {
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_POWER_AVG,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_MIN,
	POWER_SUPPLY_PROP_TEMP_MAX,
	POWER_SUPPLY_PROP_TEMP_ALERT_MIN,
	POWER_SUPPLY_PROP_TEMP_ALERT_MAX,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_STATUS,
};

static const struct power_supply_desc mt6357_fg_desc = {
	.name = "mt6357-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6357_fg_properties,
	.num_properties = ARRAY_SIZE(mt6357_fg_properties),
	.get_property = mt6357_fg_get_property,
};

static int mt6357_fg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config psy_cfg = {};
	struct power_supply *psy;
	struct mt6397_chip *chip;
	struct mt6357_fg *fg;
	unsigned int val;
	int ret;

	if (!dev_of_node(dev))
		return -ENODEV;

	/* Both implementations own the same FGADC registers. */
	{
		struct device_node *parent = of_get_parent(dev_of_node(dev));
		struct device_node *sibling;

		for_each_available_child_of_node(parent, sibling) {
			if (of_device_is_compatible(sibling, "mediatek,mt6357-battery")) {
				of_node_put(sibling);
				of_node_put(parent);
				return dev_err_probe(dev, -EINVAL,
						     "multiple MT6357 gauges enabled\n");
			}
		}
		of_node_put(parent);
	}

	chip = dev_get_drvdata(dev->parent);
	if (!chip || !chip->regmap)
		return -ENODEV;

	fg = devm_kzalloc_obj(dev, *fg);
	if (!fg)
		return -ENOMEM;

	fg->regmap = chip->regmap;
	mutex_init(&fg->lock);

	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				       &fg->shunt_uohm);
	if (ret)
		return dev_err_probe(dev, ret, "missing shunt resistor\n");

	if (!fg->shunt_uohm)
		return dev_err_probe(dev, -EINVAL, "invalid shunt resistor\n");

	fg->voltage = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(fg->voltage))
		return dev_err_probe(dev, PTR_ERR(fg->voltage),
				     "failed to get voltage channel\n");

	fg->tz = thermal_zone_get_zone_by_name("battery-thermal");
	if (IS_ERR(fg->tz)) {
		ret = PTR_ERR(fg->tz);
		if (ret == -ENODEV) {
			/* Optional: TEMP reports a fallback without a thermal zone. */
			fg->tz = NULL;
		} else {
			return dev_err_probe(dev, ret,
					     "failed to get battery thermal zone\n");
		}
	}

	ret = regmap_read(fg->regmap, MT6357_BM_TOP_CKPDN_CON0, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read clock state\n");

	if (val & (MT6357_BM_TOP_CKPDN_CON0_FGADC_DIG_CK |
		   MT6357_BM_TOP_CKPDN_CON0_FGADC_ANA_CK)) {
		ret = regmap_update_bits(fg->regmap, MT6357_BM_TOP_CKPDN_CON0,
					 MT6357_BM_TOP_CKPDN_CON0_FGADC_DIG_CK |
					 MT6357_BM_TOP_CKPDN_CON0_FGADC_ANA_CK,
					 0);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to ungate gauge clocks\n");
	}

	ret = regmap_update_bits(fg->regmap, MT6357_FGADC_CON0,
				 MT6357_FGADC_CON0_FG_ON,
				 MT6357_FGADC_CON0_FG_ON);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable gauge\n");

	psy_cfg.drv_data = fg;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy = devm_power_supply_register(dev, &mt6357_fg_desc, &psy_cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "failed to register power supply\n");

	/*
	 * The power-supply core already parsed the monitored battery for this
	 * battery supply and retains it for the device lifetime; reuse it
	 * instead of parsing the DT a second time.
	 */
	fg->bat_info = psy->battery_info;

	return 0;
}

static const struct of_device_id mt6357_fg_of_match[] = {
	{ .compatible = "mediatek,mt6357-fuel-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_fg_of_match);

static struct platform_driver mt6357_fg_driver = {
	.probe = mt6357_fg_probe,
	.driver = {
		.name = "mt6357-fuel-gauge",
		.of_match_table = mt6357_fg_of_match,
	},
};
module_platform_driver(mt6357_fg_driver);

MODULE_DESCRIPTION("MediaTek MT6357 fuel gauge driver");
MODULE_LICENSE("GPL");
