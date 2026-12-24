// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6357 PMIC battery / fuel gauge driver
 *
 * Author: Anaël Rosset <bakoubak85@gmail.com>
 *
 * Uses MT6357 FGADC for battery current sensing, MT6357 AUXADC (via IIO)
 * for battery voltage and NTC thermistor temperature, and the simple-battery
 * OCV tables for capacity estimation.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>

/* MT6357_BM_TOP_RST_CON0 (0x0c1a / _CLR 0x0c1e) */
#define RG_FGADC_SWRST			BIT(0)
#define RG_BANK_FGADC_ANA_SWRST		BIT(4)
#define FGADC_SWRST_MASK		(RG_FGADC_SWRST | RG_BANK_FGADC_ANA_SWRST)

/* MT6357_BM_TOP_CKPDN_CON0 (0x0c0c / _CLR 0x0c10) */
#define RG_FGADC_FT_CK_PDN		BIT(2)
#define RG_FGADC_DIG_CK_PDN		BIT(3)
#define RG_FGADC_ANA_CK_PDN		BIT(4)
#define FGADC_CK_PDN_MASK		(RG_FGADC_FT_CK_PDN | \
					 RG_FGADC_DIG_CK_PDN | \
					 RG_FGADC_ANA_CK_PDN)

/* MT6357_FGADC_CON0 (0x0d08) */
#define FG_ON				BIT(0)

/* MT6357_FGADC_CON1 (0x0d0a) */
#define FG_SW_READ_PRE			BIT(0)
#define FG_SW_RSTCLR			BIT(1)
#define FG_SW_CLEAR			BIT(3)
#define FG_TIME_RST			BIT(9)
#define FG_CHARGE_RST			BIT(10)
#define FG_LATCHDATA_ST			BIT(15)

/*
 * FGADC current LSB: 314.331 uA per LSB for a 10 mOhm sense resistor
 * (UNIT_FGCURRENT = 314331, scaled by / 1000 to obtain microamps).
 */
#define MT6357_FG_UNIT_CURRENT		314331LL
/*
 * FGADC coulomb LSB: 11.176 uAh per 20-bit LSB for a 10 mOhm sense resistor
 * (UNIT_FGCAR = 11176, scaled by / 1000 to obtain microamp-hours).
 */
#define MT6357_FG_UNIT_CAR		11176LL
#define MT6357_DEFAULT_R_FG_MOHM	10
#define MT6357_DEFAULT_PULL_UP_OHM	16900
#define MT6357_DEFAULT_PULL_UP_MV	1800
#define MT6357_AUXADC_VREF_MV		1800

/*
 * BATON/NTC input is biased above the AUXADC reference when nothing pulls
 * it low: conversions then clip near full scale and the computed NTC
 * resistance becomes meaningless (reported as -40 degC on boards whose
 * battery sense lines are not wired to the MT6357). Treat such readings
 * as "not available" and let the caller report a sane fallback instead.
 */
#define MT6357_NTC_ADC_INVALID_MV	1700

/* Sane room temperature used when the battery NTC cannot be read. */
#define MT6357_DEFAULT_TEMP_TENTHS	250

struct mt6357_ntc_entry {
	int temp_tenths;
	u32 resistance_ohm;
};

/* Standard 10 kOhm NTC thermistor table (from MediaTek MT6357 reference) */
static const struct mt6357_ntc_entry mt6357_ntc_table[] = {
	{ -400, 195652 },
	{ -350, 148171 },
	{ -300, 113347 },
	{ -250,  87559 },
	{ -200,  68237 },
	{ -150,  53650 },
	{ -100,  42506 },
	{  -50,  33892 },
	{    0,  27219 },
	{   50,  22021 },
	{  100,  17926 },
	{  150,  14674 },
	{  200,  12081 },
	{  250,  10000 },
	{  300,   8315 },
	{  350,   6948 },
	{  400,   5834 },
	{  450,   4917 },
	{  500,   4161 },
	{  550,   3535 },
	{  600,   3014 },
};

struct mt6357_battery {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_battery_info *bat_info;
	struct iio_channel *chan_vbat;
	struct iio_channel *chan_vbat_ext;
	struct iio_channel *chan_temp;
	struct mutex lock;
	struct mutex state_lock;
	u32 r_fg_mohm;
	u32 rbat_pull_up_ohm;
	u32 rbat_pull_up_mv;
	int temp_fallback_tenths;
	bool ocv_initialized;
	int filtered_ocv_uv;
	bool soc_initialized;
	s64 base_q_uah;
	s64 base_car_uah;
	int last_cap;
	unsigned long last_cap_jiffies;
};

static int mt6357_battery_read_vbat_uv(struct mt6357_battery *di, int *vbat_uv)
{
	int val, raw, ret;

	/*
	 * Prefer the external battery voltage channel: on dual-PMIC designs
	 * (MT6357 + MT6370 charger) the battery voltage is measured by the
	 * charger PMIC, while the MT6357 AUXADC battery inputs (BATSNS/
	 * ISENSE/IMP/NAFG) are not wired and read full scale.
	 */
	if (di->chan_vbat_ext) {
		ret = iio_read_channel_processed(di->chan_vbat_ext, &val);
		if (!ret) {
			if (val < 0)
				return -ERANGE;

			*vbat_uv = val * 1000;	/* mV -> uV */
			return 0;
		}
	}

	ret = iio_read_channel_raw(di->chan_vbat, &raw);
	if (ret < 0)
		return ret;

	/* BATADC: 15-bit, ratio 3:1, VREF 1800 mV */
	*vbat_uv = div_s64((s64)raw * 3 * MT6357_AUXADC_VREF_MV * 1000, 32768);
	return 0;
}

static int mt6357_battery_ntc_r_to_temp(u32 res_ohm)
{
	const struct mt6357_ntc_entry *tbl = mt6357_ntc_table;
	size_t n = ARRAY_SIZE(mt6357_ntc_table);
	size_t i;

	if (res_ohm >= tbl[0].resistance_ohm)
		return tbl[0].temp_tenths;
	if (res_ohm <= tbl[n - 1].resistance_ohm)
		return tbl[n - 1].temp_tenths;

	for (i = 1; i < n; i++) {
		if (res_ohm >= tbl[i].resistance_ohm) {
			s64 r1 = tbl[i - 1].resistance_ohm;
			s64 r2 = tbl[i].resistance_ohm;
			s64 t1 = tbl[i - 1].temp_tenths;
			s64 t2 = tbl[i].temp_tenths;

			return t1 + div_s64((r1 - res_ohm) * (t2 - t1), r1 - r2);
		}
	}

	return 250;
}

static int mt6357_battery_read_temp(struct mt6357_battery *di, int *temp_tenths)
{
	int raw, ret;
	u32 vtemp_mv, r_ntc;

	if (!di->chan_temp)
		goto fallback;

	ret = iio_read_channel_raw(di->chan_temp, &raw);
	if (ret < 0)
		goto fallback;

	/* BAT_TEMP: 12-bit, ratio 1:1, VREF 1800 mV */
	vtemp_mv = (u32)raw * MT6357_AUXADC_VREF_MV / 4096;

	/*
	 * The NTC voltage must stay below the pull-up rail (1.8 V here):
	 * readings clipping near full scale mean the thermistor is absent
	 * or not wired to this PMIC and cannot be converted to a
	 * meaningful temperature.
	 */
	if (vtemp_mv >= MT6357_NTC_ADC_INVALID_MV)
		goto fallback;

	if (vtemp_mv >= di->rbat_pull_up_mv)
		goto fallback;

	r_ntc = div_u64((u64)di->rbat_pull_up_ohm * vtemp_mv,
			di->rbat_pull_up_mv - vtemp_mv);
	*temp_tenths = mt6357_battery_ntc_r_to_temp(r_ntc);
	return 0;

fallback:
	*temp_tenths = di->temp_fallback_tenths;
	return 0;
}

static int mt6357_battery_read_current_ua(struct mt6357_battery *di, int *curr_ua)
{
	unsigned int val;
	s64 curr_raw;
	int ret;

	guard(mutex)(&di->lock);

	ret = regmap_read(di->regmap, MT6357_FGADC_CUR_CON3, &val);
	if (ret)
		return ret;

	/* Two's complement 16-bit CIC2 value: positive = charging, negative = discharging */
	curr_raw = (s16)(val & 0xffff);
	curr_raw = div_s64(curr_raw * MT6357_FG_UNIT_CURRENT, 1000);
	if (di->r_fg_mohm != MT6357_DEFAULT_R_FG_MOHM)
		curr_raw = div_s64(curr_raw * MT6357_DEFAULT_R_FG_MOHM,
				   di->r_fg_mohm);

	*curr_ua = (int)curr_raw;
	return 0;
}

static int mt6357_battery_read_car_uah(struct mt6357_battery *di, s64 *car_uah)
{
	unsigned int car_lo = 0, car_hi = 0, val;
	u32 raw_20bit;
	s64 car_lsb;
	int ret;

	guard(mutex)(&di->lock);

	ret = regmap_update_bits(di->regmap, MT6357_FGADC_CON1,
				 FG_SW_READ_PRE, FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(di->regmap, MT6357_FGADC_CON1, val,
				       val & FG_LATCHDATA_ST, 100, 10000);
	if (ret)
		goto out_clear;

	ret = regmap_read(di->regmap, MT6357_FGADC_CAR_CON0, &car_lo);
	if (ret)
		goto out_clear;

	ret = regmap_read(di->regmap, MT6357_FGADC_CAR_CON1, &car_hi);

out_clear:
	regmap_update_bits(di->regmap, MT6357_FGADC_CON1,
			   FG_SW_CLEAR | FG_SW_READ_PRE, FG_SW_CLEAR);
	regmap_read_poll_timeout(di->regmap, MT6357_FGADC_CON1, val,
				 !(val & FG_LATCHDATA_ST), 100, 10000);
	regmap_update_bits(di->regmap, MT6357_FGADC_CON1, FG_SW_CLEAR, 0);

	if (ret)
		return ret;

	/* 20-bit signed coulomb counter across CAR_CON0[15:11] and CAR_CON1[15:0] */
	raw_20bit = (car_lo >> 11) | ((car_hi & 0x7fff) << 5);
	if (car_hi & BIT(15))
		car_lsb = -((s64)0x100000 - raw_20bit);
	else
		car_lsb = (s64)raw_20bit;

	car_lsb = div_s64(car_lsb * MT6357_FG_UNIT_CAR, 1000);
	if (di->r_fg_mohm != MT6357_DEFAULT_R_FG_MOHM)
		car_lsb = div_s64(car_lsb * MT6357_DEFAULT_R_FG_MOHM,
				  di->r_fg_mohm);

	*car_uah = car_lsb;
	return 0;
}

static int mt6357_battery_fg_init(struct mt6357_battery *di)
{
	unsigned int con0 = 0;
	int ret;

	/* Release FGADC digital and analog resets if asserted */
	ret = regmap_write(di->regmap, MT6357_BM_TOP_RST_CON0_CLR,
			   FGADC_SWRST_MASK);
	if (ret)
		return ret;

	/* Un-gate FGADC FT, digital and analog clocks */
	ret = regmap_write(di->regmap, MT6357_BM_TOP_CKPDN_CON0_CLR,
			   FGADC_CK_PDN_MASK);
	if (ret)
		return ret;

	ret = regmap_read(di->regmap, MT6357_FGADC_CON0, &con0);
	if (ret)
		return ret;

	if (!(con0 & FG_ON)) {
		/* Enable FGADC hardware and reset coulomb/time counters */
		ret = regmap_update_bits(di->regmap, MT6357_FGADC_CON0,
					 FG_ON, FG_ON);
		if (ret)
			return ret;

		ret = regmap_update_bits(di->regmap, MT6357_FGADC_CON1,
					 FG_TIME_RST | FG_CHARGE_RST,
					 FG_TIME_RST | FG_CHARGE_RST);
		if (ret)
			return ret;

		fsleep(1000);

		ret = regmap_update_bits(di->regmap, MT6357_FGADC_CON1,
					 FG_TIME_RST | FG_CHARGE_RST, 0);
		if (ret)
			return ret;
	}

	/* Clear any pending SW reset */
	ret = regmap_update_bits(di->regmap, MT6357_FGADC_CON1,
				 FG_SW_RSTCLR, 0);
	if (ret)
		return ret;

	/* Allow the first FGADC conversion to settle after init */
	if (!(con0 & FG_ON))
		msleep(50);

	return 0;
}

static int mt6357_battery_get_capacity(struct mt6357_battery *di, int *cap)
{
	int vbat_uv, curr_ua = 0, temp_tenths = 250;
	int ocv_uv, r_int_uohm, ocv_soc, car_soc, ret;
	s64 q_max_uah, car_uah = 0, q_now_uah;
	bool have_car;

	ret = mt6357_battery_read_vbat_uv(di, &vbat_uv);
	if (ret)
		return ret;

	if (mt6357_battery_read_current_ua(di, &curr_ua) < 0)
		curr_ua = 0;

	if (mt6357_battery_read_temp(di, &temp_tenths) < 0)
		temp_tenths = 250;

	have_car = (mt6357_battery_read_car_uah(di, &car_uah) == 0);

	r_int_uohm = di->bat_info->factory_internal_resistance_uohm;
	if (r_int_uohm <= 0)
		r_int_uohm = 135000;

	q_max_uah = di->bat_info->charge_full_design_uah;
	if (q_max_uah <= 0)
		q_max_uah = 5000000;

	ocv_uv = vbat_uv - div_s64((s64)curr_ua * r_int_uohm, 1000000);

	guard(mutex)(&di->state_lock);

	if (!di->ocv_initialized) {
		di->filtered_ocv_uv = ocv_uv;
		di->ocv_initialized = true;
	} else {
		di->filtered_ocv_uv =
			div_s64((s64)di->filtered_ocv_uv * 7 + ocv_uv, 8);
	}

	ret = power_supply_batinfo_ocv2cap(di->bat_info, di->filtered_ocv_uv,
					   temp_tenths / 10);
	if (ret < 0)
		return ret;

	ocv_soc = clamp_val(ret, 0, 100);

	if (!di->soc_initialized) {
		di->base_q_uah = div_s64((s64)ocv_soc * q_max_uah, 100);
		di->base_car_uah = car_uah;
		di->last_cap = ocv_soc;
		di->last_cap_jiffies = jiffies;
		di->soc_initialized = true;
		*cap = ocv_soc;
		return 0;
	}

	if (have_car) {
		q_now_uah = clamp_val(di->base_q_uah + (car_uah - di->base_car_uah),
				      0, q_max_uah);
		car_soc = (int)div_s64(q_now_uah * 100 + q_max_uah / 2, q_max_uah);

		/* Gently recalibrate coulomb baseline if it diverges from OCV */
		if (abs(car_soc - ocv_soc) > 5 &&
		    time_after(jiffies, di->last_cap_jiffies + 30 * HZ)) {
			s64 step_uah = div_s64(q_max_uah, 100);

			di->base_q_uah += (ocv_soc > car_soc) ? step_uah : -step_uah;
			di->last_cap_jiffies = jiffies;
		}
		di->last_cap = clamp_val(car_soc, 0, 100);
	} else if (ocv_soc != di->last_cap &&
		   time_after(jiffies, di->last_cap_jiffies + 5 * HZ)) {
		di->last_cap += (ocv_soc > di->last_cap) ? 1 : -1;
		di->last_cap_jiffies = jiffies;
	}

	*cap = di->last_cap;
	return 0;
}

static int mt6357_battery_get_status(struct mt6357_battery *di, int *status)
{
	struct power_supply *chg_psy;
	union power_supply_propval chg_val;
	int curr_ua = 0, cap = 0, supplied;

	if (mt6357_battery_read_current_ua(di, &curr_ua) < 0)
		curr_ua = 0;

	chg_psy = power_supply_get_by_name("mt6370-charger");
	if (chg_psy) {
		int ret = power_supply_get_property(chg_psy,
						  POWER_SUPPLY_PROP_STATUS,
						  &chg_val);
		power_supply_put(chg_psy);
		if (!ret && chg_val.intval != POWER_SUPPLY_STATUS_UNKNOWN) {
			if (chg_val.intval == POWER_SUPPLY_STATUS_CHARGING &&
			    mt6357_battery_get_capacity(di, &cap) == 0 &&
			    cap >= 100 && curr_ua >= 0 &&
			    di->bat_info->charge_term_current_ua > 0 &&
			    curr_ua <= di->bat_info->charge_term_current_ua)
				*status = POWER_SUPPLY_STATUS_FULL;
			else
				*status = chg_val.intval;
			return 0;
		}
	}

	supplied = power_supply_am_i_supplied(di->psy);
	if (supplied > 0) {
		if (mt6357_battery_get_capacity(di, &cap) == 0 && cap >= 100 &&
		    curr_ua >= 0 &&
		    (di->bat_info->charge_term_current_ua <= 0 ||
		     curr_ua <= di->bat_info->charge_term_current_ua))
			*status = POWER_SUPPLY_STATUS_FULL;
		else if (curr_ua > 0)
			*status = POWER_SUPPLY_STATUS_CHARGING;
		else
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	} else {
		if (curr_ua > 50000)
			*status = POWER_SUPPLY_STATUS_CHARGING;
		else
			*status = POWER_SUPPLY_STATUS_DISCHARGING;
	}

	return 0;
}

static int mt6357_battery_get_health(struct mt6357_battery *di, int *health)
{
	int temp_tenths, vbat_uv;

	if (mt6357_battery_read_temp(di, &temp_tenths) == 0) {
		if (di->bat_info->temp_max < INT_MAX &&
		    temp_tenths > di->bat_info->temp_max * 10) {
			*health = POWER_SUPPLY_HEALTH_OVERHEAT;
			return 0;
		}
		if (di->bat_info->temp_min > INT_MIN &&
		    temp_tenths < di->bat_info->temp_min * 10) {
			*health = POWER_SUPPLY_HEALTH_COLD;
			return 0;
		}
	}

	if (mt6357_battery_read_vbat_uv(di, &vbat_uv) == 0 &&
	    di->bat_info->voltage_max_design_uv > 0 &&
	    vbat_uv > di->bat_info->voltage_max_design_uv + 100000) {
		*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}

	*health = POWER_SUPPLY_HEALTH_GOOD;
	return 0;
}

static int mt6357_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct mt6357_battery *di = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		return mt6357_battery_get_status(di, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return mt6357_battery_get_health(di, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6357_battery_read_vbat_uv(di, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6357_battery_read_current_ua(di, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		return mt6357_battery_get_capacity(di, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		return mt6357_battery_read_temp(di, &val->intval);
	case POWER_SUPPLY_PROP_TEMP_MAX:
		if (di->bat_info->temp_max >= INT_MAX)
			return -EINVAL;
		val->intval = di->bat_info->temp_max * 10;
		return 0;
	case POWER_SUPPLY_PROP_TEMP_MIN:
		if (di->bat_info->temp_min <= INT_MIN)
			return -EINVAL;
		val->intval = di->bat_info->temp_min * 10;
		return 0;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		if (di->bat_info->temp_alert_max >= INT_MAX)
			return -EINVAL;
		val->intval = di->bat_info->temp_alert_max * 10;
		return 0;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
		if (di->bat_info->temp_alert_min <= INT_MIN)
			return -EINVAL;
		val->intval = di->bat_info->temp_alert_min * 10;
		return 0;
	default:
		if (power_supply_battery_info_has_prop(di->bat_info, psp))
			return power_supply_battery_info_get_prop(di->bat_info,
								  psp, val);
		return -EINVAL;
	}
}

static const enum power_supply_property mt6357_battery_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_MIN,
	POWER_SUPPLY_PROP_TEMP_MAX,
	POWER_SUPPLY_PROP_TEMP_ALERT_MIN,
	POWER_SUPPLY_PROP_TEMP_ALERT_MAX,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
};

static const struct power_supply_desc mt6357_battery_desc = {
	.name			= "mt6357-battery",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.properties		= mt6357_battery_props,
	.num_properties		= ARRAY_SIZE(mt6357_battery_props),
	.get_property		= mt6357_battery_get_property,
	.external_power_changed	= power_supply_changed,
};

static void mt6357_battery_put_info(void *data)
{
	struct mt6357_battery *di = data;

	power_supply_put_battery_info(di->psy, di->bat_info);
}

static int mt6357_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config psy_cfg = {};
	struct mt6357_battery *di;
	int ret;

	/* The MFD also supports a different gauge described by its own node. */
	if (!dev_of_node(dev))
		return -ENODEV;

	/* Both implementations own the same FGADC registers. */
	{
		struct device_node *parent = of_get_parent(dev_of_node(dev));
		struct device_node *sibling;

		for_each_available_child_of_node(parent, sibling) {
			if (of_device_is_compatible(sibling, "mediatek,mt6357-fuel-gauge")) {
				of_node_put(sibling);
				of_node_put(parent);
				return dev_err_probe(dev, -EINVAL, "multiple MT6357 gauges enabled\n");
			}
		}
		of_node_put(parent);
	}

	di = devm_kzalloc(dev, sizeof(*di), GFP_KERNEL);
	if (!di)
		return -ENOMEM;

	di->dev = dev;
	di->regmap = dev_get_regmap(dev->parent->parent, NULL);
	if (!di->regmap)
		di->regmap = dev_get_regmap(dev->parent, NULL);
	if (!di->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get parent regmap\n");

	ret = devm_mutex_init(dev, &di->lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &di->state_lock);
	if (ret)
		return ret;

	ret = mt6357_battery_fg_init(di);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize FGADC\n");

	di->chan_vbat = devm_iio_channel_get(dev, "batadc");
	if (IS_ERR(di->chan_vbat))
		return dev_err_probe(dev, PTR_ERR(di->chan_vbat),
				     "Failed to get batadc IIO channel\n");

	/* Optional external battery voltage channel (see read_vbat_uv). */
	di->chan_vbat_ext = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(di->chan_vbat_ext)) {
		if (PTR_ERR(di->chan_vbat_ext) == -ENODEV)
			di->chan_vbat_ext = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(di->chan_vbat_ext),
					     "Failed to get voltage IIO channel\n");
	} else if (!di->chan_vbat_ext) {
		return dev_err_probe(dev, -ENODEV, "Empty voltage IIO channel\n");
	}

	di->chan_temp = devm_iio_channel_get(dev, "battemp");
	if (IS_ERR(di->chan_temp)) {
		if (PTR_ERR(di->chan_temp) == -ENODEV)
			di->chan_temp = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(di->chan_temp),
					     "Failed to get battemp IIO channel\n");
	}

	// Check for the resistance settings set in the device tree and store in the device infos struct
	di->r_fg_mohm = MT6357_DEFAULT_R_FG_MOHM;
	device_property_read_u32(dev, "mediatek,r-fg-mohm", &di->r_fg_mohm);
	if (!di->r_fg_mohm)
		di->r_fg_mohm = MT6357_DEFAULT_R_FG_MOHM;

	di->rbat_pull_up_ohm = MT6357_DEFAULT_PULL_UP_OHM;
	device_property_read_u32(dev, "mediatek,rbat-pull-up-ohms",
				 &di->rbat_pull_up_ohm);

	di->rbat_pull_up_mv = MT6357_DEFAULT_PULL_UP_MV;
	device_property_read_u32(dev, "mediatek,rbat-pull-up-mv",
				 &di->rbat_pull_up_mv);

	{
		u32 temp_c = MT6357_DEFAULT_TEMP_TENTHS / 10;

		device_property_read_u32(dev, "mediatek,fallback-temp-celsius",
					 &temp_c);
		/* Degrees Celsius to tenths of degrees, clamped to a sane range. */
		di->temp_fallback_tenths = clamp_t(u32, temp_c, 0, 60) * 10;
	}

	psy_cfg.drv_data = di;
	psy_cfg.fwnode = dev_fwnode(dev);

	di->psy = devm_power_supply_register(dev, &mt6357_battery_desc, &psy_cfg);
	if (IS_ERR(di->psy))
		return dev_err_probe(dev, PTR_ERR(di->psy),
				     "Failed to register power supply\n");

	ret = power_supply_get_battery_info(di->psy, &di->bat_info);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to get battery info from DT\n");

	ret = devm_add_action_or_reset(dev, mt6357_battery_put_info, di);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, di);

	return 0;
}

static const struct of_device_id mt6357_battery_of_match[] = {
	{ .compatible = "mediatek,mt6357-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_battery_of_match);

static struct platform_driver mt6357_battery_driver = {
	.driver = {
		.name = "mt6357-battery",
		.of_match_table = mt6357_battery_of_match,
	},
	.probe = mt6357_battery_probe,
};
module_platform_driver(mt6357_battery_driver);

MODULE_AUTHOR("Anaël Rosset <bakoubak85@gmail.com>");
MODULE_DESCRIPTION("MediaTek MT6357 PMIC battery fuel gauge driver");
MODULE_LICENSE("GPL");
