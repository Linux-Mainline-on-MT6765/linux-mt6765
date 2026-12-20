// SPDX-License-Identifier: GPL-2.0
/*
 * Willsemi WUSB3801 Type-C port controller driver
 *
 * Copyright (C) 2022 Samuel Holland <samuel@sholland.org>
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/role.h>
#include <linux/usb/typec.h>
#include <linux/workqueue.h>

#define WUSB3801_RETRY_DELAY_MS 1000
#define WUSB3801_MAX_RETRIES 30

#define WUSB3801_REG_DEVICE_ID		0x01
#define WUSB3801_REG_CTRL0		0x02
#define WUSB3801_REG_INT		0x03
#define WUSB3801_REG_STAT		0x04
#define WUSB3801_REG_CTRL1		0x05
#define WUSB3801_REG_TEST00		0x06
#define WUSB3801_REG_TEST01		0x07
#define WUSB3801_REG_TEST02		0x08
#define WUSB3801_REG_TEST03		0x09
#define WUSB3801_REG_TEST04		0x0a
#define WUSB3801_REG_TEST05		0x0b
#define WUSB3801_REG_TEST06		0x0c
#define WUSB3801_REG_TEST07		0x0d
#define WUSB3801_REG_TEST08		0x0e
#define WUSB3801_REG_TEST09		0x0f
#define WUSB3801_REG_TEST0A		0x10
#define WUSB3801_REG_TEST0B		0x11
#define WUSB3801_REG_TEST0C		0x12
#define WUSB3801_REG_TEST0D		0x13
#define WUSB3801_REG_TEST0E		0x14
#define WUSB3801_REG_TEST0F		0x15
#define WUSB3801_REG_TEST10		0x16
#define WUSB3801_REG_TEST11		0x17
#define WUSB3801_REG_TEST12		0x18

#define WUSB3801_DEVICE_ID_VERSION_ID	GENMASK(7, 3)
#define WUSB3801_DEVICE_ID_VENDOR_ID	GENMASK(2, 0)

#define WUSB3801_CTRL0_DIS_ACC_SUPPORT	BIT(7)
#define WUSB3801_CTRL0_TRY		GENMASK(6, 5)
#define WUSB3801_CTRL0_TRY_NONE		(0x0 << 5)
#define WUSB3801_CTRL0_TRY_SNK		(0x1 << 5)
#define WUSB3801_CTRL0_TRY_SRC		(0x2 << 5)
#define WUSB3801_CTRL0_CURRENT		GENMASK(4, 3) /* SRC */
#define WUSB3801_CTRL0_CURRENT_DEFAULT	(0x0 << 3)
#define WUSB3801_CTRL0_CURRENT_1_5A	(0x1 << 3)
#define WUSB3801_CTRL0_CURRENT_3_0A	(0x2 << 3)
#define WUSB3801_CTRL0_ROLE		GENMASK(2, 1)
#define WUSB3801_CTRL0_ROLE_SNK		(0x0 << 1)
#define WUSB3801_CTRL0_ROLE_SRC		(0x1 << 1)
#define WUSB3801_CTRL0_ROLE_DRP		(0x2 << 1)
#define WUSB3801_CTRL0_INT_MASK		BIT(0)

#define WUSB3801_INT_ATTACHED		BIT(0)
#define WUSB3801_INT_DETACHED		BIT(1)

#define WUSB3801_STAT_VBUS_DETECTED	BIT(7)
#define WUSB3801_STAT_CURRENT		GENMASK(6, 5) /* SNK */
#define WUSB3801_STAT_CURRENT_STANDBY	(0x0 << 5)
#define WUSB3801_STAT_CURRENT_DEFAULT	(0x1 << 5)
#define WUSB3801_STAT_CURRENT_1_5A	(0x2 << 5)
#define WUSB3801_STAT_CURRENT_3_0A	(0x3 << 5)
#define WUSB3801_STAT_PARTNER		GENMASK(4, 2)
#define WUSB3801_STAT_PARTNER_STANDBY	(0x0 << 2)
#define WUSB3801_STAT_PARTNER_SNK	(0x1 << 2)
#define WUSB3801_STAT_PARTNER_SRC	(0x2 << 2)
#define WUSB3801_STAT_PARTNER_AUDIO	(0x3 << 2)
#define WUSB3801_STAT_PARTNER_DEBUG	(0x4 << 2)
#define WUSB3801_STAT_ORIENTATION	GENMASK(1, 0)
#define WUSB3801_STAT_ORIENTATION_NONE	(0x0 << 0)
#define WUSB3801_STAT_ORIENTATION_CC1	(0x1 << 0)
#define WUSB3801_STAT_ORIENTATION_CC2	(0x2 << 0)
#define WUSB3801_STAT_ORIENTATION_BOTH	(0x3 << 0)

#define WUSB3801_CTRL1_SM_RESET		BIT(0)

#define WUSB3801_TEST01_VENDOR_SUB_ID	(BIT(7) | BIT(5))

#define WUSB3801_TEST00_CC_STATUS	BIT(6)

#define WUSB3801_TEST02_FORCE_ERR_RCY	BIT(8)

#define WUSB3801_TEST0A_WAIT_VBUS	BIT(5)

struct wusb3801 {
	struct typec_capability	cap;
	struct device		*dev;
	/* Serializes IRQ and delayed reconciliation of the port state. */
	struct mutex		lock;
	struct delayed_work	retry_work;
	struct list_head	role_list;
	unsigned int		retries;
	unsigned int		observed_partner_type;
	enum usb_role		applied_role;
	bool			role_valid;
	struct typec_partner	*partner;
	struct typec_port	*port;
	struct regmap		*regmap;
	struct regulator	*otg_supply;
	bool			otg_supply_deferred;
	struct regulator	*vbus_supply;
	struct usb_role_switch	*role_sw;
	struct power_supply_desc	psy_desc;
	struct power_supply	*psy;
	unsigned int		current_max;
	bool			psy_online;
	unsigned int		partner_type;
	unsigned int		vendor_sub_id;
	unsigned int		patched_orientation;
	enum typec_port_type	port_type;
	enum typec_pwr_opmode	pwr_opmode;
	bool			vbus_on;
	bool			boost_enabled;
	bool			switch_enabled;
};

/*
 * TCL 30 SE: hold_role=1 leaves the USB role and the VBUS boost to userspace (casper-usb-boot). Without it every CC event
 * (hub unplugged, a powered hub seen as a source) switches the controller to device mode and the boost off, which kills
 * hot-swapping of docks.
 */
static bool hold_role;
static LIST_HEAD(wusb3801_role_list);
static DEFINE_MUTEX(wusb3801_role_list_lock);

static int wusb3801_set_hold_role(const char *val, const struct kernel_param *kp)
{
	struct wusb3801 *wusb3801;
	bool *hold = kp->arg;
	bool requested;
	int ret;

	ret = kstrtobool(val ?: "1", &requested);
	if (ret)
		return ret;

	mutex_lock(&wusb3801_role_list_lock);
	if (*hold == requested)
		goto unlock;

	WRITE_ONCE(*hold, requested);
	list_for_each_entry(wusb3801, &wusb3801_role_list, role_list) {
		/* Wait for any transaction still using the previous policy. */
		mutex_lock(&wusb3801->lock);
		if (!requested) {
			wusb3801->role_valid = false;
			wusb3801->retries = 0;
			mod_delayed_work(system_dfl_wq, &wusb3801->retry_work, 0);
		}
		mutex_unlock(&wusb3801->lock);
	}

unlock:
	mutex_unlock(&wusb3801_role_list_lock);
	return 0;
}

static const struct kernel_param_ops wusb3801_hold_role_ops = {
	.set = wusb3801_set_hold_role,
	.get = param_get_bool,
};
module_param_cb(hold_role, &wusb3801_hold_role_ops, &hold_role, 0644);
MODULE_PARM_DESC(hold_role, "do not change the USB role or VBUS on CC events (userspace controls them)");

static enum typec_role wusb3801_get_default_role(struct wusb3801 *wusb3801)
{
	switch (wusb3801->port_type) {
	case TYPEC_PORT_SRC:
		return TYPEC_SOURCE;
	case TYPEC_PORT_SNK:
		return TYPEC_SINK;
	case TYPEC_PORT_DRP:
	default:
		if (wusb3801->cap.prefer_role == TYPEC_SOURCE)
			return TYPEC_SOURCE;
		return TYPEC_SINK;
	}
}

static int wusb3801_map_port_type(enum typec_port_type type)
{
	switch (type) {
	case TYPEC_PORT_SRC:
		return WUSB3801_CTRL0_ROLE_SRC;
	case TYPEC_PORT_SNK:
		return WUSB3801_CTRL0_ROLE_SNK;
	case TYPEC_PORT_DRP:
	default:
		return WUSB3801_CTRL0_ROLE_DRP;
	}
}

static int wusb3801_map_pwr_opmode(enum typec_pwr_opmode mode)
{
	switch (mode) {
	case TYPEC_PWR_MODE_USB:
	default:
		return WUSB3801_CTRL0_CURRENT_DEFAULT;
	case TYPEC_PWR_MODE_1_5A:
		return WUSB3801_CTRL0_CURRENT_1_5A;
	case TYPEC_PWR_MODE_3_0A:
		return WUSB3801_CTRL0_CURRENT_3_0A;
	}
}

static unsigned int wusb3801_map_try_role(int role)
{
	switch (role) {
	case TYPEC_NO_PREFERRED_ROLE:
	default:
		return WUSB3801_CTRL0_TRY_NONE;
	case TYPEC_SINK:
		return WUSB3801_CTRL0_TRY_SNK;
	case TYPEC_SOURCE:
		return WUSB3801_CTRL0_TRY_SRC;
	}
}

static enum typec_orientation wusb3801_unmap_orientation(unsigned int status)
{
	switch (status & WUSB3801_STAT_ORIENTATION) {
	case WUSB3801_STAT_ORIENTATION_NONE:
	case WUSB3801_STAT_ORIENTATION_BOTH:
	default:
		return TYPEC_ORIENTATION_NONE;
	case WUSB3801_STAT_ORIENTATION_CC1:
		return TYPEC_ORIENTATION_NORMAL;
	case WUSB3801_STAT_ORIENTATION_CC2:
		return TYPEC_ORIENTATION_REVERSE;
	}
}

static enum typec_pwr_opmode wusb3801_unmap_pwr_opmode(unsigned int status)
{
	switch (status & WUSB3801_STAT_CURRENT) {
	case WUSB3801_STAT_CURRENT_STANDBY:
	case WUSB3801_STAT_CURRENT_DEFAULT:
	default:
		return TYPEC_PWR_MODE_USB;
	case WUSB3801_STAT_CURRENT_1_5A:
		return TYPEC_PWR_MODE_1_5A;
	case WUSB3801_STAT_CURRENT_3_0A:
		return TYPEC_PWR_MODE_3_0A;
	}
}

static int wusb3801_try_role(struct typec_port *port, int role)
{
	struct wusb3801 *wusb3801 = typec_get_drvdata(port);

	return regmap_update_bits(wusb3801->regmap, WUSB3801_REG_CTRL0,
				  WUSB3801_CTRL0_TRY,
				  wusb3801_map_try_role(role));
}

static int wusb3801_port_type_set(struct typec_port *port,
				  enum typec_port_type type)
{
	struct wusb3801 *wusb3801 = typec_get_drvdata(port);
	int ret;

	ret = regmap_update_bits(wusb3801->regmap, WUSB3801_REG_CTRL0,
				 WUSB3801_CTRL0_ROLE,
				 wusb3801_map_port_type(type));
	if (ret)
		return ret;

	wusb3801->port_type = type;

	return 0;
}

static const struct typec_operations wusb3801_typec_ops = {
	.try_role	= wusb3801_try_role,
	.port_type_set	= wusb3801_port_type_set,
};

static int wusb3801_hw_init(struct wusb3801 *wusb3801)
{
	return regmap_write(wusb3801->regmap, WUSB3801_REG_CTRL0,
			    wusb3801_map_try_role(wusb3801->cap.prefer_role) |
			    wusb3801_map_pwr_opmode(wusb3801->pwr_opmode) |
			    wusb3801_map_port_type(wusb3801->port_type));
}

/*
 * Pre-0xa0 silicon does not latch the CC line in the status register. Use the
 * vendor test-mode sequence to tell CC1 from CC2: TEST00 bit 6 is set when the
 * cable is connected on CC2.
 */
static int wusb3801_read_cc_patch(struct wusb3801 *wusb3801)
{
	unsigned int val;
	int ret;

	ret = regmap_write(wusb3801->regmap, WUSB3801_REG_TEST02, 0x82);
	if (ret)
		return ret;

	msleep(100);

	ret = regmap_write(wusb3801->regmap, WUSB3801_REG_TEST09, 0xc0);
	if (ret)
		goto restore;

	msleep(100);

	ret = regmap_read(wusb3801->regmap, WUSB3801_REG_TEST00, &val);
	if (ret)
		goto restore;

	usleep_range(10000, 12000);

	regmap_write(wusb3801->regmap, WUSB3801_REG_TEST09, 0x00);
	usleep_range(10000, 12000);
	regmap_write(wusb3801->regmap, WUSB3801_REG_TEST02, 0x80);
	usleep_range(10000, 12000);
	regmap_write(wusb3801->regmap, WUSB3801_REG_TEST02, 0x00);

	return (val & WUSB3801_TEST00_CC_STATUS) ?
		WUSB3801_STAT_ORIENTATION_CC2 : WUSB3801_STAT_ORIENTATION_CC1;

restore:
	regmap_write(wusb3801->regmap, WUSB3801_REG_TEST09, 0x00);
	regmap_write(wusb3801->regmap, WUSB3801_REG_TEST02, 0x00);

	return ret;
}

static int wusb3801_ensure_otg_supply(struct wusb3801 *wusb3801)
{
	struct regulator *reg;

	if (wusb3801->otg_supply || !wusb3801->otg_supply_deferred)
		return 0;

	reg = devm_regulator_get_optional(wusb3801->dev, "otg-vbus");
	if (IS_ERR(reg)) {
		if (PTR_ERR(reg) == -ENODEV) {
			wusb3801->otg_supply_deferred = false;
			return 0;
		}
		return PTR_ERR(reg);
	}

	wusb3801->otg_supply = reg;
	wusb3801->otg_supply_deferred = false;

	return 0;
}

/*
 * The charger boost must be stable before the external VBUS switch is
 * closed, so enable the optional boost supply first and disable it last.
 */
static int wusb3801_vbus_enable(struct wusb3801 *wusb3801)
{
	struct device *dev = wusb3801->dev;
	int ret;

	if (wusb3801->vbus_on)
		return 0;

	ret = wusb3801_ensure_otg_supply(wusb3801);
	if (ret) {
		dev_warn(dev, "OTG boost supply unavailable: %d\n", ret);
		return ret;
	}

	if (wusb3801->otg_supply && !wusb3801->boost_enabled) {
		ret = regulator_enable(wusb3801->otg_supply);
		if (ret) {
			dev_warn(dev, "Failed to enable OTG boost: %d\n", ret);
			return ret;
		}
		wusb3801->boost_enabled = true;
	}

	if (wusb3801->vbus_supply && !wusb3801->switch_enabled) {
		ret = regulator_enable(wusb3801->vbus_supply);
		if (ret) {
			dev_warn(dev, "Failed to enable VBUS: %d\n", ret);
			if (wusb3801->boost_enabled) {
				int err = regulator_disable(wusb3801->otg_supply);

				if (err)
					dev_warn(dev, "Failed to disable OTG boost: %d\n", err);
				else
					wusb3801->boost_enabled = false;
			}
			return ret;
		}
		wusb3801->switch_enabled = true;
	}

	wusb3801->vbus_on = true;
	return 0;
}

static int wusb3801_vbus_disable(struct wusb3801 *wusb3801)
{
	int ret;

	if (wusb3801->switch_enabled) {
		ret = regulator_disable(wusb3801->vbus_supply);
		if (ret)
			return dev_err_probe(wusb3801->dev, ret, "failed to disable VBUS\n");
		wusb3801->switch_enabled = false;
	}
	wusb3801->vbus_on = false;
	if (wusb3801->boost_enabled) {
		ret = regulator_disable(wusb3801->otg_supply);
		if (ret)
			return dev_err_probe(wusb3801->dev, ret, "failed to disable OTG boost\n");
		wusb3801->boost_enabled = false;
	}

	return 0;
}

static enum power_supply_property wusb3801_psy_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_SCOPE,
};

static unsigned int wusb3801_current_max(unsigned int status)
{
	if ((status & WUSB3801_STAT_PARTNER) != WUSB3801_STAT_PARTNER_SRC)
		return 0;

	switch (status & WUSB3801_STAT_CURRENT) {
	case WUSB3801_STAT_CURRENT_DEFAULT:
		return 500000;
	case WUSB3801_STAT_CURRENT_1_5A:
		return 1500000;
	case WUSB3801_STAT_CURRENT_3_0A:
		return 3000000;
	default:
		return 0;
	}
}

static void wusb3801_publish_sink_budget(struct wusb3801 *wusb3801,
					 bool online, unsigned int current_max)
{
	lockdep_assert_held(&wusb3801->lock);

	if (wusb3801->psy_online == online &&
	    wusb3801->current_max == current_max)
		return;

	WRITE_ONCE(wusb3801->current_max, current_max);
	WRITE_ONCE(wusb3801->psy_online, online);
	if (wusb3801->psy)
		power_supply_changed(wusb3801->psy);
}

static int wusb3801_psy_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct wusb3801 *wusb3801 = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = READ_ONCE(wusb3801->psy_online);
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = POWER_SUPPLY_USB_TYPE_C;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = READ_ONCE(wusb3801->current_max);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = READ_ONCE(wusb3801->psy_online) ? 5000000 : 0;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int wusb3801_hw_update(struct wusb3801 *wusb3801)
{
	struct typec_port *port = wusb3801->port;
	struct device *dev = wusb3801->dev;
	unsigned int partner_type, status;
	unsigned int current_max;
	bool online, manage_role = !READ_ONCE(hold_role);
	int ret;

	ret = regmap_read(wusb3801->regmap, WUSB3801_REG_STAT, &status);
	if (ret) {
		dev_warn(dev, "Failed to read port status: %d\n", ret);
		return ret;
	}
	dev_dbg(dev, "status = 0x%02x\n", status);

	partner_type = status & WUSB3801_STAT_PARTNER;
	wusb3801->observed_partner_type = partner_type;
	online = partner_type == WUSB3801_STAT_PARTNER_SRC;
	current_max = wusb3801_current_max(status);

	/* A failed role change must not leave the charger a stale budget. */
	if (wusb3801->psy_online &&
	    (!online || current_max < wusb3801->current_max))
		wusb3801_publish_sink_budget(wusb3801, online, current_max);

	if (partner_type == WUSB3801_STAT_PARTNER_STANDBY) {
		wusb3801->patched_orientation = WUSB3801_STAT_ORIENTATION_NONE;
	} else if ((status & WUSB3801_STAT_ORIENTATION) ==
		   WUSB3801_STAT_ORIENTATION_NONE &&
		   wusb3801->vendor_sub_id != WUSB3801_TEST01_VENDOR_SUB_ID) {
		if (wusb3801->patched_orientation ==
		    WUSB3801_STAT_ORIENTATION_NONE) {
			unsigned int dummy, new_status;
			int orientation = wusb3801_read_cc_patch(wusb3801);

			if (orientation > 0) {
				/* A real CC change can coincide with the test-mode IRQ. */
				ret = regmap_read(wusb3801->regmap,
						  WUSB3801_REG_INT, &dummy);
				if (ret)
					return ret;
				ret = regmap_read(wusb3801->regmap,
						  WUSB3801_REG_STAT, &new_status);
				if (ret)
					return ret;
				if (new_status != status)
					return -EAGAIN;
				wusb3801->patched_orientation = orientation;
			}
		}

		status |= wusb3801->patched_orientation;
	}

	if (manage_role && partner_type == WUSB3801_STAT_PARTNER_SNK) {
		ret = wusb3801_vbus_enable(wusb3801);
		if (ret)
			return ret;
	} else if (manage_role) {
		ret = wusb3801_vbus_disable(wusb3801);
		if (ret)
			return ret;
	}

	if (partner_type != wusb3801->partner_type ||
	    (wusb3801->role_sw && manage_role && !wusb3801->role_valid)) {
		struct typec_partner_desc desc = {};
		enum typec_data_role data_role;
		enum typec_role pwr_role = wusb3801_get_default_role(wusb3801);
		enum usb_role role = USB_ROLE_DEVICE;

		switch (partner_type) {
		case WUSB3801_STAT_PARTNER_STANDBY:
			break;
		case WUSB3801_STAT_PARTNER_SNK:
			pwr_role = TYPEC_SOURCE;
			role = USB_ROLE_HOST;
			break;
		case WUSB3801_STAT_PARTNER_SRC:
			pwr_role = TYPEC_SINK;
			break;
		case WUSB3801_STAT_PARTNER_AUDIO:
			desc.accessory = TYPEC_ACCESSORY_AUDIO;
			break;
		case WUSB3801_STAT_PARTNER_DEBUG:
			desc.accessory = TYPEC_ACCESSORY_DEBUG;
			break;
		}

		if (wusb3801->role_sw && manage_role &&
		    (!wusb3801->role_valid || role != wusb3801->applied_role)) {
			ret = usb_role_switch_set_role(wusb3801->role_sw, role);
			if (ret) {
				dev_warn(dev, "Failed to set %s role: %d\n",
					 usb_role_string(role), ret);
				wusb3801->role_valid = false;
				if (role == USB_ROLE_HOST)
					wusb3801_vbus_disable(wusb3801);
				return ret;
			}
			wusb3801->applied_role = role;
			wusb3801->role_valid = true;
		}

		if (wusb3801->partner) {
			typec_unregister_partner(wusb3801->partner);
			wusb3801->partner = NULL;
		}

		if (partner_type != WUSB3801_STAT_PARTNER_STANDBY) {
			wusb3801->partner = typec_register_partner(port, &desc);
			if (IS_ERR(wusb3801->partner)) {
				ret = PTR_ERR(wusb3801->partner);
				dev_err(dev, "Failed to register partner: %ld\n",
					PTR_ERR(wusb3801->partner));
				wusb3801->partner = NULL;
				wusb3801->partner_type = ~0U;
				return ret;
			}
		}
		data_role = pwr_role == TYPEC_SOURCE ? TYPEC_HOST : TYPEC_DEVICE;
		typec_set_data_role(port, data_role);
		typec_set_pwr_role(port, pwr_role);
		typec_set_vconn_role(port, pwr_role);
	}

	typec_set_pwr_opmode(wusb3801->port,
			     partner_type == WUSB3801_STAT_PARTNER_SRC
				? wusb3801_unmap_pwr_opmode(status)
				: wusb3801->pwr_opmode);
	typec_set_orientation(wusb3801->port,
			      wusb3801_unmap_orientation(status));

	wusb3801_publish_sink_budget(wusb3801, online, current_max);

	wusb3801->partner_type = partner_type;
	return 0;
}

static int wusb3801_sync_status(struct wusb3801 *wusb3801)
{
	unsigned int dummy;
	int ack_err, ret;

	lockdep_assert_held(&wusb3801->lock);

	/* Acknowledge the latched IRQ before sampling the current state. */
	ack_err = regmap_read(wusb3801->regmap, WUSB3801_REG_INT, &dummy);
	ret = wusb3801_hw_update(wusb3801);

	return ret ? ret : ack_err;
}

static void wusb3801_retry_work(struct work_struct *work)
{
	struct wusb3801 *wusb3801 = container_of(to_delayed_work(work),
						 struct wusb3801, retry_work);
	int ret;

	mutex_lock(&wusb3801->lock);
	ret = wusb3801_sync_status(wusb3801);
	if (ret && ++wusb3801->retries < WUSB3801_MAX_RETRIES)
		queue_delayed_work(system_dfl_wq, &wusb3801->retry_work,
				   msecs_to_jiffies(WUSB3801_RETRY_DELAY_MS));
	mutex_unlock(&wusb3801->lock);
}

static irqreturn_t wusb3801_irq(int irq, void *data)
{
	struct wusb3801 *wusb3801 = data;

	mutex_lock(&wusb3801->lock);
	wusb3801->retries = 0;
	if (wusb3801_sync_status(wusb3801) != 0)
		mod_delayed_work(system_dfl_wq, &wusb3801->retry_work,
				 msecs_to_jiffies(WUSB3801_RETRY_DELAY_MS));
	mutex_unlock(&wusb3801->lock);

	return IRQ_HANDLED;
}

static const struct regmap_config config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= WUSB3801_REG_TEST12,
};

static void wusb3801_put_role_switch(void *data)
{
	usb_role_switch_put(data);
}

static int wusb3801_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct fwnode_handle *connector;
	struct wusb3801 *wusb3801;
	struct power_supply_config psy_cfg = { };
	const char *cap_str, *psy_name;
	unsigned int test01;
	int ret;

	wusb3801 = devm_kzalloc_obj(dev, *wusb3801);
	if (!wusb3801)
		return -ENOMEM;

	i2c_set_clientdata(client, wusb3801);

	wusb3801->dev = dev;
	mutex_init(&wusb3801->lock);
	INIT_DELAYED_WORK(&wusb3801->retry_work, wusb3801_retry_work);

	wusb3801->regmap = devm_regmap_init_i2c(client, &config);
	if (IS_ERR(wusb3801->regmap))
		return PTR_ERR(wusb3801->regmap);

	connector = device_get_named_child_node(dev, "connector");
	if (!connector) {
		return -ENODEV;
	}

	/*
	 * The standard connector binding puts vbus-supply on the connector
	 * child. Keep accepting it on the controller node for older firmware.
	 */
	wusb3801->vbus_supply = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(wusb3801->vbus_supply) &&
	    PTR_ERR(wusb3801->vbus_supply) == -ENODEV) {
		struct device_node *connector_np = to_of_node(connector);

		if (connector_np)
			wusb3801->vbus_supply =
				devm_of_regulator_get_optional(dev, connector_np,
							       "vbus");
	}
	if (IS_ERR(wusb3801->vbus_supply)) {
		if (PTR_ERR(wusb3801->vbus_supply) == -ENODEV) {
			wusb3801->vbus_supply = NULL;
		} else {
			ret = PTR_ERR(wusb3801->vbus_supply);
			dev_err_probe(dev, ret, "Failed to get vbus supply\n");
			goto err_put_connector;
		}
	}

	/*
	 * The charger's OTG boost is a separate supply when the board models
	 * the external VBUS switch as a fixed regulator. Keep it optional so
	 * boards without a boost converter continue to work.
	 */
	wusb3801->otg_supply = devm_regulator_get_optional(dev, "otg-vbus");
	if (IS_ERR(wusb3801->otg_supply)) {
		ret = PTR_ERR(wusb3801->otg_supply);
		if (ret == -ENODEV) {
			wusb3801->otg_supply = NULL;
		} else if (ret == -EPROBE_DEFER) {
			/*
			 * The charger providing otg-vbus-supply may consume
			 * this port's power-supplies phandle, so resolving the
			 * OTG-only boost during probe would deadlock both
			 * drivers. Resolve it lazily when host VBUS is enabled.
			 */
			wusb3801->otg_supply = NULL;
			wusb3801->otg_supply_deferred = true;
		} else {
			dev_err_probe(dev, ret,
				      "Failed to get OTG boost supply\n");
			goto err_put_connector;
		}
	}

	ret = typec_get_fw_cap(&wusb3801->cap, connector);
	if (ret)
		goto err_put_connector;
	wusb3801->port_type = wusb3801->cap.type;

	ret = fwnode_property_read_string(connector, "typec-power-opmode", &cap_str);
	if (ret)
		goto err_put_connector;

	ret = typec_find_pwr_opmode(cap_str);
	if (ret < 0 || ret == TYPEC_PWR_MODE_PD)
		goto err_put_connector;
	wusb3801->pwr_opmode = ret;

	/*
	 * The connector graph may link to a USB controller role switch. The
	 * switch is optional: controllers that do not provide one keep their
	 * existing behaviour.
	 */
	wusb3801->role_sw = fwnode_usb_role_switch_get(connector);
	if (IS_ERR(wusb3801->role_sw)) {
		ret = PTR_ERR(wusb3801->role_sw);
		if (ret == -EPROBE_DEFER)
			goto err_put_connector;
		if (ret != -ENODEV)
			dev_warn(dev, "Failed to get USB role switch: %d\n",
				 ret);
		wusb3801->role_sw = NULL;
	}
	/* Older board descriptions place the role-switch graph on the device. */
	if (!wusb3801->role_sw) {
		wusb3801->role_sw = usb_role_switch_get(dev);
		if (IS_ERR(wusb3801->role_sw)) {
			ret = PTR_ERR(wusb3801->role_sw);
			wusb3801->role_sw = NULL;
			if (ret != -ENODEV)
				goto err_put_connector;
		}
	}
	if (wusb3801->role_sw) {
		ret = devm_add_action_or_reset(dev, wusb3801_put_role_switch,
					       wusb3801->role_sw);
		if (ret)
			goto err_put_connector;
	}

	/* Initialize the hardware with the devicetree settings. */
	ret = wusb3801_hw_init(wusb3801);
	if (ret)
		goto err_put_connector;

	/*
	 * Pre-0xa0 silicon does not report the CC orientation in the status
	 * register and needs the vendor test-mode sequence instead. Remember
	 * the vendor sub-ID so the quirk is only used where it is required.
	 */
	ret = regmap_read(wusb3801->regmap, WUSB3801_REG_TEST01, &test01);
	if (ret)
		wusb3801->vendor_sub_id = WUSB3801_TEST01_VENDOR_SUB_ID;
	else
		wusb3801->vendor_sub_id = test01 & WUSB3801_TEST01_VENDOR_SUB_ID;

	wusb3801->cap.revision		= USB_TYPEC_REV_1_2;
	wusb3801->cap.accessory[0]	= TYPEC_ACCESSORY_AUDIO;
	wusb3801->cap.accessory[1]	= TYPEC_ACCESSORY_DEBUG;
	wusb3801->cap.orientation_aware	= true;
	wusb3801->cap.driver_data	= wusb3801;
	wusb3801->cap.ops		= &wusb3801_typec_ops;

	wusb3801->port = typec_register_port(dev, &wusb3801->cap);
	if (IS_ERR(wusb3801->port)) {
		ret = PTR_ERR(wusb3801->port);
		goto err_put_connector;
	}

	/*
	 * Initialize the port attributes and the USB controller role from the
	 * hardware state. Force the first update so the controller gets the
	 * unattached default role too, not just later attach events.
	 */
	wusb3801->partner_type = ~0U;

	psy_name = devm_kasprintf(dev, GFP_KERNEL,
				  "wusb3801-source-psy-%s", dev_name(dev));
	if (!psy_name) {
		ret = -ENOMEM;
		goto err_unregister_port;
	}

	wusb3801->psy_desc.name = psy_name;
	wusb3801->psy_desc.type = POWER_SUPPLY_TYPE_USB;
	wusb3801->psy_desc.usb_types = BIT(POWER_SUPPLY_USB_TYPE_C);
	wusb3801->psy_desc.properties = wusb3801_psy_props;
	wusb3801->psy_desc.num_properties = ARRAY_SIZE(wusb3801_psy_props);
	wusb3801->psy_desc.get_property = wusb3801_psy_get_property;

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = wusb3801;

	wusb3801->psy = devm_power_supply_register(dev, &wusb3801->psy_desc,
						   &psy_cfg);
	if (IS_ERR(wusb3801->psy)) {
		ret = PTR_ERR(wusb3801->psy);
		wusb3801->psy = NULL;
		goto err_unregister_port;
	}

	/* Don't leave an IRQ-active port outside the policy setter's list. */
	mutex_lock(&wusb3801_role_list_lock);
	ret = request_threaded_irq(client->irq, NULL, wusb3801_irq,
				   IRQF_ONESHOT, dev_name(dev), wusb3801);
	if (!ret)
		list_add(&wusb3801->role_list, &wusb3801_role_list);
	mutex_unlock(&wusb3801_role_list_lock);
	if (ret)
		goto err_unregister_port;

	/* Resynchronize after IRQ registration so no probe-time edge is lost. */
	mutex_lock(&wusb3801->lock);
	if (wusb3801_sync_status(wusb3801))
		mod_delayed_work(system_dfl_wq, &wusb3801->retry_work,
				 msecs_to_jiffies(WUSB3801_RETRY_DELAY_MS));
	mutex_unlock(&wusb3801->lock);

	fwnode_handle_put(connector);

	return 0;

err_unregister_port:
	if (wusb3801->role_sw && !READ_ONCE(hold_role))
		usb_role_switch_set_role(wusb3801->role_sw, USB_ROLE_NONE);
	if (wusb3801->partner)
		typec_unregister_partner(wusb3801->partner);
	wusb3801_vbus_disable(wusb3801);
	typec_unregister_port(wusb3801->port);
err_put_connector:
	fwnode_handle_put(connector);

	return ret;
}

static void wusb3801_remove(struct i2c_client *client)
{
	struct wusb3801 *wusb3801 = i2c_get_clientdata(client);

	mutex_lock(&wusb3801_role_list_lock);
	list_del(&wusb3801->role_list);
	mutex_unlock(&wusb3801_role_list_lock);
	free_irq(client->irq, wusb3801);
	cancel_delayed_work_sync(&wusb3801->retry_work);
	if (wusb3801->role_sw && !READ_ONCE(hold_role)) {
		int ret = usb_role_switch_set_role(wusb3801->role_sw, USB_ROLE_NONE);

		if (ret)
			dev_warn(wusb3801->dev, "Failed to clear USB role: %d\n", ret);
	}

	if (wusb3801->partner)
		typec_unregister_partner(wusb3801->partner);
	typec_unregister_port(wusb3801->port);

	wusb3801_vbus_disable(wusb3801);
}

static const struct of_device_id wusb3801_of_match[] = {
	{ .compatible = "willsemi,wusb3801" },
	{}
};
MODULE_DEVICE_TABLE(of, wusb3801_of_match);

static struct i2c_driver wusb3801_driver = {
	.probe		= wusb3801_probe,
	.remove		= wusb3801_remove,
	.driver		= {
		.name		= "wusb3801",
		.of_match_table	= wusb3801_of_match,
	},
};

module_i2c_driver(wusb3801_driver);

MODULE_AUTHOR("Samuel Holland <samuel@sholland.org>");
MODULE_DESCRIPTION("Willsemi WUSB3801 Type-C port controller driver");
MODULE_LICENSE("GPL");
