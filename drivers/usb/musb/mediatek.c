// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2019 MediaTek Inc.
 *
 * Author:
 *  Min Guo <min.guo@mediatek.com>
 *  Yonglong Wu <yonglong.wu@mediatek.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/usb/role.h>
#include <linux/usb/usb_phy_generic.h>
#include <linux/workqueue.h>
#include "musb_core.h"
#include "musb_dma.h"

#define USB_L1INTS		0x00a0
#define USB_L1INTM		0x00a4
#define MTK_MUSB_TXFUNCADDR	0x0480

/* MediaTek controller toggle enable and status reg */
#define MUSB_RXTOG		0x80
#define MUSB_RXTOGEN		0x82
#define MUSB_TXTOG		0x84
#define MUSB_TXTOGEN		0x86
#define MTK_TOGGLE_EN		GENMASK(15, 0)

#define TX_INT_STATUS		BIT(0)
#define RX_INT_STATUS		BIT(1)
#define USBCOM_INT_STATUS	BIT(2)
#define DMA_INT_STATUS		BIT(3)

#define DMA_INTR_STATUS_MSK	GENMASK(7, 0)
#define DMA_INTR_UNMASK_SET_MSK	GENMASK(31, 24)

#define MTK_MUSB_CLKS_NUM	3

#if IS_ENABLED(CONFIG_USB_MUSB_MEDIATEK_POWER_SUPPLY)
struct mtk_musb_power {
	/* Protects the budget state and the power-supply notifications. */
	spinlock_t lock;
	struct power_supply *psy;
	struct power_supply_desc desc;
	unsigned int current_ma;
	u64 sequence;
	bool peripheral;
	bool stopped;
};

static const enum power_supply_property mtk_musb_power_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_SCOPE,
};

static int mtk_musb_power_get(struct power_supply *psy,
			      enum power_supply_property property,
			      union power_supply_propval *val)
{
	struct mtk_musb_power *power = power_supply_get_drvdata(psy);
	unsigned long flags;
	unsigned int ma;

	spin_lock_irqsave(&power->lock, flags);
	ma = power->peripheral && !power->stopped ? power->current_ma : 0;
	spin_unlock_irqrestore(&power->lock, flags);

	switch (property) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!ma;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = ma * 1000;
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		/* A gadget constraint, not proof that the system has external power. */
		val->intval = POWER_SUPPLY_SCOPE_DEVICE;
		return 0;
	default:
		return -EINVAL;
	}
}

/* Called from gadget callbacks, including with the controller spinlock held. */
static int mtk_musb_power_begin(struct mtk_musb_power *power, unsigned int ma,
				u64 *sequence)
{
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&power->lock, flags);
	if (power->stopped) {
		ret = -ESHUTDOWN;
		goto unlock;
	}
	*sequence = ++power->sequence;
	if (ma > 500) {
		/* This is a USB 2 controller. Invalid requests withdraw its budget. */
		ma = 0;
		ret = -ERANGE;
	}
	if (!power->peripheral && ma) {
		ma = 0;
		ret = -ENOTCONN;
	}
	/* Reductions cannot wait for a potentially older PHY callback. */
	if (ma < power->current_ma) {
		power->current_ma = ma;
		power_supply_changed(power->psy);
	}
unlock:
	spin_unlock_irqrestore(&power->lock, flags);
	return ret;
}

static int mtk_musb_power_complete(struct mtk_musb_power *power, unsigned int ma,
				   u64 sequence, int result)
{
	unsigned long flags;
	int ret = result;

	spin_lock_irqsave(&power->lock, flags);
	if (power->stopped) {
		ret = -ESHUTDOWN;
		goto unlock;
	}
	if (sequence != power->sequence) {
		ret = -ECANCELED;
		goto unlock;
	}
	if (result)
		ma = 0;
	if (power->current_ma != ma) {
		power->current_ma = ma;
		/* Core defers notifications; it never invokes consumers here. */
		power_supply_changed(power->psy);
	}
unlock:
	spin_unlock_irqrestore(&power->lock, flags);
	return ret;
}

static void mtk_musb_power_role(struct mtk_musb_power *power, enum usb_role role)
{
	unsigned long flags;
	bool peripheral = role == USB_ROLE_DEVICE;

	spin_lock_irqsave(&power->lock, flags);
	if (!power->stopped && power->peripheral != peripheral) {
		power->peripheral = peripheral;
		power->sequence++;
		/* Each peripheral session needs a fresh gadget request. */
		power->current_ma = 0;
		power_supply_changed(power->psy);
	}
	spin_unlock_irqrestore(&power->lock, flags);
}

static void mtk_musb_power_stop(void *data)
{
	struct mtk_musb_power *power = data;
	unsigned long flags;

	spin_lock_irqsave(&power->lock, flags);
	if (!power->stopped) {
		power->stopped = true;
		power->sequence++;
		power->current_ma = 0;
		power_supply_changed(power->psy);
	}
	spin_unlock_irqrestore(&power->lock, flags);
}

static int mtk_musb_power_init(struct device *dev, struct mtk_musb_power *power)
{
	struct power_supply_config config = {
		.drv_data = power,
		.fwnode = dev_fwnode(dev),
	};

	spin_lock_init(&power->lock);
	power->desc.name = devm_kasprintf(dev, GFP_KERNEL, "%s-gadget", dev_name(dev));
	if (!power->desc.name)
		return -ENOMEM;
	/*
	 * A current budget, not a power source: without VBUS sensing an unplug reads as
	 * bus suspend, so a USB type would keep Android reporting USB power.
	 */
	power->desc.type = POWER_SUPPLY_TYPE_UNKNOWN;
	power->desc.properties = mtk_musb_power_properties;
	power->desc.num_properties = ARRAY_SIZE(mtk_musb_power_properties);
	power->desc.get_property = mtk_musb_power_get;
	power->psy = devm_power_supply_register(dev, &power->desc, &config);
	if (IS_ERR(power->psy))
		return PTR_ERR(power->psy);

	/* Stop producers before devres unregisters and drains the supply. */
	return devm_add_action_or_reset(dev, mtk_musb_power_stop, power);
}
#else
struct mtk_musb_power { };

static int mtk_musb_power_init(struct device *dev, struct mtk_musb_power *power)
{
	return 0;
}

static int mtk_musb_power_begin(struct mtk_musb_power *power, unsigned int ma,
				u64 *sequence)
{
	return 0;
}

static int mtk_musb_power_complete(struct mtk_musb_power *power, unsigned int ma,
				   u64 sequence, int result)
{
	return result;
}

static void mtk_musb_power_role(struct mtk_musb_power *power, enum usb_role role) { }
static void mtk_musb_power_stop(void *data) { }
#endif

struct mtk_glue {
	struct device *dev;
	struct musb *musb;
	struct platform_device *musb_pdev;
	struct platform_device *usb_phy;
	struct phy *phy;
	struct usb_phy *xceiv;
	enum phy_mode phy_mode;
	struct clk_bulk_data clks[MTK_MUSB_CLKS_NUM];
	enum usb_role role;
	enum usb_role switch_role;
	bool has_switch_role;
	struct usb_role_switch *role_sw;
	bool initial_otg;
	struct musb_platform_ops ops;
	struct mtk_musb_power power;
	/* Serializes USB role transitions across role-switch and sysfs work. */
	struct mutex role_lock;
	/* Protects pending sysfs role-switch work scheduling. */
	spinlock_t role_work_lock;
	struct work_struct role_work;
	enum usb_role pending_role;
	bool role_work_pending;
	bool role_work_stopped;
	bool role_teardown;
	bool parent_removing;
	bool child_nb_registered;
	struct notifier_block child_nb;
	bool phy_initialized;
	bool phy_powered;
	bool phy_mode_valid;
};

static int mtk_musb_phy_init(struct mtk_glue *glue)
{
	int ret;

	if (glue->phy_initialized)
		return 0;

	ret = phy_init(glue->phy);
	if (!ret)
		glue->phy_initialized = true;
	return ret;
}

static int mtk_musb_phy_exit(struct mtk_glue *glue)
{
	int ret;

	if (!glue->phy_initialized)
		return 0;

	if (glue->phy_powered) {
		dev_warn(glue->dev, "skipping PHY exit while still powered\n");
		return -EBUSY;
	}

	ret = phy_exit(glue->phy);
	if (ret) {
		dev_warn(glue->dev, "failed to exit PHY: %d\n", ret);
		return ret;
	}

	glue->phy_initialized = false;
	glue->phy_mode_valid = false;
	return 0;
}

static int mtk_musb_phy_power_on(struct mtk_glue *glue)
{
	bool did_init = !glue->phy_initialized;
	int ret;

	if (glue->phy_powered)
		return 0;

	ret = mtk_musb_phy_init(glue);
	if (ret)
		return ret;

	ret = phy_power_on(glue->phy);
	if (ret) {
		if (did_init)
			mtk_musb_phy_exit(glue);
		return ret;
	}

	glue->phy_powered = true;
	return 0;
}

static int mtk_musb_phy_power_off(struct mtk_glue *glue)
{
	int ret;

	if (!glue->phy_powered)
		return 0;

	ret = phy_power_off(glue->phy);
	if (ret) {
		dev_warn(glue->dev, "failed to power off PHY: %d\n", ret);
		return ret;
	}

	glue->phy_powered = false;
	return 0;
}

static int mtk_musb_phy_set_mode(struct mtk_glue *glue, enum phy_mode mode)
{
	int ret;

	ret = phy_set_mode(glue->phy, mode);
	glue->phy_mode_valid = !ret;
	return ret;
}

static int mtk_musb_clks_get(struct mtk_glue *glue)
{
	struct device *dev = glue->dev;

	glue->clks[0].id = "main";
	glue->clks[1].id = "mcu";
	glue->clks[2].id = "univpll";

	return devm_clk_bulk_get(dev, MTK_MUSB_CLKS_NUM, glue->clks);
}

#define MTK_TPHY_SUBMODE_VBUS_LOW	BIT(0)	/* must match drivers/phy/mediatek/phy-mtk-tphy.c */

static void mtk_musb_clear_power_bits(struct musb *musb, u8 mask)
{
	u8 power = musb_readb(musb->mregs, MUSB_POWER);

	if (power & mask)
		musb_writeb(musb->mregs, MUSB_POWER, power & ~mask);
}

static void mtk_musb_teardown_role(struct mtk_glue *glue)
{
	struct musb *musb = glue->musb;
	unsigned long flags;

	spin_lock_irqsave(&musb->lock, flags);

	mtk_musb_clear_power_bits(musb, MUSB_POWER_SOFTCONN | MUSB_POWER_RESET);

	if (glue->role == USB_ROLE_HOST) {
		musb->is_active = 0;
		if (musb->hcd) {
			musb_host_resume_root_hub(musb);
			musb_root_disconnect(musb);
		}
		musb_set_state(musb, OTG_STATE_B_IDLE);
		MUSB_DEV_MODE(musb);
	} else if (glue->role == USB_ROLE_DEVICE) {
		if (musb->gadget_driver && musb->is_active)
			musb_g_disconnect(musb);
		musb->is_active = 0;
		musb_set_state(musb, OTG_STATE_B_IDLE);
		MUSB_DEV_MODE(musb);
	}

	musb_stop(musb);
	musb_writeb(musb->mregs, MUSB_FADDR, 0);

	spin_unlock_irqrestore(&musb->lock, flags);
}

static int mtk_musb_host_session_start(struct mtk_glue *glue)
{
	struct musb *musb = glue->musb;
	unsigned long flags;
	int try, ret;
	u8 devctl;

	for (try = 0; try < 3; try++) {
		spin_lock_irqsave(&musb->lock, flags);
		musb_writeb(musb->mregs, MUSB_DEVCTL, 0);
		mtk_musb_clear_power_bits(musb, MUSB_POWER_SOFTCONN | MUSB_POWER_RESET);
		musb_writeb(musb->mregs, MUSB_FADDR, 0);
		spin_unlock_irqrestore(&musb->lock, flags);

		/*
		 * Force ID low while presenting session-end (VBUS low) so the controller
		 * samples A-device host mode on a clean VBUS-valid rising edge.
		 */
		ret = phy_set_mode_ext(glue->phy, PHY_MODE_USB_HOST, MTK_TPHY_SUBMODE_VBUS_LOW);
		if (ret)
			return ret;
		usleep_range(10000, 12000);

		spin_lock_irqsave(&musb->lock, flags);
		musb_set_state(musb, OTG_STATE_A_WAIT_VRISE);
		MUSB_HST_MODE(musb);
		musb_start(musb);
		spin_unlock_irqrestore(&musb->lock, flags);
		usleep_range(5000, 6000);

		ret = mtk_musb_phy_set_mode(glue, PHY_MODE_USB_HOST);
		if (ret)
			return ret;
		msleep(20);

		spin_lock_irqsave(&musb->lock, flags);
		devctl = readb(musb->mregs + MUSB_DEVCTL);
		spin_unlock_irqrestore(&musb->lock, flags);
		dev_dbg(glue->dev, "host start try=%d: DEVCTL=%02x state=%s\n",
			try, devctl, musb_otg_state_string(musb));
		if (!(devctl & MUSB_DEVCTL_BDEVICE))
			return 0;
	}
	return -ETIMEDOUT;
}

static int mtk_musb_device_session_start(struct mtk_glue *glue)
{
	struct musb *musb = glue->musb;
	unsigned long flags;
	int ret;
	u8 power;

	spin_lock_irqsave(&musb->lock, flags);
	musb_writeb(musb->mregs, MUSB_DEVCTL, 0);
	mtk_musb_clear_power_bits(musb, MUSB_POWER_SOFTCONN | MUSB_POWER_RESET);
	musb_writeb(musb->mregs, MUSB_FADDR, 0);
	spin_unlock_irqrestore(&musb->lock, flags);

	/*
	 * Force ID high with VBUS low first, then assert VBUS-valid so MUSB leaves any
	 * stale host/idle state cleanly before restarting peripheral interrupts and D+ pull-up.
	 */
	ret = phy_set_mode_ext(glue->phy, PHY_MODE_USB_DEVICE,
			       MTK_TPHY_SUBMODE_VBUS_LOW);
	if (ret) {
		glue->phy_mode_valid = false;
		return ret;
	}
	usleep_range(10000, 12000);

	spin_lock_irqsave(&musb->lock, flags);
	musb_set_state(musb, OTG_STATE_B_IDLE);
	MUSB_DEV_MODE(musb);
	spin_unlock_irqrestore(&musb->lock, flags);

	ret = mtk_musb_phy_set_mode(glue, PHY_MODE_USB_DEVICE);
	if (ret)
		return ret;
	usleep_range(5000, 10000);

	spin_lock_irqsave(&musb->lock, flags);
	if (musb->gadget_driver) {
		musb_start(musb);
		if (musb->softconnect) {
			power = musb_readb(musb->mregs, MUSB_POWER);
			musb_writeb(musb->mregs, MUSB_POWER, power | MUSB_POWER_SOFTCONN);
		}
	}
	spin_unlock_irqrestore(&musb->lock, flags);
	return 0;
}

static int mtk_otg_switch_set(struct mtk_glue *glue, enum usb_role role)
{
	unsigned long flags;
	int ret;

	if (glue->role_teardown || !glue->musb)
		return -ENODEV;

	if (role == glue->role &&
	    (role == USB_ROLE_NONE ? !glue->phy_powered :
	     (glue->phy_initialized && glue->phy_powered &&
	      glue->phy_mode_valid)))
		return 0;

	mtk_musb_power_role(&glue->power, USB_ROLE_NONE);
	switch (role) {
	case USB_ROLE_HOST:
		ret = mtk_musb_phy_power_on(glue);
		if (ret)
			return ret;

		if (glue->role != USB_ROLE_NONE) {
			mtk_musb_teardown_role(glue);
			glue->role = USB_ROLE_NONE;
		}

		ret = mtk_musb_host_session_start(glue);
		if (ret) {
			spin_lock_irqsave(&glue->musb->lock, flags);
			musb_stop(glue->musb);
			glue->musb->is_active = 0;
			musb_set_state(glue->musb, OTG_STATE_B_IDLE);
			MUSB_DEV_MODE(glue->musb);
			spin_unlock_irqrestore(&glue->musb->lock, flags);
			phy_set_mode_ext(glue->phy, PHY_MODE_USB_OTG,
					 MTK_TPHY_SUBMODE_VBUS_LOW);
			glue->phy_mode_valid = false;
			mtk_musb_phy_power_off(glue);
			glue->phy_mode = PHY_MODE_USB_OTG;
			return ret;
		}
		glue->phy_mode = PHY_MODE_USB_HOST;
		glue->role = USB_ROLE_HOST;
		break;
	case USB_ROLE_DEVICE:
		ret = mtk_musb_phy_power_on(glue);
		if (ret)
			return ret;

		if (glue->role != USB_ROLE_NONE) {
			mtk_musb_teardown_role(glue);
			glue->role = USB_ROLE_NONE;
		}

		ret = mtk_musb_device_session_start(glue);
		if (ret) {
			phy_set_mode_ext(glue->phy, PHY_MODE_USB_OTG,
					 MTK_TPHY_SUBMODE_VBUS_LOW);
			glue->phy_mode_valid = false;
			mtk_musb_phy_power_off(glue);
			glue->phy_mode = PHY_MODE_USB_OTG;
			return ret;
		}
		glue->phy_mode = PHY_MODE_USB_DEVICE;
		glue->role = USB_ROLE_DEVICE;
		break;
	case USB_ROLE_NONE:
		if (glue->role != USB_ROLE_NONE) {
			ret = mtk_musb_phy_power_on(glue);
			if (ret)
				return ret;
			mtk_musb_teardown_role(glue);
		}
		phy_set_mode_ext(glue->phy, PHY_MODE_USB_OTG,
				 MTK_TPHY_SUBMODE_VBUS_LOW);
		glue->phy_mode_valid = false;
		ret = mtk_musb_phy_power_off(glue);
		glue->phy_mode = PHY_MODE_USB_OTG;
		glue->role = USB_ROLE_NONE;
		if (ret)
			return ret;
		break;
	default:
		dev_err(glue->dev, "Invalid State\n");
		return -EINVAL;
	}

	mtk_musb_power_role(&glue->power, role);
	return 0;
}

static void mtk_musb_role_work(struct work_struct *work)
{
	struct mtk_glue *glue = container_of(work, struct mtk_glue, role_work);
	unsigned long flags;
	enum usb_role role;
	bool pending;

	mutex_lock(&glue->role_lock);
	spin_lock_irqsave(&glue->role_work_lock, flags);
	pending = glue->role_work_pending && !glue->role_work_stopped;
	role = glue->pending_role;
	glue->role_work_pending = false;
	spin_unlock_irqrestore(&glue->role_work_lock, flags);

	if (pending)
		mtk_otg_switch_set(glue, role);
	mutex_unlock(&glue->role_lock);
}

static int musb_usb_role_sx_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct mtk_glue *glue = usb_role_switch_get_drvdata(sw);
	unsigned long flags;
	int ret;

	mutex_lock(&glue->role_lock);
	spin_lock_irqsave(&glue->role_work_lock, flags);
	glue->role_work_pending = false;
	spin_unlock_irqrestore(&glue->role_work_lock, flags);
	ret = mtk_otg_switch_set(glue, role);
	if (!ret) {
		glue->switch_role = role;
		glue->has_switch_role = true;
	} else {
		/*
		 * A failed role transition invalidates the consumer's cached
		 * role (and may have turned VBUS off), so do not replay a
		 * stale role if the child controller rebinds later.
		 */
		glue->has_switch_role = false;
		glue->switch_role = USB_ROLE_NONE;
	}
	mutex_unlock(&glue->role_lock);
	return ret;
}

static enum usb_role musb_usb_role_sx_get(struct usb_role_switch *sw)
{
	struct mtk_glue *glue = usb_role_switch_get_drvdata(sw);

	return glue->role;
}

static struct usb_role_switch *mtk_otg_switch_register(struct mtk_glue *glue)
{
	struct usb_role_switch_desc role_sx_desc = { 0 };

	role_sx_desc.set = musb_usb_role_sx_set;
	role_sx_desc.get = musb_usb_role_sx_get;
	role_sx_desc.allow_userspace_control = true;
	role_sx_desc.fwnode = dev_fwnode(glue->dev);
	role_sx_desc.driver_data = glue;
	return usb_role_switch_register(glue->dev, &role_sx_desc);
}

static void mtk_musb_pause_role_switch(struct mtk_glue *glue)
{
	unsigned long flags;

	mutex_lock(&glue->role_lock);
	glue->role_teardown = true;
	spin_lock_irqsave(&glue->role_work_lock, flags);
	glue->role_work_stopped = true;
	glue->role_work_pending = false;
	spin_unlock_irqrestore(&glue->role_work_lock, flags);
	mutex_unlock(&glue->role_lock);

	cancel_work_sync(&glue->role_work);
}

static void mtk_musb_unregister_role_switch(struct mtk_glue *glue)
{
	struct usb_role_switch *role_sw;

	mtk_musb_pause_role_switch(glue);

	mutex_lock(&glue->role_lock);
	role_sw = glue->role_sw;
	glue->role_sw = NULL;
	mutex_unlock(&glue->role_lock);

	if (!IS_ERR_OR_NULL(role_sw))
		usb_role_switch_unregister(role_sw);
}

static int mtk_musb_child_bus_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct mtk_glue *glue = container_of(nb, struct mtk_glue, child_nb);
	struct device *dev = data;

	if (dev->parent != glue->dev)
		return NOTIFY_DONE;

	if (action == BUS_NOTIFY_BOUND_DRIVER) {
		struct usb_role_switch *role_sw;
		enum usb_role reconcile_role = USB_ROLE_NONE;
		unsigned long flags;
		bool need_register = false;
		int ret = 0;

		mutex_lock(&glue->role_lock);
		if (!glue->parent_removing && glue->musb &&
		    dev_get_drvdata(dev) == glue->musb) {
			glue->role_teardown = false;
			spin_lock_irqsave(&glue->role_work_lock, flags);
			glue->role_work_stopped = false;
			spin_unlock_irqrestore(&glue->role_work_lock, flags);
			need_register = !glue->role_sw;
			if (!need_register && glue->has_switch_role) {
				reconcile_role = glue->switch_role;
				ret = mtk_otg_switch_set(glue, reconcile_role);
			}
		}
		mutex_unlock(&glue->role_lock);

		if (ret)
			dev_warn(glue->dev,
				 "failed to restore USB role %s after rebind: %d\n",
				 usb_role_string(reconcile_role), ret);

		if (!need_register)
			return NOTIFY_DONE;

		role_sw = mtk_otg_switch_register(glue);
		if (IS_ERR(role_sw)) {
			dev_err(glue->dev,
				"failed to register USB role switch: %ld\n",
				PTR_ERR(role_sw));
			return NOTIFY_DONE;
		}

		mutex_lock(&glue->role_lock);
		if (glue->parent_removing || glue->role_sw) {
			mutex_unlock(&glue->role_lock);
			usb_role_switch_unregister(role_sw);
		} else {
			glue->role_sw = role_sw;
			mutex_unlock(&glue->role_lock);
		}
	} else if (action == BUS_NOTIFY_UNBIND_DRIVER) {
		if ((glue->musb_pdev && dev == &glue->musb_pdev->dev) ||
		    (glue->musb && dev_get_drvdata(dev) == glue->musb))
			mtk_musb_pause_role_switch(glue);
	}

	return NOTIFY_DONE;
}

static irqreturn_t generic_interrupt(int irq, void *__hci)
{
	unsigned long flags;
	irqreturn_t retval = IRQ_NONE;
	struct musb *musb = __hci;

	spin_lock_irqsave(&musb->lock, flags);
	musb->int_usb = musb_clearb(musb->mregs, MUSB_INTRUSB);
	musb->int_rx = musb_clearw(musb->mregs, MUSB_INTRRX);
	musb->int_tx = musb_clearw(musb->mregs, MUSB_INTRTX);

	if ((musb->int_usb & MUSB_INTR_RESET) && !is_host_active(musb)) {
		/* ep0 FADDR must be 0 when (re)entering peripheral mode */
		musb_ep_select(musb->mregs, 0);
		musb_writeb(musb->mregs, MUSB_FADDR, 0);
	}

	if (musb->int_usb || musb->int_tx || musb->int_rx)
		retval = musb_interrupt(musb);

	spin_unlock_irqrestore(&musb->lock, flags);

	return retval;
}

static irqreturn_t mtk_musb_interrupt(int irq, void *dev_id)
{
	irqreturn_t retval = IRQ_NONE;
	struct musb *musb = (struct musb *)dev_id;
	u32 l1_ints;

	l1_ints = musb_readl(musb->mregs, USB_L1INTS) &
			musb_readl(musb->mregs, USB_L1INTM);

	if (l1_ints & (TX_INT_STATUS | RX_INT_STATUS | USBCOM_INT_STATUS))
		retval = generic_interrupt(irq, musb);

#if defined(CONFIG_USB_INVENTRA_DMA)
	if ((l1_ints & DMA_INT_STATUS) && musb->dma_controller)
		retval = dma_controller_irq(irq, musb->dma_controller);
#endif
	return retval;
}

static u32 mtk_musb_busctl_offset(u8 epnum, u16 offset)
{
	return MTK_MUSB_TXFUNCADDR + offset + 8 * epnum;
}

static u8 mtk_musb_clearb(void __iomem *addr, unsigned int offset)
{
	u8 data;

	/* W1C */
	data = musb_readb(addr, offset);
	musb_writeb(addr, offset, data);
	return data;
}

static u16 mtk_musb_clearw(void __iomem *addr, unsigned int offset)
{
	u16 data;

	/* W1C */
	data = musb_readw(addr, offset);
	musb_writew(addr, offset, data);
	return data;
}

static int mtk_musb_set_mode(struct musb *musb, u8 mode)
{
	struct device *dev = musb->controller;
	struct mtk_glue *glue = dev_get_drvdata(dev->parent);
	unsigned long flags;
	enum usb_role new_role;

	/*
	 * A Type-C role-switch consumer may have selected a concrete role
	 * between role-switch registration and the core's initial OTG mode
	 * request. Keep that role instead of resetting the controller to
	 * OTG/NONE during probe.
	 */
	if (mode == MUSB_OTG && glue->initial_otg) {
		glue->initial_otg = false;
		return 0;
	}

	switch (mode) {
	case MUSB_HOST:
		new_role = USB_ROLE_HOST;
		break;
	case MUSB_PERIPHERAL:
		new_role = USB_ROLE_DEVICE;
		break;
	case MUSB_OTG:
		new_role = USB_ROLE_NONE;
		break;
	default:
		dev_err(glue->dev, "Invalid mode request\n");
		return -EINVAL;
	}

	if (musb->port_mode != MUSB_OTG) {
		dev_err(glue->dev, "Does not support changing modes\n");
		return -EINVAL;
	}

	/*
	 * musb_core's mode_store() holds musb->lock, so defer sleeping PHY and
	 * role transitions to a workqueue instead of calling them atomically.
	 */
	spin_lock_irqsave(&glue->role_work_lock, flags);
	if (!glue->role_work_stopped) {
		glue->pending_role = new_role;
		glue->role_work_pending = true;
		schedule_work(&glue->role_work);
	}
	spin_unlock_irqrestore(&glue->role_work_lock, flags);
	return 0;
}

/*
 * The glue's own registers: the controller loses them when the SoC powers
 * it down in deep sleep, and musb_restore_context() only covers the MUSB
 * core ones, so musb_resume() reprograms them through the enable hook.
 */
static void mtk_musb_glue_regs_init(struct musb *musb)
{
	/* Set TX/RX toggle enable */
	musb_writew(musb->mregs, MUSB_TXTOGEN, MTK_TOGGLE_EN);
	musb_writew(musb->mregs, MUSB_RXTOGEN, MTK_TOGGLE_EN);

#if defined(CONFIG_USB_INVENTRA_DMA)
	musb_writel(musb->mregs, MUSB_HSDMA_INTR,
		    DMA_INTR_STATUS_MSK | DMA_INTR_UNMASK_SET_MSK);
#endif
	musb_writel(musb->mregs, USB_L1INTM, TX_INT_STATUS | RX_INT_STATUS |
		    USBCOM_INT_STATUS | DMA_INT_STATUS);
}

static void mtk_musb_enable(struct musb *musb)
{
	mtk_musb_glue_regs_init(musb);
}

static int mtk_musb_init(struct musb *musb)
{
	struct device *dev = musb->controller;
	struct mtk_glue *glue = dev_get_drvdata(dev->parent);
	int ret;

	glue->musb = musb;
	musb->phy = glue->phy;
	musb->xceiv = glue->xceiv;
	musb->is_host = false;
	musb->isr = mtk_musb_interrupt;

	ret = mtk_musb_phy_init(glue);
	if (ret)
		goto err_phy_init;

	ret = mtk_musb_phy_power_on(glue);
	if (ret)
		goto err_phy_power_on;

	ret = mtk_musb_phy_set_mode(glue, glue->phy_mode);
	if (ret)
		goto err_phy_mode;

	mtk_musb_glue_regs_init(musb);
	mtk_musb_power_role(&glue->power, glue->role);
	return 0;

err_phy_mode:
	mtk_musb_phy_power_off(glue);
err_phy_power_on:
	mtk_musb_phy_exit(glue);
err_phy_init:
	mtk_musb_power_role(&glue->power, USB_ROLE_NONE);
	glue->musb = NULL;
	return ret;
}

static u16 mtk_musb_get_toggle(struct musb_qh *qh, int is_out)
{
	struct musb *musb = qh->hw_ep->musb;
	u8 epnum = qh->hw_ep->epnum;
	u16 toggle;

	toggle = musb_readw(musb->mregs, is_out ? MUSB_TXTOG : MUSB_RXTOG);
	return toggle & (1 << epnum);
}

static u16 mtk_musb_set_toggle(struct musb_qh *qh, int is_out, struct urb *urb)
{
	struct musb *musb = qh->hw_ep->musb;
	u8 epnum = qh->hw_ep->epnum;
	u16 value, toggle;

	toggle = usb_gettoggle(urb->dev, qh->epnum, is_out);

	if (is_out) {
		value = musb_readw(musb->mregs, MUSB_TXTOG);
		value |= toggle << epnum;
		musb_writew(musb->mregs, MUSB_TXTOG, value);
	} else {
		value = musb_readw(musb->mregs, MUSB_RXTOG);
		value |= toggle << epnum;
		musb_writew(musb->mregs, MUSB_RXTOG, value);
	}

	return 0;
}

static int mtk_musb_exit(struct musb *musb)
{
	struct device *dev = musb->controller;
	struct mtk_glue *glue = dev_get_drvdata(dev->parent);

	mtk_musb_pause_role_switch(glue);

	mutex_lock(&glue->role_lock);
	mtk_musb_power_role(&glue->power, USB_ROLE_NONE);
	mtk_musb_phy_power_off(glue);
	mtk_musb_phy_exit(glue);
	if (musb->port_mode == MUSB_OTG) {
		glue->role = USB_ROLE_NONE;
		glue->phy_mode = PHY_MODE_USB_OTG;
		glue->initial_otg = true;
	}
	glue->musb = NULL;
	mutex_unlock(&glue->role_lock);

	return 0;
}

static int mtk_musb_vbus_draw(struct musb *musb, unsigned int ma)
{
	struct mtk_glue *glue = dev_get_drvdata(musb->controller->parent);
	u64 sequence = 0;
	int ret;

	ret = mtk_musb_power_begin(&glue->power, ma, &sequence);
	if (ret)
		return ret;
	ret = usb_phy_set_power(musb->xceiv, ma);
	return mtk_musb_power_complete(&glue->power, ma, sequence, ret);
}

static const struct musb_platform_ops mtk_musb_ops = {
	.quirks = MUSB_DMA_INVENTRA,
	.init = mtk_musb_init,
	.enable = mtk_musb_enable,
	.get_toggle = mtk_musb_get_toggle,
	.set_toggle = mtk_musb_set_toggle,
	.exit = mtk_musb_exit,
#ifdef CONFIG_USB_INVENTRA_DMA
	.dma_init = musbhs_dma_controller_create_noirq,
	.dma_exit = musbhs_dma_controller_destroy,
#endif
	.clearb = mtk_musb_clearb,
	.clearw = mtk_musb_clearw,
	.busctl_offset = mtk_musb_busctl_offset,
	.set_mode = mtk_musb_set_mode,
	.vbus_draw = mtk_musb_vbus_draw,
};

#define MTK_MUSB_MAX_EP_NUM	8
#define MTK_MUSB_RAM_BITS	11

static const struct musb_fifo_cfg mtk_musb_mode_cfg[] = {
	{ .hw_ep_num = 1, .style = FIFO_TX, .maxpacket = 512, },
	{ .hw_ep_num = 1, .style = FIFO_RX, .maxpacket = 512, },
	{ .hw_ep_num = 2, .style = FIFO_TX, .maxpacket = 512, },
	{ .hw_ep_num = 2, .style = FIFO_RX, .maxpacket = 512, },
	{ .hw_ep_num = 3, .style = FIFO_TX, .maxpacket = 512, },
	{ .hw_ep_num = 3, .style = FIFO_RX, .maxpacket = 512, },
	{ .hw_ep_num = 4, .style = FIFO_TX, .maxpacket = 512, },
	{ .hw_ep_num = 4, .style = FIFO_RX, .maxpacket = 512, },
	{ .hw_ep_num = 5, .style = FIFO_TX, .maxpacket = 512, },
	{ .hw_ep_num = 5, .style = FIFO_RX, .maxpacket = 512, },
	{ .hw_ep_num = 6, .style = FIFO_TX, .maxpacket = 1024, },
	{ .hw_ep_num = 6, .style = FIFO_RX, .maxpacket = 1024, },
	{ .hw_ep_num = 7, .style = FIFO_TX, .maxpacket = 512, },
	{ .hw_ep_num = 7, .style = FIFO_RX, .maxpacket = 64, },
};

static const struct musb_hdrc_config mtk_musb_hdrc_config = {
	.fifo_cfg = mtk_musb_mode_cfg,
	.fifo_cfg_size = ARRAY_SIZE(mtk_musb_mode_cfg),
	.multipoint = true,
	.dyn_fifo = true,
	.num_eps = MTK_MUSB_MAX_EP_NUM,
	.ram_bits = MTK_MUSB_RAM_BITS,
};

static const struct platform_device_info mtk_dev_info = {
	.name = "musb-hdrc",
	/*
	 * Each SoC has one controller.  A fixed id keeps the UDC name stable
	 * for userspace that selects it by name (Android's sys.usb.controller);
	 * automatic ids shift whenever another driver registers devices first.
	 */
	.id = 0,
	.dma_mask = DMA_BIT_MASK(32),
};

static int mtk_musb_probe(struct platform_device *pdev)
{
	struct musb_hdrc_platform_data *pdata;
	struct mtk_glue *glue;
	struct platform_device_info pinfo;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	bool mt6765 = of_device_is_compatible(np, "mediatek,mt6765-musb");
	int ret;

	glue = devm_kzalloc_obj(dev, *glue);
	if (!glue)
		return -ENOMEM;

	glue->dev = dev;
	mutex_init(&glue->role_lock);
	spin_lock_init(&glue->role_work_lock);
	INIT_WORK(&glue->role_work, mtk_musb_role_work);
	pdata = devm_kzalloc_obj(dev, *pdata);
	if (!pdata)
		return -ENOMEM;

	ret = of_platform_populate(np, NULL, NULL, dev);
	if (ret)
		return dev_err_probe(dev, ret,
				"failed to create child devices at %p\n", np);

	ret = mtk_musb_clks_get(glue);
	if (ret)
		return ret;

	glue->ops = mtk_musb_ops;
	if (mt6765)
		glue->ops.quirks |= MUSB_DMA_36BIT;

	pdata->config = &mtk_musb_hdrc_config;
	pdata->platform_ops = &glue->ops;
	pdata->mode = usb_get_dr_mode(dev);

	if (IS_ENABLED(CONFIG_USB_MUSB_HOST))
		pdata->mode = USB_DR_MODE_HOST;
	else if (IS_ENABLED(CONFIG_USB_MUSB_GADGET))
		pdata->mode = USB_DR_MODE_PERIPHERAL;

	switch (pdata->mode) {
	case USB_DR_MODE_HOST:
		glue->phy_mode = PHY_MODE_USB_HOST;
		glue->role = USB_ROLE_HOST;
		break;
	case USB_DR_MODE_PERIPHERAL:
		glue->phy_mode = PHY_MODE_USB_DEVICE;
		glue->role = USB_ROLE_DEVICE;
		break;
	case USB_DR_MODE_OTG:
		glue->phy_mode = PHY_MODE_USB_OTG;
		glue->role = USB_ROLE_NONE;
		glue->initial_otg = true;
		break;
	default:
		return dev_err_probe(&pdev->dev, -EINVAL,
				"Error 'dr_mode' property\n");
	}

	ret = mtk_musb_power_init(dev, &glue->power);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register gadget power budget\n");

	glue->phy = devm_of_phy_get_by_index(dev, np, 0);
	if (IS_ERR(glue->phy))
		return dev_err_probe(dev, PTR_ERR(glue->phy),
				"fail to getting phy\n");

	glue->usb_phy = usb_phy_generic_register();
	if (IS_ERR(glue->usb_phy))
		return dev_err_probe(dev, PTR_ERR(glue->usb_phy),
				"fail to registering usb-phy\n");

	glue->xceiv = devm_usb_get_phy(dev, USB_PHY_TYPE_USB2);
	if (IS_ERR(glue->xceiv)) {
		ret = PTR_ERR(glue->xceiv);
		dev_err(dev, "fail to getting usb-phy %d\n", ret);
		goto err_unregister_usb_phy;
	}

	platform_set_drvdata(pdev, glue);
	pm_runtime_enable(dev);
	pm_runtime_get_sync(dev);

	ret = clk_bulk_prepare_enable(MTK_MUSB_CLKS_NUM, glue->clks);
	if (ret)
		goto err_enable_clk;

	if (mt6765) {
		ret = device_init_wakeup(dev, true);
		if (ret) {
			device_init_wakeup(dev, false);
			goto err_device_register;
		}
	}

	if (pdata->mode == USB_DR_MODE_OTG) {
		glue->child_nb.notifier_call = mtk_musb_child_bus_notify;
		ret = bus_register_notifier(&platform_bus_type,
					    &glue->child_nb);
		if (ret) {
			if (mt6765)
				device_init_wakeup(dev, false);
			goto err_device_register;
		}
		glue->child_nb_registered = true;
	}

	pinfo = mtk_dev_info;
	pinfo.parent = dev;
	pinfo.res = pdev->resource;
	pinfo.num_res = pdev->num_resources;
	pinfo.data = pdata;
	pinfo.size_data = sizeof(*pdata);
	pinfo.fwnode = of_fwnode_handle(np);
	pinfo.of_node_reused = true;
	if (of_device_is_compatible(np, "mediatek,mt6765-musb"))
		pinfo.dma_mask = DMA_BIT_MASK(36);

	glue->musb_pdev = platform_device_register_full(&pinfo);
	if (IS_ERR(glue->musb_pdev)) {
		ret = PTR_ERR(glue->musb_pdev);
		dev_err(dev, "failed to register musb device: %d\n", ret);
		if (glue->child_nb_registered) {
			bus_unregister_notifier(&platform_bus_type,
						&glue->child_nb);
			glue->child_nb_registered = false;
		}
		if (mt6765)
			device_init_wakeup(dev, false);
		goto err_device_register;
	}

	return 0;

err_device_register:
	clk_bulk_disable_unprepare(MTK_MUSB_CLKS_NUM, glue->clks);
err_enable_clk:
	pm_runtime_put_sync(dev);
	pm_runtime_disable(dev);
err_unregister_usb_phy:
	usb_phy_generic_unregister(glue->usb_phy);
	return ret;
}

static void mtk_musb_remove(struct platform_device *pdev)
{
	struct mtk_glue *glue = platform_get_drvdata(pdev);
	struct platform_device *usb_phy = glue->usb_phy;

	mutex_lock(&glue->role_lock);
	glue->parent_removing = true;
	mutex_unlock(&glue->role_lock);

	if (glue->child_nb_registered) {
		bus_unregister_notifier(&platform_bus_type, &glue->child_nb);
		glue->child_nb_registered = false;
	}
	mtk_musb_unregister_role_switch(glue);
	if (of_device_is_compatible(pdev->dev.of_node, "mediatek,mt6765-musb"))
		device_init_wakeup(&pdev->dev, false);
	mtk_musb_power_stop(&glue->power);
	platform_device_unregister(glue->musb_pdev);
	clk_bulk_disable_unprepare(MTK_MUSB_CLKS_NUM, glue->clks);
	pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	usb_phy_generic_unregister(usb_phy);
}

static void mtk_musb_shutdown(struct platform_device *pdev)
{
	struct mtk_glue *glue = platform_get_drvdata(pdev);

	mtk_musb_power_stop(&glue->power);
}

#ifdef CONFIG_OF
static const struct of_device_id mtk_musb_match[] = {
	{.compatible = "mediatek,mtk-musb",},
	{},
};
MODULE_DEVICE_TABLE(of, mtk_musb_match);
#endif

/*
 * TCL 30 SE: the u2 PHY loses its state across system suspend (s2idle), so after resume the hub reset fails and musb drops
 * to B-device. Redo the boot-time PHY bring-up on resume (this glue is the parent of musb-hdrc, so it resumes first).
 */
static bool resume_phy_reinit = true;
module_param(resume_phy_reinit, bool, 0644);
MODULE_PARM_DESC(resume_phy_reinit, "re-initialise the USB PHY on system resume");

static int __maybe_unused mtk_musb_resume(struct device *dev)
{
	struct mtk_glue *glue = dev_get_drvdata(dev);
	bool did_init;
	int ret;

	if (!resume_phy_reinit || !glue)
		return 0;

	mutex_lock(&glue->role_lock);
	if (glue->role_teardown || glue->role == USB_ROLE_NONE) {
		mutex_unlock(&glue->role_lock);
		return 0;
	}

	glue->phy_mode_valid = false;
	ret = mtk_musb_phy_power_off(glue);
	if (ret)
		goto out_err;

	ret = mtk_musb_phy_exit(glue);
	if (ret)
		goto out_err;

	did_init = !glue->phy_initialized;
	ret = mtk_musb_phy_init(glue);
	if (ret)
		goto out_err;

	ret = mtk_musb_phy_power_on(glue);
	if (ret) {
		if (did_init)
			mtk_musb_phy_exit(glue);
		goto out_err;
	}

	ret = mtk_musb_phy_set_mode(glue, glue->phy_mode);
	if (ret) {
		mtk_musb_phy_power_off(glue);
		if (did_init)
			mtk_musb_phy_exit(glue);
		goto out_err;
	}

	dev_info(dev, "resume: PHY re-initialised (role %d)\n", glue->role);
	mutex_unlock(&glue->role_lock);
	return 0;

out_err:
	dev_err(dev, "resume: PHY re-init failed (role %d): %d\n",
		glue->role, ret);
	mutex_unlock(&glue->role_lock);
	return ret;
}

static const struct dev_pm_ops mtk_musb_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(NULL, mtk_musb_resume)
};

static struct platform_driver mtk_musb_driver = {
	.probe = mtk_musb_probe,
	.remove = mtk_musb_remove,
	.shutdown = mtk_musb_shutdown,
	.driver = {
		   .name = "musb-mtk",
		   .pm = &mtk_musb_pm_ops,
		   .of_match_table = of_match_ptr(mtk_musb_match),
	},
};

module_platform_driver(mtk_musb_driver);

MODULE_DESCRIPTION("MediaTek MUSB Glue Layer");
MODULE_AUTHOR("Min Guo <min.guo@mediatek.com>");
MODULE_LICENSE("GPL v2");
