// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2022 Richtek Technology Corp.
 *
 * Author: ChiYuan Huang <cy_huang@richtek.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>

#define MT6370_REG_SYSCTRL8	0x9B

#define MT6370_AUTOIDLE_MASK	BIT(3)

#define MT6370_VENDOR_ID	0x29CF
#define MT6370_TCPC_DID_A	0x2170

struct mt6370_priv {
	struct device *dev;
	struct regmap *parent_regmap;
	struct regulator *vbus;
	struct tcpci *tcpci;
	struct tcpci_data tcpci_data;
};

static int mt6370_tcpc_regmap_read(void *context, const void *reg_buf,
				   size_t reg_size, void *val_buf,
				   size_t val_size)
{
	struct mt6370_priv *priv = context;
	unsigned int reg;
	int ret;

	if (reg_size != 1)
		return -EINVAL;

	reg = *(const u8 *)reg_buf;
	ret = regmap_raw_read(priv->parent_regmap, reg, val_buf, val_size);
	if (ret < 0)
		return ret;

	/* CC1/CC2 state bits are unresolved while DRP toggling is active */
	if (TCPC_CC_STATUS >= reg && TCPC_CC_STATUS - reg < val_size) {
		u8 *buf = val_buf;
		unsigned int idx = TCPC_CC_STATUS - reg;

		if (buf[idx] & TCPC_CC_STATUS_TOGGLING)
			buf[idx] &= ~(TCPC_CC_STATUS_CC1 | TCPC_CC_STATUS_CC2);
	}

	return 0;
}

static int mt6370_tcpc_regmap_gather_write(void *context, const void *reg_buf,
					   size_t reg_size, const void *val_buf,
					   size_t val_size)
{
	struct mt6370_priv *priv = context;

	if (reg_size != 1)
		return -EINVAL;

	return regmap_raw_write(priv->parent_regmap, *(const u8 *)reg_buf,
				val_buf, val_size);
}

static int mt6370_tcpc_regmap_write(void *context, const void *data, size_t count)
{
	const u8 *buf = data;

	if (count < 2)
		return -EINVAL;

	return mt6370_tcpc_regmap_gather_write(context, buf, 1,
						buf + 1, count - 1);
}

static const struct regmap_bus mt6370_tcpc_regmap_bus = {
	.read = mt6370_tcpc_regmap_read,
	.write = mt6370_tcpc_regmap_write,
	.gather_write = mt6370_tcpc_regmap_gather_write,
};

static const struct regmap_config mt6370_tcpc_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xFF,
};

static const struct reg_sequence mt6370_reg_init[] = {
	REG_SEQ(0xA0, 0x1, 1000),
	REG_SEQ(0x81, 0x38, 0),
	REG_SEQ(0x82, 0x82, 0),
	REG_SEQ(0xBA, 0xFC, 0),
	REG_SEQ(0xBB, 0x50, 0),
	REG_SEQ(0x9E, 0x8F, 0),
	REG_SEQ(0xA1, 0x5, 0),
	REG_SEQ(0xA2, 0x4, 0),
	REG_SEQ(0xA3, 0x4A, 0),
	REG_SEQ(0xA4, 0x01, 0),
	REG_SEQ(0x95, 0x01, 0),
	REG_SEQ(0x80, 0x71, 0),
	REG_SEQ(0x9B, 0x3A, 1000),
};

#define MT6370_ALERT_MASK	(TCPC_ALERT_TX_SUCCESS | TCPC_ALERT_TX_DISCARDED | \
				 TCPC_ALERT_TX_FAILED | TCPC_ALERT_RX_HARD_RST | \
				 TCPC_ALERT_RX_STATUS | TCPC_ALERT_POWER_STATUS | \
				 TCPC_ALERT_CC_STATUS)

static int mt6370_tcpc_init(struct tcpci *tcpci, struct tcpci_data *data)
{
	u16 alert_mask = MT6370_ALERT_MASK;
	u16 did;
	int ret;

	ret = regmap_register_patch(data->regmap, mt6370_reg_init,
				    ARRAY_SIZE(mt6370_reg_init));
	if (ret)
		return ret;

	/* Default both CC pins to Rd until tcpm explicitly starts DRP or Rp */
	ret = regmap_write(data->regmap, TCPC_ROLE_CTRL,
			   FIELD_PREP(TCPC_ROLE_CTRL_CC1, TCPC_ROLE_CTRL_CC_RD) |
			   FIELD_PREP(TCPC_ROLE_CTRL_CC2, TCPC_ROLE_CTRL_CC_RD));
	if (ret)
		return ret;

	ret = regmap_raw_read(data->regmap, TCPC_BCD_DEV, &did, sizeof(u16));
	if (ret)
		return ret;

	if (did == MT6370_TCPC_DID_A) {
		ret = regmap_write(data->regmap, TCPC_FAULT_CTRL, 0x80);
		if (ret)
			return ret;
	}

	return regmap_raw_write(data->regmap, TCPC_ALERT_MASK,
				&alert_mask, sizeof(alert_mask));
}

static int mt6370_tcpc_start_drp_toggling(struct tcpci *tcpci,
					  struct tcpci_data *data,
					  enum typec_cc_status cc)
{
	unsigned int reg = 0;
	int ret;

	switch (cc) {
	default:
	case TYPEC_CC_RP_DEF:
		reg |= FIELD_PREP(TCPC_ROLE_CTRL_RP_VAL,
				  TCPC_ROLE_CTRL_RP_VAL_DEF);
		break;
	case TYPEC_CC_RP_1_5:
		reg |= FIELD_PREP(TCPC_ROLE_CTRL_RP_VAL,
				  TCPC_ROLE_CTRL_RP_VAL_1_5);
		break;
	case TYPEC_CC_RP_3_0:
		reg |= FIELD_PREP(TCPC_ROLE_CTRL_RP_VAL,
				  TCPC_ROLE_CTRL_RP_VAL_3_0);
		break;
	}

	if (cc == TYPEC_CC_RD)
		reg |= FIELD_PREP(TCPC_ROLE_CTRL_CC1, TCPC_ROLE_CTRL_CC_RD) |
		       FIELD_PREP(TCPC_ROLE_CTRL_CC2, TCPC_ROLE_CTRL_CC_RD);
	else
		reg |= FIELD_PREP(TCPC_ROLE_CTRL_CC1, TCPC_ROLE_CTRL_CC_RP) |
		       FIELD_PREP(TCPC_ROLE_CTRL_CC2, TCPC_ROLE_CTRL_CC_RP);

	/* Richtek TCPCs need non-DRP ROLE_CTRL settled before DRP + LOOK4CONNECTION */
	ret = regmap_write(data->regmap, TCPC_ROLE_CTRL, reg);
	if (ret < 0)
		return ret;

	usleep_range(500, 1000);
	return 0;
}

static int mt6370_tcpc_set_vconn(struct tcpci *tcpci, struct tcpci_data *data,
				 bool enable)
{
	return regmap_update_bits(data->regmap, MT6370_REG_SYSCTRL8,
				  MT6370_AUTOIDLE_MASK,
				  enable ? 0 : MT6370_AUTOIDLE_MASK);
}

static int mt6370_tcpc_set_vbus(struct tcpci *tcpci, struct tcpci_data *data,
				bool source, bool sink)
{
	struct mt6370_priv *priv = container_of(data, struct mt6370_priv,
						tcpci_data);
	int ret;

	ret = regulator_is_enabled(priv->vbus);
	if (ret < 0)
		return ret;

	if (ret && !source)
		return regulator_disable(priv->vbus);

	if (!ret && source)
		return regulator_enable(priv->vbus);

	return 0;
}

static irqreturn_t mt6370_irq_handler(int irq, void *dev_id)
{
	struct mt6370_priv *priv = dev_id;
	struct regmap *regmap = priv->tcpci_data.regmap;
	u16 alert;
	unsigned int status;
	int ret;

	ret = regmap_raw_read(regmap, TCPC_ALERT, &alert, sizeof(alert));
	if (!ret && (alert & TCPC_ALERT_CC_STATUS)) {
		ret = regmap_read(regmap, TCPC_CC_STATUS, &status);
		if (!ret && (status & TCPC_CC_STATUS_TOGGLING)) {
			u16 clear = TCPC_ALERT_CC_STATUS;

			/* Clear CC_STATUS event triggered while DRP toggling */
			regmap_raw_write(regmap, TCPC_ALERT, &clear, sizeof(clear));
			if (!(alert & ~TCPC_ALERT_CC_STATUS))
				return IRQ_HANDLED;
		}
	}

	return tcpci_irq(priv->tcpci);
}

static int mt6370_check_vendor_info(struct mt6370_priv *priv)
{
	struct regmap *regmap = priv->tcpci_data.regmap;
	u16 vid;
	int ret;

	ret = regmap_raw_read(regmap, TCPC_VENDOR_ID, &vid, sizeof(u16));
	if (ret)
		return ret;

	if (vid != MT6370_VENDOR_ID)
		return dev_err_probe(priv->dev, -ENODEV,
				     "Vendor ID not correct 0x%02x\n", vid);

	return 0;
}

static void mt6370_unregister_tcpci_port(void *tcpci)
{
	tcpci_unregister_port(tcpci);
}

static int mt6370_tcpc_probe(struct platform_device *pdev)
{
	struct mt6370_priv *priv;
	struct device *dev = &pdev->dev;
	int irq, ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	platform_set_drvdata(pdev, priv);

	priv->parent_regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->parent_regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to init regmap\n");

	priv->tcpci_data.regmap = devm_regmap_init(dev,
						   &mt6370_tcpc_regmap_bus,
						   priv,
						   &mt6370_tcpc_regmap_config);
	if (IS_ERR(priv->tcpci_data.regmap))
		return dev_err_probe(dev, PTR_ERR(priv->tcpci_data.regmap),
				     "Failed to create tcpc regmap\n");

	ret = mt6370_check_vendor_info(priv);
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/* Assign TCPCI feature and ops (MT6370 has no 0x72 sink disconnect threshold reg) */
	priv->tcpci_data.init = mt6370_tcpc_init;
	priv->tcpci_data.set_vconn = mt6370_tcpc_set_vconn;
	priv->tcpci_data.start_drp_toggling = mt6370_tcpc_start_drp_toggling;

	priv->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(priv->vbus)) {
		if (PTR_ERR(priv->vbus) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(priv->vbus),
					     "Failed to get vbus regulator\n");
	} else {
		priv->tcpci_data.set_vbus = mt6370_tcpc_set_vbus;
	}

	priv->tcpci = tcpci_register_port(dev, &priv->tcpci_data);
	if (IS_ERR(priv->tcpci))
		return dev_err_probe(dev, PTR_ERR(priv->tcpci),
				     "Failed to register tcpci port\n");

	ret = devm_add_action_or_reset(dev, mt6370_unregister_tcpci_port, priv->tcpci);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6370_irq_handler,
					IRQF_ONESHOT, dev_name(dev), priv);
	if (ret)
		return ret;

	device_init_wakeup(dev, true);
	dev_pm_set_wake_irq(dev, irq);

	return 0;
}

static void mt6370_tcpc_remove(struct platform_device *pdev)
{
	struct mt6370_priv *priv = platform_get_drvdata(pdev);
	u16 mask = 0;

	if (priv)
		regmap_raw_write(priv->tcpci_data.regmap, TCPC_ALERT_MASK,
				 &mask, sizeof(mask));

	dev_pm_clear_wake_irq(&pdev->dev);
	device_init_wakeup(&pdev->dev, false);
}

static const struct of_device_id mt6370_tcpc_devid_table[] = {
	{ .compatible = "mediatek,mt6370-tcpc" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6370_tcpc_devid_table);

static struct platform_driver mt6370_tcpc_driver = {
	.driver = {
		.name = "mt6370-tcpc",
		.of_match_table = mt6370_tcpc_devid_table,
	},
	.probe = mt6370_tcpc_probe,
	.remove = mt6370_tcpc_remove,
};
module_platform_driver(mt6370_tcpc_driver);

MODULE_AUTHOR("ChiYuan Huang <cy_huang@richtek.com>");
MODULE_DESCRIPTION("MT6370 USB Type-C Port Controller Interface Driver");
MODULE_LICENSE("GPL v2");
