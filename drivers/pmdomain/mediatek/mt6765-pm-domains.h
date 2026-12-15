/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __SOC_MEDIATEK_MT6765_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6765_PM_DOMAINS_H

#include "mtk-pm-domains.h"

#include <dt-bindings/power/mediatek,mt6765-power.h>

/*
 * MT6765 power domains.
 *
 * Vendor register map:
 *   SPM 0x10006000, power status 0x180 and 0x184
 *   DIS     control 0x30c, status bit 3,  SRAM PDN bit 8 / ACK bit 12
 *   MFG_ASYNC control 0x334, status bit 23
 *   MFG     control 0x338, status bit 4,  SRAM PDN bit 8 / ACK bit 12
 *   MFG_CORE0 control 0x34c, status bit 7, SRAM PDN bit 8 / ACK bit 12
 *   VCODEC  control 0x300, status bit 26, SRAM PDN bit 8 / ACK bit 12
 *   ISP     control 0x308, status bit 5,  SRAM PDN bit 8 / ACK bit 12
 *   CAM     control 0x344, status bit 25, SRAM PDN bits 9:8 / ACK 13:12
 *   INFRACFG bank 1 set/clear/status 0x2a8/0x2ac/0x258
 *   INFRACFG bank 0 set/clear/status 0x2a0/0x2a4/0x228
 *
 * Bus protection steps are applied in this order on power-off and
 * released in reverse on power-on. The vendor explicitly ignores the
 * clear ACK when releasing protection.
 */
static const struct scpsys_domain_data scpsys_domain_data_mt6765[] = {
	[MT6765_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.sta_mask = PWR_STATUS_DISP,
		.ctl_offs = 0x30c,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_MT6765_DIS_PWRSEQ,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(19) | BIT(20),
					0x2a8, 0x2ac, 0x258),
			BUS_PROT_WR_IGN(INFRA, BIT(16) | BIT(17),
					0x2a8, 0x2ac, 0x258),
			BUS_PROT_WR_IGN(INFRA, BIT(10) | BIT(11),
					0x2a0, 0x2a4, 0x228),
			BUS_PROT_WR_IGN(INFRA, BIT(1) | BIT(2),
					0x2a0, 0x2a4, 0x228),
		},
	},
	[MT6765_POWER_DOMAIN_MFG_ASYNC] = {
		.name = "mfg_async",
		.sta_mask = PWR_STATUS_MFG_ASYNC,
		.ctl_offs = 0x334,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		.caps = MTK_SCPD_MT6765_DIS_PWRSEQ,
	},
	[MT6765_POWER_DOMAIN_MFG] = {
		.name = "mfg",
		.sta_mask = PWR_STATUS_MFG,
		.ctl_offs = 0x338,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_MT6765_DIS_PWRSEQ,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(25), 0x2a0, 0x2a4, 0x228),
			BUS_PROT_WR_IGN(INFRA, BIT(21) | BIT(22),
					0x2a0, 0x2a4, 0x228),
		},
	},
	[MT6765_POWER_DOMAIN_MFG_CORE0] = {
		.name = "mfg_core0",
		/* MT6765 MFG_CORE0 status bit (generic header names it VDEC) */
		.sta_mask = BIT(7),
		.ctl_offs = 0x34c,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_MT6765_DIS_PWRSEQ,
	},
	[MT6765_POWER_DOMAIN_VCODEC] = {
		.name = "vcodec",
		.sta_mask = BIT(26),
		.ctl_offs = 0x300,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_MT6765_DIS_PWRSEQ,
	},
	[MT6765_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = PWR_STATUS_ISP,
		.ctl_offs = 0x308,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_MT6765_DIS_PWRSEQ,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(20),
					0x2a8, 0x2ac, 0x258),
			BUS_PROT_WR_IGN(SMI, BIT(2),
					0x3c4, 0x3c8, 0x3c0),
		},
	},
	[MT6765_POWER_DOMAIN_CAM] = {
		.name = "cam",
		/* MT6765 CAM status bit (no generic PWR_STATUS macro) */
		.sta_mask = BIT(25),
		.ctl_offs = 0x344,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = GENMASK(9, 8),
		.sram_pdn_ack_bits = GENMASK(13, 12),
		.caps = MTK_SCPD_MT6765_DIS_PWRSEQ,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(19) | BIT(21),
					0x2a8, 0x2ac, 0x258),
			BUS_PROT_WR_IGN(INFRA, BIT(20),
					0x2a0, 0x2a4, 0x228),
			BUS_PROT_WR_IGN(SMI, BIT(3),
					0x3c4, 0x3c8, 0x3c0),
		},
	},
	[MT6765_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = PWR_STATUS_CONN,
		.ctl_offs = 0x32c,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		/*
		 * Keep CONN off until the late diagnostic attaches a
		 * suspended consumer and powers it explicitly.
		 */
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6765_POWER_DOMAIN_MD1] = {
		.name = "md1",
		.sta_mask = BIT(0),
		.ctl_offs = 0x320,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = 0,
		/*
		 * Wi-Fi-only boards have no active VMODEM/MD1 rail, and LTE
		 * boards leave MD1 under bootloader control until a modem
		 * driver explicitly manages it.
		 */
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6765_POWER_DOMAIN_DPY] = {
		.name = "dpy",
		.sta_mask = BIT(2),
		.ctl_offs = 0x31c,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = GENMASK(11, 8),
		.sram_pdn_ack_bits = GENMASK(15, 12),
		/* DDR PHY is always active while the AP is running. */
		.caps = MTK_SCPD_ALWAYS_ON,
	},
	[MT6765_POWER_DOMAIN_IFR] = {
		.name = "ifr",
		.sta_mask = BIT(6),
		.ctl_offs = 0x318,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = GENMASK(12, 12),
		/* INFRACFG bus is always active while the AP is running. */
		.caps = MTK_SCPD_ALWAYS_ON,
	},
};

static const struct scpsys_soc_data mt6765_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6765,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6765),
};

#endif /* __SOC_MEDIATEK_MT6765_PM_DOMAINS_H */
