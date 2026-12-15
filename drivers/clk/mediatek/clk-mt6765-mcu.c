// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6765 MCUCFG clock driver
 *
 * The MP0 (CPUs 0-3), MP1 (CPUs 4-7) and CCI muxes live in the MCUCFG
 * block. Their inputs are 0 = 26 MHz, 1 = cluster/CCI PLL, 2 = MAINPLL
 * divider and 3 = UNIVPLL divider. Inputs 2 and 3 only reach MCUSYS while
 * their CLK_MISC_CFG_0 enable is set, and the boot configuration must
 * select the dedicated PLLs.
 */

#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mt6765-clk.h>

#include "clk-mtk.h"

#define MT6765_MCU_MP0_CFG		0x7a0
#define MT6765_MCU_MP1_CFG		0x7a4
#define MT6765_MCU_BUS_CFG		0x7c0

#define MT6765_MCU_MUX_MASK		GENMASK(10, 9)
#define MT6765_MCU_MUX_ARMPLL		1
#define MT6765_MCU_DIV_MASK		GENMASK(21, 17)

static const char * const mcu_mp0_parents[] = {
	"clk26m",
	"armpll_l",
	"arm_div_pll1_en",
	"arm_div_pll2_en",
};

static const char * const mcu_mp1_parents[] = {
	"clk26m",
	"armpll",
	"arm_div_pll1_en",
	"arm_div_pll2_en",
};

static const char * const mcu_bus_parents[] = {
	"clk26m",
	"ccipll",
	"arm_div_pll1_en",
	"arm_div_pll2_en",
};

static const struct mtk_composite mcu_muxes[] = {
	MUX_FLAGS(CLK_MCU_MP0_SEL, "mcu_mp0_sel", mcu_mp0_parents,
		  MT6765_MCU_MP0_CFG, 9, 2, CLK_IS_CRITICAL),
	MUX_FLAGS(CLK_MCU_MP1_SEL, "mcu_mp1_sel", mcu_mp1_parents,
		  MT6765_MCU_MP1_CFG, 9, 2, CLK_IS_CRITICAL),
	MUX_FLAGS(CLK_MCU_BUS_SEL, "mcu_bus_sel", mcu_bus_parents,
		  MT6765_MCU_BUS_CFG, 9, 2, CLK_IS_CRITICAL),
};

static DEFINE_SPINLOCK(mt6765_mcu_clk_lock);

static const struct mtk_clk_desc mcu_desc = {
	.composite_clks = mcu_muxes,
	.num_composite_clks = ARRAY_SIZE(mcu_muxes),
	.clk_lock = &mt6765_mcu_clk_lock,
};

static int mt6765_mcu_check_cfg(struct device *dev, const char *name, u32 cfg)
{
	unsigned int mux = FIELD_GET(MT6765_MCU_MUX_MASK, cfg);
	unsigned int div = FIELD_GET(MT6765_MCU_DIV_MASK, cfg);

	if (mux != MT6765_MCU_MUX_ARMPLL) {
		dev_err(dev, "%s mux is %u, expected dedicated ARMPLL (1)\n",
			name, mux);
		return -EINVAL;
	}

	if (div != 0 && div != 8 && div != 16 && div != 24) {
		dev_err(dev, "%s divider encoding %u is not a vendor unity value (0/8/16/24)\n",
			name, div);
		return -EINVAL;
	}

	return 0;
}

static int mt6765_mcu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *base;
	u32 cfg0, cfg1, cfg2;
	int ret;

	base = of_iomap(dev->of_node, 0);
	if (!base)
		return -ENOMEM;

	cfg0 = readl(base + MT6765_MCU_MP0_CFG);
	cfg1 = readl(base + MT6765_MCU_MP1_CFG);
	cfg2 = readl(base + MT6765_MCU_BUS_CFG);

	iounmap(base);

	dev_info(dev, "MP0 mux %u divider %u, MP1 mux %u divider %u, BUS mux %u divider %u\n",
		 (unsigned int)FIELD_GET(MT6765_MCU_MUX_MASK, cfg0),
		 (unsigned int)FIELD_GET(MT6765_MCU_DIV_MASK, cfg0),
		 (unsigned int)FIELD_GET(MT6765_MCU_MUX_MASK, cfg1),
		 (unsigned int)FIELD_GET(MT6765_MCU_DIV_MASK, cfg1),
		 (unsigned int)FIELD_GET(MT6765_MCU_MUX_MASK, cfg2),
		 (unsigned int)FIELD_GET(MT6765_MCU_DIV_MASK, cfg2));

	ret = mt6765_mcu_check_cfg(dev, "MP0", cfg0);
	if (!ret)
		ret = mt6765_mcu_check_cfg(dev, "MP1", cfg1);
	if (!ret)
		ret = mt6765_mcu_check_cfg(dev, "BUS", cfg2);
	if (ret)
		return ret;

	return mtk_clk_simple_probe(pdev);
}

static const struct of_device_id mt6765_mcu_of_match[] = {
	{ .compatible = "mediatek,mt6765-mcucfg", .data = &mcu_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6765_mcu_of_match);

static struct platform_driver mt6765_mcu_driver = {
	.probe = mt6765_mcu_probe,
	.driver = {
		.name = "clk-mt6765-mcu",
		.of_match_table = mt6765_mcu_of_match,
	},
};
module_platform_driver(mt6765_mcu_driver);

MODULE_DESCRIPTION("MediaTek MT6765 MCUCFG clock driver");
MODULE_LICENSE("GPL");
