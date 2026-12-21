// SPDX-License-Identifier: GPL-2.0
/**
 * Mediatek CONSYS firmware downloader. Just downloads firmware to mtk's consys and starts it.
 * NOTE: Currently this is only compatible with gen4m consys, also it directly controls clocks and other stuff
 */

#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/platform_device.h>
#include <linux/types.h>
#include <linux/clk.h>
#include <linux/regulator/consumer.h>
bool consys_init_ready;
EXPORT_SYMBOL_GPL(consys_init_ready);
typedef struct consys_priv {
    struct device *dev;
    
    void *mcu_reg;
    void *ap_rgu_reg;
    void *topckgen_reg;
    void *spm_reg;
    void *mcu_conn_hif_on_reg;
    void *mcu_top_misc_off_reg;
    void *mcu_cfg_on_reg;

    void *mcu_top_misc_on_reg;
    void *mcu_conn_hif_pdma_reg;

    struct {
        phys_addr_t emi_base;
        void *emi_virt;
        size_t emi_size;
    } emi_region;

    struct {
        void *pinmux;
        void *drv;
    } adie_bases;

    struct clk *conn_clock;

    struct regulator *vcn18;
    struct regulator *vcn33_bt;
    struct regulator *vcn28;
} consys_priv_t;

#define DEFAULT_ADIE_PINMUX_PHYS	0x10005000ULL
#define DEFAULT_ADIE_DRV_PHYS		0x10002c00ULL

/**
 * map_reg - Gets memory address from device's OF node at index ind and maps it
 * @param pdev Platform device struct
 * @param ind Memory address index
 * @param name Memory address name(used for logs)
 * @returns Mapped address or NULL on failure
 */
static void __iomem *map_reg(struct platform_device *pdev, unsigned int ind, const char *name) {
    struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, ind);
    if (!res) {
        dev_err(&pdev->dev, "Failed to fetch memory reg %d(%s), ptr=%p\n", ind, name, res);
        return ERR_PTR(-ENOENT);
    }
    void __iomem *ret = devm_ioremap(&pdev->dev, res->start, resource_size(res));
    if (!ret) {
        dev_err(&pdev->dev, "Failed to map memory reg %d(%s)\n", ind, name);
        return ERR_PTR(-ENOMEM);
    }
    return ret;
}

/**
 * consys_get_emi - Maps EMI region to kernel space
 * @param csys consys driver private structure
 * @returns 0 on success, some negative value on error
 */
static int consys_get_emi(consys_priv_t *csys) {
    struct device_node *emi_region = of_parse_phandle(csys->dev->of_node, "memory-region", 0);
    if (!emi_region) {
        dev_err(csys->dev, "Failed to get emi region(memory-region) node.\n");
        return -ENOENT;
    }
    struct resource emi_res;
    int ret = of_address_to_resource(emi_region, 0, &emi_res);
    of_node_put(emi_region); 
    if (ret) {
        return dev_err_probe(csys->dev, ret, "Failed to convert emi region(memory-region) node to resource.\n");
    }

    csys->emi_region.emi_base = emi_res.start;
    csys->emi_region.emi_size = resource_size(&emi_res);

    csys->emi_region.emi_virt = devm_ioremap(csys->dev, csys->emi_region.emi_base, csys->emi_region.emi_size);
    if (!csys->emi_region.emi_virt) {
        dev_err(csys->dev, "Failed to remap emi region %pa/%zu", &csys->emi_region.emi_base, csys->emi_region.emi_size);
        return -ENOMEM;
    }

    phys_addr_t end = csys->emi_region.emi_base + csys->emi_region.emi_size - 1;
    dev_info(csys->dev, "EMI Region %pa..%pa (%zu bytes)\n", &csys->emi_region.emi_base, &end, csys->emi_region.emi_size);
    return 0;
}

/**
 * consys_do_init - Downloads firmware to EMI region and starts consys
 * @param csys private struct of consys
 */

static void consys_do_init(consys_priv_t *csys) {
    dev_info(csys->dev, "init: TODO\n");
}

static int consys_probe(struct platform_device *pdev) {
    struct device *dev = &pdev->dev;
    dev_info(dev, "probe start\n");
    consys_priv_t *priv;

    priv = (consys_priv_t *)devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
    if (!priv) {
        dev_err(dev, "Failed to allocate memory for private struct\n");
        return -ENOMEM;
    }
    priv->dev = dev;

    // Fetch registers required for driver
    void *base;
    #define MAP_CONSYS_REGISTER_ADDRESS(index, name, priv_name) base = map_reg(pdev, index, name); \
        if (IS_ERR(base)) \
            return dev_err_probe(dev, PTR_ERR(base), "Failed to get memory register %d(%s)\n", index, name); \
        priv->priv_name = base
    
    MAP_CONSYS_REGISTER_ADDRESS(0, "mcu_base", mcu_reg);
    MAP_CONSYS_REGISTER_ADDRESS(1, "ap_rgu_base", ap_rgu_reg);
    MAP_CONSYS_REGISTER_ADDRESS(2, "topckgen_base", topckgen_reg);
    MAP_CONSYS_REGISTER_ADDRESS(3, "spm_base", spm_reg);
    MAP_CONSYS_REGISTER_ADDRESS(4, "mcu_conn_hif_on_base", mcu_conn_hif_on_reg);
    MAP_CONSYS_REGISTER_ADDRESS(5, "mcu_top_misc_off_base", mcu_top_misc_off_reg);
    MAP_CONSYS_REGISTER_ADDRESS(6, "mcu_cfg_on_base", mcu_cfg_on_reg);
    // TODO: Register 7
    MAP_CONSYS_REGISTER_ADDRESS(8, "mcu_top_misc_on_base", mcu_top_misc_on_reg);
    MAP_CONSYS_REGISTER_ADDRESS(9, "mcu_conn_hif_pdma_base", mcu_conn_hif_pdma_reg);
    // TODO: Register 10
    // TODO: Register 11

    #undef MAP_CONSYS_REGISTER_ADDRESS

    int ret = consys_get_emi(priv);
    if (ret) {
        return dev_err_probe(dev, ret, "Failed to get EMI region\n");
    }

    // Map ADIE stuff

    struct device_node *node = dev->of_node;
    u64 pinmux_addr = DEFAULT_ADIE_PINMUX_PHYS;
    u64 drv_addr = DEFAULT_ADIE_DRV_PHYS;

    of_property_read_u64(node, "mediatek,adie-pinmux-base", &pinmux_addr);
    of_property_read_u64(node, "mediatek,adie-drv-base", &drv_addr);

    priv->adie_bases.pinmux = devm_ioremap(dev, pinmux_addr, SZ_4K);
    if (!priv->adie_bases.pinmux) {
        dev_err(dev, "Failed to map adie pinmux registers\n");
        return -ENOMEM;
    }

    priv->adie_bases.drv = devm_ioremap(dev, drv_addr, SZ_4K);
    if (!priv->adie_bases.drv) {
        dev_err(dev, "Failed to map adie drv registers\n");
        return -ENOMEM;
    }

    // Get conn clock
    priv->conn_clock = devm_clk_get(dev, "conn");
    if (IS_ERR(priv->conn_clock)) {
        if (PTR_ERR(priv->conn_clock) == -ENOENT) {
            dev_warn(dev, "No \"conn\" clock was found.\n");
            priv->conn_clock = NULL;
        }
        else return dev_err_probe(dev, PTR_ERR(priv->conn_clock), "Failed to get conn clock.\n");
    }

    // Get regulators
    #define CONSYS_GET_REGULATOR(name) priv->name = devm_regulator_get_optional(dev, #name); \
        if (IS_ERR(priv->name)) { \
            if (PTR_ERR(priv->name) == -ENODEV) { \
                dev_warn(dev, "Regulator" #name "not found\n"); \
                priv->name = 0; \
            } \
            return dev_err_probe(dev, PTR_ERR(priv->name), "Error while getting regulator " #name "\n"); \
        }
    CONSYS_GET_REGULATOR(vcn18);
    if (of_property_read_bool(dev->of_node, "mediatek,ext-ldo")) {
        CONSYS_GET_REGULATOR(vcn33_bt);
    }
    CONSYS_GET_REGULATOR(vcn33_bt);

    platform_set_drvdata(pdev, (void *)priv);

    dev_info(dev, "Probe successful!\n");
    return 0;
}

static struct of_device_id consys_dev_id[] = {
    { .compatible="mediatek,mt6765-consys" },
    { }
}; // TODO: Add more devices and use more generic approach for other mtk socs
MODULE_DEVICE_TABLE(of, consys_dev_id);

static struct platform_driver consys_drv = {
    .probe = consys_probe,
    // TODO: consys_remove
    .driver = {
        .name = "mtk-consys",
        .of_match_table = consys_dev_id
    }
};

module_platform_driver(consys_drv);

MODULE_DESCRIPTION("A Driver for MediaTek's CONSYS subsystem");
MODULE_AUTHOR("TendingStream73 <tendingstream73@cock.li>");
MODULE_LICENSE("GPL v2");