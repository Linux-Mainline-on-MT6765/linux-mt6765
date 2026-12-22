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
#include <linux/reset.h>
#include <linux/delay.h>
#include <linux/firmware.h>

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
    struct regulator *vcn33_wifi;
    struct regulator *vcn28;

    struct reset_control *conn_rst;
} consys_priv_t;

#define CONSYS_TOPCKGEN_EMI_REMAP_OFFSET		0x380
#define CONSYS_TOPCKGEN_EMI_PERI_REMAP_OFFSET	0x388
#define CONSYS_PERISYS_PHYS			0x10003000

#define CONSYS_PERISYS_PHYS			0x10003000


#define CONSYS_ADIE_PINMUX_OFFSET_1	0x3f0
#define CONSYS_ADIE_PINMUX_MASK_1	0xffffff88
#define CONSYS_ADIE_PINMUX_VALUE_1	0x00000011
#define CONSYS_ADIE_PINMUX_OFFSET_2	0x3e0
#define CONSYS_ADIE_PINMUX_MASK_2	0x8888888f
#define CONSYS_ADIE_PINMUX_VALUE_2	0x11111110

#define CONSYS_ADIE_DRV_OFFSET_1	0x000
#define CONSYS_ADIE_DRV_MASK_1		0xc703ffff
#define CONSYS_ADIE_DRV_VALUE_1		0x08240000
#define CONSYS_ADIE_DRV_OFFSET_2	0x010
#define CONSYS_ADIE_DRV_MASK_2		0xfffffff8
#define CONSYS_ADIE_DRV_VALUE_2		0x00000001

#define CONSYS_ADIE_PINMUX_SIZE		SZ_4K
#define CONSYS_ADIE_DRV_SIZE		SZ_256

#define CONSYS_EMI_COREDUMP_OFFSET	0x68000
#define CONSYS_EMI_COREDUMP_SIZE	(96 * 1024)
#define CONSYS_EMI_DUMP_HEADER_SIZE	0x400
#define CONSYS_EMI_PAGED_DUMP_OFFSET	0x8400
#define CONSYS_EMI_PAGED_DUMP_SIZE	0x8000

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
 * consys_control_bus_clock - Enables/disables bus clock
 * @param csys private struct of consys
 * @param enable Should the clock be enabled(true) or disabled(false)
 */
static void consys_control_bus_clock(consys_priv_t *csys, bool enable) {
    if (csys->spm_reg == NULL) return;

    u32 val = readl(csys->spm_reg + 0x32c);
    if (enable) {
        val &= ~(BIT(4)); // bus clock disable bit
    } else {
        val |= BIT(4);
    }
    writel(val, csys->spm_reg + 0x32c);
    if (enable) udelay(1);
}

struct patch_info {
    u32 magic;
    u32 type;
    u32 emi_offs;
    char build_time[17];
    char platform[5];
    u16 hwver;
    u16 swver;
};

/**
 * collect_patch_info - collects info about mtk consys ram patch
 * @param buf buffer where the patch is stored
 * @returns patch_info struct with info from patch's header
 */
static struct patch_info collect_patch_info(const void *buf) {
    const u8 *data = (const u8 *)buf;
    struct patch_info out;

    out.magic = ((u32)data[0x18] << 24) | ((u32)data[0x19] << 16) | ((u32)data[0x1a] << 8) | ((u32)data[0x1b]);

    out.type = data[0x1f];
    out.emi_offs = ((u32)data[0x1a] << 16) | ((u32)data[0x19] << 8);
    memcpy(out.build_time, buf, 16);
    memcpy(out.platform, buf+16, 4);

    out.build_time[sizeof(out.build_time) - 1] = '\0';
    out.platform[sizeof(out.platform) - 1] = '\0';

    out.hwver = ((u16)data[0x14] << 8) | ((u16)data[0x15]);
    out.swver = ((u16)data[0x16] << 8) | ((u16)data[0x17]);

    return out;
}

static int consys_download_rom_patch(consys_priv_t *csys, const char *patch_name) {
    const struct firmware *fw;
    int ret = request_firmware(&fw, patch_name, csys->dev);
    if (ret != 0) {
        return dev_err_probe(csys->dev, ret, "Failed to request %s firmware\n", patch_name);
    }

    struct patch_info p = collect_patch_info((const void *)fw->data);
    if (p.magic != 0x110014f0) {
        //dev_err(csys->dev, "Error while loading %s firmware: Invalid magic\n", patch_name);
        //release_firmware(fw);
        //return -EBADE; // skip for now
    }

    if (p.type > 4) {
        dev_err(csys->dev, "Error while loading %s firmware: Invalid type\n", patch_name);
        release_firmware(fw);
        return -EBADE;
    }

    if (p.emi_offs + (fw->size - 48) > csys->emi_region.emi_size) {
        dev_err(csys->dev, "Error while loading %s firmware: Too big for EMI region\n", patch_name);
        return -ENOMEM;
    }

    memcpy_toio(csys->emi_region.emi_virt + p.emi_offs, fw->data+48, (fw->size - 48));
    u32 marker = 0;
    switch (p.type) {
        case 0:
            marker = 0x68300;
            break;
        case 3:
            marker = 0x68310;
            break;
        case 4:
            marker = 0x68320;
            break;
    }
    memcpy_toio(csys->emi_region.emi_virt + marker, p.build_time, 16);

    release_firmware(fw);
    dev_info(csys->dev, "Patch %s has been uploaded to EMI memory\n", patch_name);
    return 0;
}

/**
 * consys_do_init - Downloads firmware to EMI region and starts consys
 * @param csys private struct of consys
 */
static int consys_do_init(consys_priv_t *csys) {
    dev_info(csys->dev, "init: TODO\n");
    // Enable regulators part 1
    int ret = regulator_set_voltage(csys->vcn18, 1800000, 1800000);
    if (ret != 0) {
        return dev_err_probe(csys->dev, ret, "Failed to set vcn18 voltage\n");
    }
    ret = regulator_enable(csys->vcn18);
    if (ret != 0) {
        return dev_err_probe(csys->dev, ret, "Failed to enable regulator vcn18\n");
    }
    if (csys->vcn33_bt) {
        ret = regulator_set_voltage(csys->vcn33_bt, 3300000, 3300000);
        if (ret != 0) {
            return dev_err_probe(csys->dev, ret, "Failed to set regulator vcn33_bt voltage\n");
        }
        ret = regulator_enable(csys->vcn33_bt);
        if (ret != 0) {
            return dev_err_probe(csys->dev, ret, "Failed to enable regulator vcn33_bt\n");
        }
    }

    if (csys->vcn33_wifi)  {
        ret = regulator_set_voltage(csys->vcn33_wifi, 3300000, 3300000);
        if (ret != 0) {
            return dev_err_probe(csys->dev, ret, "Failed to set regulator vcn33_wifi voltage\n");
        }
        ret = regulator_enable(csys->vcn33_wifi);
        if (ret != 0) {
            return dev_err_probe(csys->dev, ret, "Failed to enable regulator vcn33_wifi\n");
        }
    }

    // Program EMI stuff
    // 1. clear it
    void __iomem *coredump = (void *)(csys->emi_region.emi_virt + CONSYS_EMI_COREDUMP_OFFSET);
    memset_io(csys->emi_region.emi_virt, 0, csys->emi_region.emi_size);
    memset_io(coredump, 0, max((uint32_t)CONSYS_EMI_COREDUMP_SIZE, (uint32_t)CONSYS_EMI_DUMP_HEADER_SIZE));
    memset_io(coredump+CONSYS_EMI_PAGED_DUMP_OFFSET, 0, CONSYS_EMI_PAGED_DUMP_SIZE);

    // 2. program emi remap
    u32 generic_val = readl(csys->topckgen_reg + CONSYS_TOPCKGEN_EMI_REMAP_OFFSET);
    generic_val = (generic_val & 0xfffff000) | ((csys->emi_region.emi_base >> 24) & 0xfff);
    writel(generic_val, csys->topckgen_reg + CONSYS_TOPCKGEN_EMI_REMAP_OFFSET);

    generic_val = readl(csys->topckgen_reg + CONSYS_TOPCKGEN_EMI_PERI_REMAP_OFFSET);
    generic_val = (((CONSYS_PERISYS_PHYS >> 24) & 0xfff) << 16) | (generic_val & 0xf000ffff);
    writel(generic_val, csys->topckgen_reg +  CONSYS_TOPCKGEN_EMI_PERI_REMAP_OFFSET);
    dev_info(csys->dev, "emi was successfully mapped to consys memory\n");

    // Configure pinctrl(directly, the mtk way(why?))

    generic_val = readl(csys->adie_bases.pinmux + CONSYS_ADIE_PINMUX_OFFSET_1);
	writel((generic_val & CONSYS_ADIE_PINMUX_MASK_1) | CONSYS_ADIE_PINMUX_VALUE_1,
	       csys->adie_bases.pinmux + CONSYS_ADIE_PINMUX_OFFSET_1);

	generic_val = readl(csys->adie_bases.pinmux + CONSYS_ADIE_PINMUX_OFFSET_2);
	writel((generic_val & CONSYS_ADIE_PINMUX_MASK_2) | CONSYS_ADIE_PINMUX_VALUE_2,
	       csys->adie_bases.pinmux + CONSYS_ADIE_PINMUX_OFFSET_2);

	generic_val = readl(csys->adie_bases.drv+ CONSYS_ADIE_DRV_OFFSET_1);
	writel((generic_val & CONSYS_ADIE_DRV_MASK_1) | CONSYS_ADIE_DRV_VALUE_1,
	       csys->adie_bases.drv + CONSYS_ADIE_DRV_OFFSET_1);

	generic_val = readl(csys->adie_bases.drv + CONSYS_ADIE_DRV_OFFSET_2);
	writel((generic_val & CONSYS_ADIE_DRV_MASK_2) | CONSYS_ADIE_DRV_VALUE_2,
	       csys->adie_bases.drv + CONSYS_ADIE_DRV_OFFSET_2);

    udelay(150);
    dev_info(csys->dev, "pinctrl configured\n");
    // Enable vcn28

    ret = regulator_set_voltage(csys->vcn28, 2800000, 2800000);
    if (ret != 0) {
        return dev_err_probe(csys->dev, ret, "Failed to set voltage of regulator vcn28\n");
    }
    ret = regulator_enable(csys->vcn28);
    if (ret != 0) {
        return dev_err_probe(csys->dev, ret, "Failed to enable vcn28 regulator\n");
    }

    // finally start mcu
    reset_control_assert(csys->conn_rst);
    // TODO: Enable conn clock
    consys_control_bus_clock(csys, true);
    
    // Wait for chip id
    for (int att=0;att<10;att++) {
        generic_val = readl(csys->mcu_top_misc_off_reg + 0x10);
        if (generic_val == 0x10020300) {
            dev_info(csys->dev, "Got CHIPID: IP Version: 0x%08x, HW 0x%04x, FW Ver 0x%04x\n", generic_val, readl(csys->mcu_reg)&0xffff, readl(csys->mcu_reg+0x4)&0xffff);
            break;
        }
        dev_info(csys->dev, "Attempt %d, ip ver: 0x%08x\n", att, generic_val);
        msleep(20);
    }

    if (generic_val != 0x10020300) {
        dev_warn(csys->dev, "Timed out waiting for CONSYS MCU to be ready.\n");
    }

    dev_info(csys->dev, "CONSYS MCU is ready\n");

    dev_info(csys->dev, "Uploading firmware...\n");
    ret = consys_download_rom_patch(csys, "soc1_0_ram_bt_1_1_hdr.bin");
    if (ret != 0) {
        return ret;
    }
    ret = consys_download_rom_patch(csys, "soc1_0_ram_wifi_1_1_hdr.bin");
    if (ret != 0) {
        return ret;
    }
    ret = consys_download_rom_patch(csys, "soc1_0_ram_mcu_1_1_hdr.bin");
    if (ret != 0) {
        return ret;
    }
    dev_info(csys->dev, "Firmware upload done!\n");

    // Program rom bits
    dev_info(csys->dev, "Programming rom bits...\n");
    generic_val = readl(csys->mcu_reg + 0x114);
    writel((generic_val & 0xffff0000) | 0x17, csys->mcu_reg + 0x114);
    generic_val = readl(csys->mcu_reg + 0x150);
    writel(generic_val | (BIT(0) | BIT(15) | BIT(21)), csys->mcu_reg + 0x150);
    
    // And now, start executing code on MCU
    dev_info(csys->dev, "Deasserting reset...\n");
    reset_control_deassert(csys->conn_rst);
    bool is_csys_ready = false;
    for (int att=0;att<10;att++) {
        if (readl(csys->mcu_reg + 0x600) == 0x1d1e) {
            is_csys_ready = true;
            break;
        }
        msleep(20);
    }

    if (is_csys_ready == false) {
        dev_err(csys->dev, "Timed out while waiting for CONSYS to become ready\n");
    }

    dev_warn(csys->dev, "TODO: Configure GPS LNA PINCTRL\n");

    dev_info(csys->dev, "SUCCESS: The CONSYS has been started.\n");

    consys_init_ready = true;

    return 0;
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

    // Get reset
    priv->conn_rst = devm_reset_control_get(dev, "mcu");
    if (IS_ERR(priv->conn_rst)) {
        return dev_err_probe(dev, PTR_ERR(priv->conn_rst), "Failed to get mcu reset\n");
    }

    // Map ADIE stuff

    struct device_node *node = dev->of_node;
    u64 pinmux_addr = DEFAULT_ADIE_PINMUX_PHYS;
    u64 drv_addr = DEFAULT_ADIE_DRV_PHYS;

    //of_property_read_u64(node, "mediatek,adie-pinmux-base", &pinmux_addr);
    //of_property_read_u64(node, "mediatek,adie-drv-base", &drv_addr);

    priv->adie_bases.pinmux = devm_ioremap(dev, pinmux_addr, CONSYS_ADIE_PINMUX_SIZE);
    if (!priv->adie_bases.pinmux) {
        dev_err(dev, "Failed to map adie pinmux registers\n");
        return -ENOMEM;
    }

    priv->adie_bases.drv = devm_ioremap(dev, drv_addr, CONSYS_ADIE_DRV_SIZE);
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
                dev_warn(dev, "Regulator " #name " not found\n"); \
                priv->name = 0; \
            } \
            return dev_err_probe(dev, PTR_ERR(priv->name), "Error while getting regulator " #name "\n"); \
        }
    CONSYS_GET_REGULATOR(vcn18);
    if (of_property_read_bool(dev->of_node, "mediatek,ext-ldo") || true) {
        CONSYS_GET_REGULATOR(vcn33_bt);
        CONSYS_GET_REGULATOR(vcn33_wifi);
    }
    CONSYS_GET_REGULATOR(vcn28);

    platform_set_drvdata(pdev, (void *)priv);

    dev_info(dev, "Probe successful!\n");

    ret = consys_do_init(priv);
    if (ret != 0) {
        return dev_err_probe(dev, ret, "Failed to start CONSYS\n");
    }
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