// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 CAMSV support
 *
 * The MT6765 CAMSV has one register window per instance and a frame buffer
 * controller (FBC) that is fed with buffer addresses through
 * FBC_IMGO_ENQ_ADDR, like the MT8183 CAMSV. The register layout below comes
 * from the MT6765 vendor kernel (camera_isp.c), the programming sequence from
 * the MT8183 CAMSV driver of the MediaTek BSP.
 *
 * The FBC takes the address for a frame when the previous frame starts, so
 * two addresses are always queued: the frame being written and the next one.
 * It does not stop the DMA when it runs out of addresses (the frame goes to
 * address 0), so a scratch buffer fills a slot when userspace has no buffer
 * queued, and that frame is dropped.
 *
 * Copyright (c) 2020 BayLibre
 * Copyright (c) 2022 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>

#include "mtk_camsv.h"
static atomic_t camsv_err_dumps = ATOMIC_INIT(0);

/* CAMSV top */
#define MT6765_CAMSV_MODULE_EN			0x0010
#define MT6765_CAMSV_MODULE_EN_TG_EN		BIT(0)
#define MT6765_CAMSV_MODULE_EN_PAK_EN		BIT(2)
#define MT6765_CAMSV_MODULE_EN_PAK_SEL		BIT(3)
#define MT6765_CAMSV_MODULE_EN_IMGO_EN		BIT(4)
#define MT6765_CAMSV_MODULE_EN_DB_EN		BIT(30)
#define MT6765_CAMSV_FMT_SEL			0x0014
#define MT6765_CAMSV_FMT_SEL_RAW8		0x0
#define MT6765_CAMSV_FMT_SEL_RAW10		0x1
#define MT6765_CAMSV_FMT_SEL_RAW12		0x2
#define MT6765_CAMSV_INT_EN			0x0018
#define MT6765_CAMSV_INT_STATUS			0x001c
#define MT6765_CAMSV_SW_CTL			0x0020
#define MT6765_CAMSV_SW_CTL_IMGO_RST_TRIG	BIT(0)
#define MT6765_CAMSV_SW_CTL_IMGO_RST_ST		BIT(1)
#define MT6765_CAMSV_SW_CTL_SW_RST		BIT(2)
#define MT6765_CAMSV_IMGO_FBC			0x002c
#define MT6765_CAMSV_IMGO_FBC_RCNT_INC		BIT(0)
#define MT6765_CAMSV_CLK_EN			0x0030
#define MT6765_CAMSV_CLK_EN_TG_DP		BIT(0)
#define MT6765_CAMSV_CLK_EN_PAK_DP		BIT(2)
#define MT6765_CAMSV_CLK_EN_DMA_DP		BIT(15)
#define MT6765_CAMSV_PAK			0x004c
#define MT6765_CAMSV_PAK_RAW8			0x10
#define MT6765_CAMSV_PAK_RAW10			0x11
#define MT6765_CAMSV_PAK_RAW12			0x12

/* Frame buffer controller */
#define MT6765_CAMSV_FBC_IMGO_CTL1		0x0110
#define MT6765_CAMSV_FBC_IMGO_CTL1_FBC_EN	BIT(15)
#define MT6765_CAMSV_FBC_IMGO_CTL1_FBC_MODE	BIT(16)
#define MT6765_CAMSV_FBC_IMGO_CTL2		0x0114
#define MT6765_CAMSV_FBC_IMGO_ENQ_ADDR		0x0118
#define MT6765_CAMSV_FBC_IMGO_CUR_ADDR		0x011c

/* IMGO DMA */
#define MT6765_CAMSV_DMA_SOFT_RSTSTAT		0x0200
#define MT6765_CAMSV_DMA_SOFT_RESET		0x0210
#define MT6765_CAMSV_SPECIAL_FUN_EN		0x0218
#define MT6765_CAMSV_IMGO_BASE_ADDR		0x0220
/* Per-frame header DMA on the IMGO port, enabled out of reset */
#define MT6765_CAMSV_DMA_FRAME_HEADER_EN	0x0e00
#define MT6765_CAMSV_IMGO_OFST_ADDR		0x0228
#define MT6765_CAMSV_IMGO_XSIZE			0x0230
#define MT6765_CAMSV_IMGO_YSIZE			0x0234
#define MT6765_CAMSV_IMGO_STRIDE		0x0238
#define MT6765_CAMSV_IMGO_STRIDE_RAW		0x01030000
#define MT6765_CAMSV_IMGO_CON			0x023c
#define MT6765_CAMSV_IMGO_CON2			0x0240
#define MT6765_CAMSV_IMGO_CON3			0x0244
#define MT6765_CAMSV_IMGO_CROP			0x0248
#define MT6765_CAMSV_DMA_ERR_CTRL		0x0440
#define MT6765_CAMSV_IMGO_ERR_STAT		0x0444

/* Timing generator */
#define MT6765_CAMSV_TG_SEN_MODE		0x0500
#define MT6765_CAMSV_TG_SEN_MODE_CMOS_EN	BIT(0)
#define MT6765_CAMSV_TG_SEN_MODE_DBL_DATA_BUS	BIT(1)
#define MT6765_CAMSV_TG_SEN_MODE_TIME_STP_EN	BIT(16)
#define MT6765_CAMSV_TG_VF_CON			0x0504
#define MT6765_CAMSV_TG_VF_CON_VFDATA_EN	BIT(0)
#define MT6765_CAMSV_TG_SEN_GRAB_PXL		0x0508
#define MT6765_CAMSV_TG_SEN_GRAB_LIN		0x050c
#define MT6765_CAMSV_TG_PATH_CFG		0x0510
#define MT6765_CAMSV_TG_PATH_CFG_YUV_U2S_DIS	BIT(12)
#define MT6765_CAMSV_TG_SOF_CNT		0x0520
#define MT6765_CAMSV_TG_SOT_CNT		0x0524
#define MT6765_CAMSV_TG_EOT_CNT		0x0528
#define MT6765_CAMSV_TG_DAT_NO			0x0530
#define MT6765_CAMSV_TG_FRM_CNT_ST		0x0534
#define MT6765_CAMSV_TG_FRMSIZE_ST		0x0538
#define MT6765_CAMSV_TG_INTER_ST		0x053c

/* Interrupts */
#define MT6765_CAMSV_IRQ_TG_ERR			BIT(4)
#define MT6765_CAMSV_IRQ_TG_GBERR		BIT(5)
#define MT6765_CAMSV_IRQ_DROP			BIT(6)
#define MT6765_CAMSV_IRQ_SOF			BIT(7)
#define MT6765_CAMSV_IRQ_HW_PASS1_DON		BIT(10)
#define MT6765_CAMSV_IRQ_IMGO_ERR		BIT(16)
#define MT6765_CAMSV_IRQ_IMGO_OVERR		BIT(17)
#define MT6765_CAMSV_IRQ_SW_PASS1_DON		BIT(20)

#define MT6765_CAMSV_IRQ_ERR \
	(MT6765_CAMSV_IRQ_TG_ERR | MT6765_CAMSV_IRQ_TG_GBERR | \
	 MT6765_CAMSV_IRQ_IMGO_ERR | MT6765_CAMSV_IRQ_IMGO_OVERR)

#define MT6765_CAMSV_IRQ_MASK \
	(MT6765_CAMSV_IRQ_SOF | MT6765_CAMSV_IRQ_HW_PASS1_DON | \
	 MT6765_CAMSV_IRQ_SW_PASS1_DON | MT6765_CAMSV_IRQ_ERR)

/* Error interrupts in a row, with no frame between, before they are masked */
#define MT6765_CAMSV_ERR_BURST_MAX		64
/* Restarts in a row with no frame after them before the stream is left stopped */
#define MT6765_CAMSV_RECOVER_MAX		3

/* IMGO address width, used when the port is not behind the M4U. */
#define MT6765_CAMSV_DMA_BITS			32
/* DMA FIFO depth and burst length, priority thresholds */
#define MT6765_CAMSV_IMGO_CON_VAL		0x80000080
#define MT6765_CAMSV_IMGO_CON2_VAL		0x00020002
#define MT6765_CAMSV_IMGO_CON3_VAL		0x00020002

#define MTK_CAMSV_AUTOSUSPEND_DELAY_MS		100

void mtk_seninf_dump_status(struct device *dev);

static u32 mt6765_camsv_read(struct mtk_cam_dev *cam_dev, u32 reg)
{
	return readl(cam_dev->regs + reg);
}

static void mt6765_camsv_write(struct mtk_cam_dev *cam_dev, u32 reg, u32 value)
{
	writel(value, cam_dev->regs + reg);
}

static void mt6765_camsv_set(struct mtk_cam_dev *cam_dev, u32 reg, u32 bits)
{
	mt6765_camsv_write(cam_dev, reg, mt6765_camsv_read(cam_dev, reg) | bits);
}

static void mt6765_camsv_clr(struct mtk_cam_dev *cam_dev, u32 reg, u32 bits)
{
	mt6765_camsv_write(cam_dev, reg, mt6765_camsv_read(cam_dev, reg) & ~bits);
}

/*
 * Queue the oldest buffer not yet given to the hardware, or the scratch
 * buffer. The slots take buf_list entries in order, so that buffer is the
 * entry after the ones in the slots. Must be called with buf_list_lock held.
 */
static void mt6765_camsv_enqueue(struct mtk_cam_dev *cam_dev)
{
	struct mtk_cam_dev_buffer *buf, *next = NULL;
	unsigned int queued = 0, i;
	dma_addr_t daddr;

	for (i = 0; i < cam_dev->hw_num_slots; i++)
		if (cam_dev->hw_slots[i])
			queued++;

	list_for_each_entry(buf, &cam_dev->buf_list, list) {
		if (!queued--) {
			next = buf;
			break;
		}
	}

	if (!next && !cam_dev->scratch_daddr) {
		/*
		 * No queued buffer and no scratch target: stop at the frame
		 * boundary instead of letting the DMA write to address 0.
		 * The frame already in flight still lands in its slot.
		 */
		mt6765_camsv_clr(cam_dev, MT6765_CAMSV_TG_VF_CON,
				 MT6765_CAMSV_TG_VF_CON_VFDATA_EN);
		return;
	}

	daddr = next ? next->daddr : cam_dev->scratch_daddr;
	if (upper_32_bits(daddr)) {
		/*
		 * FBC_IMGO_ENQ_ADDR is 32 bits wide: an address above 4 GB is
		 * truncated, the write DMA faults (IMGO_ERR_STAT bit 2) and
		 * the frame never completes.  Pause at the frame boundary and
		 * leave the buffer queued until a usable one is provided.
		 */
		dev_err_ratelimited(cam_dev->dev,
				    "enq addr %pad above 4 GB, stream paused\n",
				    &daddr);
		mt6765_camsv_clr(cam_dev, MT6765_CAMSV_TG_VF_CON,
				 MT6765_CAMSV_TG_VF_CON_VFDATA_EN);
		return;
	}
	cam_dev->hw_slots[cam_dev->hw_num_slots++] = next;

	mt6765_camsv_write(cam_dev, MT6765_CAMSV_FBC_IMGO_ENQ_ADDR,
			   lower_32_bits(daddr));
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_FBC,
			   MT6765_CAMSV_IMGO_FBC_RCNT_INC);
}

int mtk_camsv_prepare(struct mtk_cam_dev *cam_dev, u32 bpl, u32 height)
{
	cam_dev->scratch_size = PAGE_ALIGN((size_t)bpl * height);
	cam_dev->scratch = dma_alloc_attrs(cam_dev->dev, cam_dev->scratch_size,
					   &cam_dev->scratch_daddr, GFP_KERNEL,
					   DMA_ATTR_NO_KERNEL_MAPPING);
	dev_info(cam_dev->dev, "scratch=%pad size=%zu\n",
		 &cam_dev->scratch_daddr, cam_dev->scratch_size);
	if (cam_dev->scratch && upper_32_bits(cam_dev->scratch_daddr)) {
		dev_err(cam_dev->dev,
			"scratch %pad above 4 GB, dropping it\n",
			&cam_dev->scratch_daddr);
		dma_free_attrs(cam_dev->dev, cam_dev->scratch_size,
			       cam_dev->scratch, cam_dev->scratch_daddr,
			       DMA_ATTR_NO_KERNEL_MAPPING);
		cam_dev->scratch = NULL;
		cam_dev->scratch_daddr = 0;
	}
	if (!cam_dev->scratch) {
		/*
		 * The scratch buffer only absorbs frames arriving with no
		 * userspace buffer queued. CAMSV uses physical DMA here, so
		 * on a fragmented CMA area another full frame can fail to
		 * allocate even though capture itself can proceed; keep
		 * streaming and let mt6765_camsv_enqueue() pause at the frame
		 * boundary when the queue runs dry.
		 */
		cam_dev->scratch_daddr = 0;
		dev_warn_once(cam_dev->dev,
			      "no scratch buffer, pausing when the queue runs dry\n");
	}
	return 0;
}

void mtk_camsv_unprepare(struct mtk_cam_dev *cam_dev)
{
	if (cam_dev->scratch) {
		dma_free_attrs(cam_dev->dev, cam_dev->scratch_size,
			       cam_dev->scratch, cam_dev->scratch_daddr,
			       DMA_ATTR_NO_KERNEL_MAPPING);
		cam_dev->scratch = NULL;
	}
}

static void mt6765_camsv_dump_regs(struct mtk_cam_dev *cam_dev,
				   const char *tag, u32 status, bool err);

void mtk_camsv_setup(struct mtk_cam_dev *cam_dev, unsigned int count,
		     u32 w, u32 h, u32 bpl,
		     const struct mtk_cam_format_info *fmtinfo)
{
	u32 module_en = MT6765_CAMSV_MODULE_EN_PAK_EN;
	u32 tg_sen_mode = MT6765_CAMSV_TG_SEN_MODE_TIME_STP_EN |
			  MT6765_CAMSV_TG_SEN_MODE_DBL_DATA_BUS;
	unsigned long flags;
	u32 fmt_sel, pak, clk_en;
	struct mtk_cam_dev_buffer *first;
	dma_addr_t daddr;
	u32 tmp;
	int ret;

	/* CAMSV internal clocks must run before reset/FBC enqueue. */
	clk_en = MT6765_CAMSV_CLK_EN_TG_DP | MT6765_CAMSV_CLK_EN_DMA_DP;
	if (fmtinfo->bpp <= 12)
		clk_en |= MT6765_CAMSV_CLK_EN_PAK_DP;
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_CLK_EN, clk_en);

	switch (fmtinfo->bpp) {
	case 8:
		fmt_sel = MT6765_CAMSV_FMT_SEL_RAW8;
		pak = MT6765_CAMSV_PAK_RAW8;
		break;
	case 10:
		fmt_sel = MT6765_CAMSV_FMT_SEL_RAW10;
		pak = MT6765_CAMSV_PAK_RAW10;
		break;
	default:
		fmt_sel = MT6765_CAMSV_FMT_SEL_RAW12;
		pak = MT6765_CAMSV_PAK_RAW12;
		break;
	}

	/* Reset the CAMSV and its IMGO DMA */
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_SW_CTL,
			   MT6765_CAMSV_SW_CTL_SW_RST);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_SW_CTL, 0);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_SW_CTL,
			   MT6765_CAMSV_SW_CTL_IMGO_RST_TRIG);
	ret = readl_poll_timeout_atomic(cam_dev->regs + MT6765_CAMSV_SW_CTL,
					tmp, tmp == (MT6765_CAMSV_SW_CTL_IMGO_RST_TRIG |
						     MT6765_CAMSV_SW_CTL_IMGO_RST_ST),
					10, 1000);
	if (ret)
		dev_warn(cam_dev->dev, "IMGO reset timeout, SW_CTL 0x%08x\n",
			 tmp);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_SW_CTL, 0);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_SPECIAL_FUN_EN, 0);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_DMA_ERR_CTRL, BIT(0));
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_ERR_STAT, 0xffffffff);

	/* Reading the status clears it */
	mt6765_camsv_read(cam_dev, MT6765_CAMSV_INT_STATUS);
	cam_dev->err_burst = 0;
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_INT_EN,
			   MT6765_CAMSV_IRQ_MASK);

	/* Program the timing generator after the reset. */
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_TG_SEN_MODE, tg_sen_mode);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_TG_SEN_GRAB_PXL,
			   (w * fmtinfo->w_factor) << 16U);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_TG_SEN_GRAB_LIN, h << 16U);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_TG_PATH_CFG,
			   MT6765_CAMSV_TG_PATH_CFG_YUV_U2S_DIS);

	mt6765_camsv_write(cam_dev, MT6765_CAMSV_MODULE_EN,
			   MT6765_CAMSV_MODULE_EN_DB_EN |
			   MT6765_CAMSV_MODULE_EN_TG_EN | module_en);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_FMT_SEL, fmt_sel);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_PAK, pak);

	/* FBC in buffer address enqueue mode */
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_FBC_IMGO_CTL1, 0);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_FBC_IMGO_CTL1,
			   MT6765_CAMSV_FBC_IMGO_CTL1_FBC_MODE);

	/* No frame headers: their address would be 0. */
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_DMA_FRAME_HEADER_EN, 0);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_OFST_ADDR, 0);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_CROP, 0);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_XSIZE, bpl - 1U);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_YSIZE, h - 1U);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_STRIDE,
			   MT6765_CAMSV_IMGO_STRIDE_RAW | bpl);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_CON,
			   MT6765_CAMSV_IMGO_CON_VAL);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_CON2,
			   MT6765_CAMSV_IMGO_CON2_VAL);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_CON3,
			   MT6765_CAMSV_IMGO_CON3_VAL);

	/*
	 * Seed the IMGO base address with the first buffer that is about to
	 * be queued (or the scratch one).  FBC queue mode replaces the base
	 * at each frame start, but at reset it is zero and any write with a
	 * zero base targets physical address 0 and raises the IMGO error.
	 */
	spin_lock_irqsave(&cam_dev->buf_list_lock, flags);
	first = list_first_entry_or_null(&cam_dev->buf_list,
					 struct mtk_cam_dev_buffer, list);
	daddr = first ? first->daddr : cam_dev->scratch_daddr;
	spin_unlock_irqrestore(&cam_dev->buf_list_lock, flags);
	if (daddr && !upper_32_bits(daddr))
		mt6765_camsv_write(cam_dev, MT6765_CAMSV_IMGO_BASE_ADDR,
				   lower_32_bits(daddr));

	/* CMOS_EN first */
	mt6765_camsv_set(cam_dev, MT6765_CAMSV_TG_SEN_MODE,
			 MT6765_CAMSV_TG_SEN_MODE_CMOS_EN);

	/*
	 * then FBC_EN with FBC_MODE (buffer address queue mode).
	 * Bit 22 stays clear: MT6765 FBC_CTRL_1 has reserved bits
	 * at [21:23] (FBC_NUM[5:0], FBC_EN[15], FBC_MODE[16],
	 * LOCK_EN[17], DROP_TIMING[20], SUB_RATIO[31:24]).
	 */
	mt6765_camsv_set(cam_dev, MT6765_CAMSV_FBC_IMGO_CTL1,
			 MT6765_CAMSV_FBC_IMGO_CTL1_FBC_EN);

	/* finally IMGO_EN */
	mt6765_camsv_set(cam_dev, MT6765_CAMSV_MODULE_EN,
			 MT6765_CAMSV_MODULE_EN_IMGO_EN);

	/* Queue the first frame and the one after it. */
	spin_lock_irqsave(&cam_dev->buf_list_lock, flags);
	cam_dev->hw_active = true;
	cam_dev->hw_num_slots = 0;
	mt6765_camsv_enqueue(cam_dev);
	mt6765_camsv_enqueue(cam_dev);
	spin_unlock_irqrestore(&cam_dev->buf_list_lock, flags);

	dev_info(cam_dev->dev,
		 "setup: w=%u h=%u bpl=%u bpp=%u w_factor=%u xsize=%u ysize=%u stride=0x%08x\n",
		 w, h, bpl, fmtinfo->bpp, fmtinfo->w_factor, bpl - 1U, h - 1U,
		 (u32)(MT6765_CAMSV_IMGO_STRIDE_RAW | bpl));
	mt6765_camsv_dump_regs(cam_dev, "setup", 0, false);
}

void mtk_camsv_buf_queue(struct mtk_cam_dev *cam_dev,
			 struct mtk_cam_dev_buffer *buf, bool streaming)
{
	unsigned long flags;

	/* The hardware takes it when a slot frees up, in the frame-done IRQ. */
	spin_lock_irqsave(&cam_dev->buf_list_lock, flags);
	list_add_tail(&buf->list, &cam_dev->buf_list);
	if (streaming && cam_dev->hw_active && !cam_dev->scratch_daddr &&
	    cam_dev->hw_num_slots < 2) {
		/* Resume a stream paused in the frame-done IRQ for lack of buffers. */
		mt6765_camsv_enqueue(cam_dev);
		mt6765_camsv_set(cam_dev, MT6765_CAMSV_TG_VF_CON,
				 MT6765_CAMSV_TG_VF_CON_VFDATA_EN);
	}
	spin_unlock_irqrestore(&cam_dev->buf_list_lock, flags);
}

void mtk_camsv_stream_on(struct mtk_cam_dev *cam_dev)
{
	const struct mtk_cam_format_info *fmtinfo = cam_dev->vdev.fmtinfo;
	u32 clk_en = MT6765_CAMSV_CLK_EN_TG_DP | MT6765_CAMSV_CLK_EN_DMA_DP;

	if (fmtinfo->bpp <= 12)
		clk_en |= MT6765_CAMSV_CLK_EN_PAK_DP;

	mt6765_camsv_write(cam_dev, MT6765_CAMSV_CLK_EN, clk_en);
	mt6765_camsv_set(cam_dev, MT6765_CAMSV_TG_VF_CON,
			 MT6765_CAMSV_TG_VF_CON_VFDATA_EN);
}

static void mt6765_camsv_quiesce(struct mtk_cam_dev *cam_dev)
{
	mt6765_camsv_clr(cam_dev, MT6765_CAMSV_TG_VF_CON,
			 MT6765_CAMSV_TG_VF_CON_VFDATA_EN);
	mt6765_camsv_clr(cam_dev, MT6765_CAMSV_TG_SEN_MODE,
			 MT6765_CAMSV_TG_SEN_MODE_CMOS_EN);
	mt6765_camsv_write(cam_dev, MT6765_CAMSV_INT_EN, 0);
	mt6765_camsv_clr(cam_dev, MT6765_CAMSV_MODULE_EN,
			 MT6765_CAMSV_MODULE_EN_IMGO_EN);
	mt6765_camsv_clr(cam_dev, MT6765_CAMSV_FBC_IMGO_CTL1,
			 MT6765_CAMSV_FBC_IMGO_CTL1_FBC_EN);
}

void mtk_camsv_stream_off(struct mtk_cam_dev *cam_dev)
{
	unsigned long flags;

	/* No restart from here on, and none left running: it would stream */
	spin_lock_irqsave(&cam_dev->buf_list_lock, flags);
	cam_dev->hw_active = false;
	spin_unlock_irqrestore(&cam_dev->buf_list_lock, flags);
	cancel_work_sync(&cam_dev->recover_work);

	mt6765_camsv_quiesce(cam_dev);

	spin_lock_irqsave(&cam_dev->buf_list_lock, flags);
	cam_dev->hw_active = false;
	cam_dev->hw_num_slots = 0;
	cam_dev->recover_fails = 0;
	spin_unlock_irqrestore(&cam_dev->buf_list_lock, flags);

	synchronize_irq(cam_dev->irq);
}

void mtk_camsv_resume(struct mtk_cam_dev *cam_dev)
{
	const struct v4l2_pix_format_mplane *fmt = &cam_dev->vdev.format;

	/* The CAM power domain was off, program everything again. */
	mtk_camsv_setup(cam_dev, 0, fmt->width, fmt->height,
			fmt->plane_fmt[0].bytesperline, cam_dev->vdev.fmtinfo);
	mtk_camsv_stream_on(cam_dev);
}

static void mt6765_camsv_dump_regs(struct mtk_cam_dev *cam_dev,
				   const char *tag, u32 status, bool err)
{
	struct device *dev = cam_dev->dev;
	u32 frm_cnt = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_FRM_CNT_ST);
	u32 frm_size = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_FRMSIZE_ST);
	u32 inter = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_INTER_ST);
	u32 int_en = mt6765_camsv_read(cam_dev, MT6765_CAMSV_INT_EN);
	u32 err_stat = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_ERR_STAT);
	u32 dma_ctl = mt6765_camsv_read(cam_dev, MT6765_CAMSV_DMA_ERR_CTRL);
	u32 fbc1 = mt6765_camsv_read(cam_dev, MT6765_CAMSV_FBC_IMGO_CTL1);
	u32 fbc2 = mt6765_camsv_read(cam_dev, MT6765_CAMSV_FBC_IMGO_CTL2);
	u32 enq = mt6765_camsv_read(cam_dev, MT6765_CAMSV_FBC_IMGO_ENQ_ADDR);
	u32 cur = mt6765_camsv_read(cam_dev, MT6765_CAMSV_FBC_IMGO_CUR_ADDR);
	u32 base = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_BASE_ADDR);
	u32 ofst = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_OFST_ADDR);
	u32 xsize = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_XSIZE);
	u32 ysize = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_YSIZE);
	u32 stride = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_STRIDE);
	u32 con = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_CON);
	u32 con2 = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_CON2);
	u32 con3 = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_CON3);
	u32 crop = mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_CROP);
	u32 sen_mode = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_SEN_MODE);
	u32 vf_con = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_VF_CON);
	u32 grab_pxl = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_SEN_GRAB_PXL);
	u32 grab_lin = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_SEN_GRAB_LIN);
	u32 path = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_PATH_CFG);
	u32 mod_en = mt6765_camsv_read(cam_dev, MT6765_CAMSV_MODULE_EN);
	u32 fmt = mt6765_camsv_read(cam_dev, MT6765_CAMSV_FMT_SEL);
	u32 pak = mt6765_camsv_read(cam_dev, MT6765_CAMSV_PAK);
	u32 clk_en = mt6765_camsv_read(cam_dev, MT6765_CAMSV_CLK_EN);
	u32 sw_ctl = mt6765_camsv_read(cam_dev, MT6765_CAMSV_SW_CTL);
	u32 dma_rst = mt6765_camsv_read(cam_dev, MT6765_CAMSV_DMA_SOFT_RSTSTAT);
	u32 special = mt6765_camsv_read(cam_dev, MT6765_CAMSV_SPECIAL_FUN_EN);
	u32 sof = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_SOF_CNT);
	u32 sot = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_SOT_CNT);
	u32 eot = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_EOT_CNT);
	u32 dat_no = mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_DAT_NO);

	/* Cap the register dump so the dmesg ring survives the error storm. */
	atomic_inc(&camsv_err_dumps);
	if (err && atomic_read(&camsv_err_dumps) > 3) {
		if (atomic_read(&camsv_err_dumps) == 5)
			dev_err(dev, "%s: further error dumps suppressed\n", tag);
		return;
	}
	if (err) {
		dev_err(dev, "%s: INT_STATUS=0x%08x INT_EN=0x%08x TG_FRM_CNT_ST=0x%08x TG_FRMSIZE_ST=0x%08x TG_INTER_ST=0x%08x IMGO_ERR_STAT=0x%08x DMA_ERR_CTRL=0x%08x\n",
			tag, status, int_en, frm_cnt, frm_size, inter, err_stat, dma_ctl);
		dev_err(dev, "%s: FBC_IMGO_CTL1=0x%08x CTL2=0x%08x ENQ_ADDR=0x%08x CUR_ADDR=0x%08x IMGO_BASE=0x%08x OFST=0x%08x XSIZE=0x%08x YSIZE=0x%08x STRIDE=0x%08x\n",
			tag, fbc1, fbc2, enq, cur, base, ofst, xsize, ysize, stride);
		dev_err(dev, "%s: IMGO_CON=0x%08x CON2=0x%08x CON3=0x%08x CROP=0x%08x TG_SEN_MODE=0x%08x TG_VF_CON=0x%08x GRAB_PXL=0x%08x GRAB_LIN=0x%08x PATH_CFG=0x%08x\n",
			tag, con, con2, con3, crop, sen_mode, vf_con, grab_pxl, grab_lin, path);
		dev_err(dev, "%s: MODULE_EN=0x%08x FMT_SEL=0x%08x PAK=0x%08x CLK_EN=0x%08x SW_CTL=0x%08x err_burst=%u slots=%u active=%d\n",
			tag, mod_en, fmt, pak, clk_en, sw_ctl, cam_dev->err_burst,
			cam_dev->hw_num_slots, cam_dev->hw_active);
		dev_err(dev, "%s: TG_SOF_CNT=%u TG_SOT_CNT=%u TG_EOT_CNT=%u TG_DAT_NO=%u DMA_SOFT_RSTSTAT=0x%08x SPECIAL_FUN_EN=0x%08x\n",
			tag, sof, sot, eot, dat_no, dma_rst, special);
		mtk_seninf_dump_status(dev);
	} else {
		dev_info(dev, "%s: INT_EN=0x%08x TG_FRMSIZE_ST=0x%08x TG_INTER_ST=0x%08x IMGO_ERR_STAT=0x%08x FBC1=0x%08x FBC2=0x%08x ENQ=0x%08x CUR=0x%08x BASE=0x%08x OFST=0x%08x XSIZE=0x%08x YSIZE=0x%08x STRIDE=0x%08x\n",
			 tag, int_en, frm_size, inter, err_stat, fbc1, fbc2, enq,
			 cur, base, ofst, xsize, ysize, stride);
		dev_info(dev, "%s: CON=0x%08x CON2=0x%08x CON3=0x%08x TG_SEN_MODE=0x%08x TG_VF_CON=0x%08x GRAB_PXL=0x%08x GRAB_LIN=0x%08x PATH_CFG=0x%08x MODULE_EN=0x%08x FMT_SEL=0x%08x PAK=0x%08x CLK_EN=0x%08x SW_CTL=0x%08x slots=%u\n",
			 tag, con, con2, con3, sen_mode, vf_con, grab_pxl, grab_lin,
			 path, mod_en, fmt, pak, clk_en, sw_ctl, cam_dev->hw_num_slots);
	}
}

static irqreturn_t mt6765_camsv_isr(int irq, void *data)
{
	struct mtk_cam_dev *cam_dev = data;
	struct mtk_cam_dev_buffer *buf = NULL;
	u32 status;

	status = mt6765_camsv_read(cam_dev, MT6765_CAMSV_INT_STATUS);
	if (!status)
		return IRQ_NONE;

	if (status & MT6765_CAMSV_IRQ_ERR) {
		dev_err_ratelimited(cam_dev->dev,
				    "irq error 0x%08x, frame size 0x%08x, IMGO err 0x%08x\n",
				    status,
				    mt6765_camsv_read(cam_dev, MT6765_CAMSV_TG_FRMSIZE_ST),
				    mt6765_camsv_read(cam_dev, MT6765_CAMSV_IMGO_ERR_STAT));
	}

	/*
	 * An IMGO overrun can stay asserted: the status reads back set at once
	 * and the level interrupt fires without end, 32 million times in the
	 * 44 seconds before the soft lockup watchdog gave up on the CPU. Errors
	 * that keep coming with no frame start between them are masked, and
	 * the stream is restarted from a work item.
	 */
	if (status & (MT6765_CAMSV_IRQ_SOF | MT6765_CAMSV_IRQ_SW_PASS1_DON)) {
		cam_dev->err_burst = 0;
	} else if (status & MT6765_CAMSV_IRQ_ERR) {
		cam_dev->err_burst++;
		if (cam_dev->err_burst == 1)
			mt6765_camsv_dump_regs(cam_dev, "irq-err", status, true);
		if (cam_dev->err_burst == MT6765_CAMSV_ERR_BURST_MAX) {
			mt6765_camsv_write(cam_dev, MT6765_CAMSV_INT_EN,
					   MT6765_CAMSV_IRQ_MASK & ~MT6765_CAMSV_IRQ_ERR);
			dev_err_ratelimited(cam_dev->dev,
					    "error interrupt 0x%08x stuck, masked, restarting the stream\n",
					    status);
			schedule_work(&cam_dev->recover_work);
		}
	}

	/* A frame was written to the buffer owned by the hardware. */
	if (status & MT6765_CAMSV_IRQ_SW_PASS1_DON) {
		spin_lock(&cam_dev->buf_list_lock);
		if (cam_dev->hw_active && cam_dev->hw_num_slots) {
			/* NULL: the frame went to the scratch buffer. */
			buf = cam_dev->hw_slots[0];
			cam_dev->hw_slots[0] = cam_dev->hw_slots[1];
			cam_dev->hw_num_slots--;
			if (buf)
				list_del(&buf->list);
			mt6765_camsv_enqueue(cam_dev);
		}
		spin_unlock(&cam_dev->buf_list_lock);

		if (buf) {
			buf->v4l2_buf.sequence = cam_dev->sequence;
			buf->v4l2_buf.vb2_buf.timestamp = ktime_get_ns();
			vb2_buffer_done(&buf->v4l2_buf.vb2_buf,
					VB2_BUF_STATE_DONE);
		}
	}

	/* Count SOF last, a frame done is reported before the next SOF. */
	if (status & MT6765_CAMSV_IRQ_SOF)
		cam_dev->sequence++;

	return IRQ_HANDLED;
}

/*
 * After an IMGO overrun that stays asserted no frame starts are seen any
 * more: the write DMA does not come back by itself. It is reset and
 * programmed again, as after a runtime resume, the buffers the hardware held
 * queued to it anew.
 */
static void mt6765_camsv_recover(struct mtk_cam_dev *cam_dev)
{
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&cam_dev->buf_list_lock, flags);
	active = cam_dev->hw_active;
	spin_unlock_irqrestore(&cam_dev->buf_list_lock, flags);
	if (!active)
		return;

	disable_irq(cam_dev->irq);
	mt6765_camsv_quiesce(cam_dev);

	/*
	 * A restart that no frame follows did not help, and the error comes
	 * back with the first line written: restarting over and over only
	 * keeps a CPU and the console busy. The stream is left stopped, for
	 * the capture to time out in userspace.
	 */
	if (cam_dev->sequence != cam_dev->recover_done)
		cam_dev->recover_fails = 0;
	cam_dev->recover_done = cam_dev->sequence;
	if (cam_dev->recover_fails++ >= MT6765_CAMSV_RECOVER_MAX) {
		enable_irq(cam_dev->irq);
		dev_err(cam_dev->dev,
			"no frame after %u restarts, stream left stopped\n",
			MT6765_CAMSV_RECOVER_MAX);
		return;
	}

	mtk_camsv_resume(cam_dev);
	enable_irq(cam_dev->irq);

	dev_warn_ratelimited(cam_dev->dev, "stream restarted\n");
}

static void mt6765_camsv_recover_work(struct work_struct *work)
{
	struct mtk_cam_dev *cam_dev =
		container_of(work, struct mtk_cam_dev, recover_work);

	if (pm_runtime_get_if_in_use(cam_dev->dev) <= 0)
		return;

	mt6765_camsv_recover(cam_dev);

	pm_runtime_put(cam_dev->dev);
}

/* -----------------------------------------------------------------------------
 * Probe & Remove
 */

static void mtk_camsv_release_mem(void *data)
{
	of_reserved_mem_device_release(data);
}

static void mtk_camsv_unlink_larb(void *data)
{
	struct device_link *link = data;
	struct device *larb_dev = link->supplier;

	device_link_del(link);
	put_device(larb_dev);
}

/*
 * Keep the SMI LARB that the IMGO port goes through powered while the CAMSV
 * is active. The LARB must be on for the DMA writes to reach memory, whether
 * or not the port is translated by the IOMMU.
 */
static int mtk_camsv_link_larb(struct mtk_cam_dev *cam_dev)
{
	struct device *dev = cam_dev->dev;
	struct platform_device *larb_pdev;
	struct device_node *larb_node;
	struct device_link *link;

	larb_node = of_parse_phandle(dev->of_node, "mediatek,larb", 0);
	if (!larb_node)
		return 0;

	larb_pdev = of_find_device_by_node(larb_node);
	of_node_put(larb_node);
	if (!larb_pdev || !larb_pdev->dev.driver) {
		if (larb_pdev)
			put_device(&larb_pdev->dev);
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the SMI LARB\n");
	}

	link = device_link_add(dev, &larb_pdev->dev,
			       DL_FLAG_PM_RUNTIME | DL_FLAG_STATELESS);
	if (!link) {
		put_device(&larb_pdev->dev);
		return dev_err_probe(dev, -EINVAL,
				     "failed to link to the SMI LARB\n");
	}

	return devm_add_action_or_reset(dev, mtk_camsv_unlink_larb, link);
}

static int mtk_camsv_probe(struct platform_device *pdev)
{
	struct mtk_cam_dev *cam_dev;
	struct device *dev = &pdev->dev;
	int irq;
	int ret;

	cam_dev = devm_kzalloc(dev, sizeof(*cam_dev), GFP_KERNEL);
	if (!cam_dev)
		return -ENOMEM;

	cam_dev->dev = dev;
	dev_set_drvdata(dev, cam_dev);

	cam_dev->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cam_dev->regs))
		return dev_err_probe(dev, PTR_ERR(cam_dev->regs),
				     "failed to map register base\n");

	ret = devm_clk_bulk_get_all(dev, &cam_dev->clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get clocks\n");
	cam_dev->num_clks = ret;

	/* Without an IOMMU the IMGO DMA uses physical addresses. */
	if (!device_iommu_mapped(dev)) {
		ret = dma_set_mask_and_coherent(dev,
						DMA_BIT_MASK(MT6765_CAMSV_DMA_BITS));
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to set the DMA mask\n");
	}

	/* Optional dedicated CMA pool for the capture buffers. */
	ret = of_reserved_mem_device_init(dev);
	if (!ret) {
		ret = devm_add_action_or_reset(dev, mtk_camsv_release_mem, dev);
		if (ret)
			return ret;
	} else if (ret != -ENODEV) {
		return dev_err_probe(dev, ret,
				     "failed to set up the memory region\n");
	}

	ret = mtk_camsv_link_larb(cam_dev);
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	cam_dev->irq = irq;

	spin_lock_init(&cam_dev->buf_list_lock);

	/*
	 * The interrupt is only enabled while the CAM power domain is on:
	 * the status register can't be read with the block powered off.
	 */
	ret = devm_request_irq(dev, cam_dev->irq, mt6765_camsv_isr,
			       IRQF_NO_AUTOEN, dev_name(dev), cam_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq=%d\n",
				     cam_dev->irq);

	/* initialise runtime power management */
	pm_runtime_set_autosuspend_delay(dev, MTK_CAMSV_AUTOSUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* Initialize the v4l2 common part */
	ret = mtk_cam_dev_init(cam_dev);
	if (ret)
		return ret;

	INIT_WORK(&cam_dev->recover_work, mt6765_camsv_recover_work);

	return 0;
}

static void mtk_camsv_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_cam_dev *cam_dev = dev_get_drvdata(dev);

	cancel_work_sync(&cam_dev->recover_work);
	mtk_cam_dev_cleanup(cam_dev);
	pm_runtime_dont_use_autosuspend(cam_dev->dev);
	pm_runtime_disable(cam_dev->dev);
}

#ifdef CONFIG_PM
static int mtk_camsv_runtime_suspend(struct device *dev)
{
	struct mtk_cam_dev *cam_dev = dev_get_drvdata(dev);
	struct vb2_queue *vbq = &cam_dev->vdev.vbq;

	if (vb2_is_streaming(vbq)) {
		v4l2_subdev_disable_streams(&cam_dev->subdev,
					    cam_dev->subdev_pads[MTK_CAM_CIO_PAD_VIDEO].index,
					    BIT(0));
	}

	disable_irq(cam_dev->irq);
	clk_bulk_disable_unprepare(cam_dev->num_clks, cam_dev->clks);

	return 0;
}

static int mtk_camsv_runtime_resume(struct device *dev)
{
	struct mtk_cam_dev *cam_dev = dev_get_drvdata(dev);
	struct vb2_queue *vbq = &cam_dev->vdev.vbq;
	int ret;

	ret = clk_bulk_prepare_enable(cam_dev->num_clks, cam_dev->clks);
	if (ret) {
		dev_err(dev, "failed to enable clock:%d\n", ret);
		return ret;
	}

	enable_irq(cam_dev->irq);

	if (vb2_is_streaming(vbq)) {
		mtk_camsv_resume(cam_dev);

		/* Stream on the sub-device */
		ret = v4l2_subdev_enable_streams(&cam_dev->subdev,
						 cam_dev->subdev_pads[MTK_CAM_CIO_PAD_VIDEO].index,
						 BIT(0));

		if (ret)
			goto fail_no_stream;
	}

	return 0;

fail_no_stream:
	mtk_cam_vb2_return_all_buffers(cam_dev, VB2_BUF_STATE_QUEUED);
	return ret;
}

static const struct dev_pm_ops mtk_camsv_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(mtk_camsv_runtime_suspend,
			   mtk_camsv_runtime_resume, NULL)
};
#endif

static const struct of_device_id mtk_camsv_of_ids[] = {
	{ .compatible = "mediatek,mt6765-camsv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_camsv_of_ids);

static struct platform_driver mtk_camsv_driver = {
	.probe = mtk_camsv_probe,
	.remove = mtk_camsv_remove,
	.driver = {
		.name = "mtk-camsv-isp",
		.of_match_table = mtk_camsv_of_ids,
		.pm = &mtk_camsv_pm_ops,
	}
};

module_platform_driver(mtk_camsv_driver);

MODULE_DESCRIPTION("MediaTek MT6765 CAMSV driver");
MODULE_AUTHOR("Florian Sylvestre <fsylvestre@baylibre.com>");
MODULE_LICENSE("GPL");
