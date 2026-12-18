/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2020 BayLibre
 * Copyright (c) 2022 MediaTek Inc.
 */

#ifndef __MTK_CAMSV_H__
#define __MTK_CAMSV_H__

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/media-entity.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#define IMG_MAX_WIDTH			5376U
#define IMG_MAX_HEIGHT			4032U
#define IMG_MIN_WIDTH			80U
#define IMG_MIN_HEIGHT			60U
#define MAX_SUPPORTED_NUM_PLANES	1U

#define MTK_CAM_CIO_PAD_SENINF		0U
#define MTK_CAM_CIO_PAD_VIDEO		1U
#define MTK_CAM_CIO_NUM_PADS		2U

struct mtk_cam_format_info {
	u32 code;
	u32 fourcc;
	u8 bpp;
	u32 w_factor;
};

const struct mtk_cam_format_info *mtk_cam_format_info_by_code(u32 code);

struct mtk_cam_dev_buffer {
	struct vb2_v4l2_buffer v4l2_buf;
	struct list_head list;
	dma_addr_t daddr;
};

/**
 * struct mtk_cam_vdev_desc - MTK camera device descriptor
 * @num_fmts: the number of supported node formats
 * @fmts: supported format
 * @frmsizes: supported V4L2 frame size number
 */
struct mtk_cam_vdev_desc {
	u8 num_fmts;
	const u32 *fmts;
	const struct v4l2_frmsizeenum *frmsizes;
};

/**
 * struct mtk_cam_video_device - MediaTek video device structure
 * @desc: The node description of video device
 * @vdev_pad: The media pad graph object of video device
 * @vdev: The video device instance
 * @vbq: A videobuf queue of video device
 * @vdev_lock: Serializes vb2 queue and video device operations
 * @format: The V4L2 format of video device
 * @fmtinfo: Information about the current format
 */
struct mtk_cam_video_device {
	const struct mtk_cam_vdev_desc *desc;

	struct media_pad vdev_pad;
	struct video_device vdev;
	struct vb2_queue vbq;

	/* Serializes vb2 queue and video device operations */
	struct mutex vdev_lock;

	struct v4l2_pix_format_mplane format;
	const struct mtk_cam_format_info *fmtinfo;
};

/**
 * struct mtk_cam_dev - MediaTek camera device structure.
 * @dev: Pointer to device.
 * @regs: Base address of CAMSV.
 * @num_clks: Number of clocks.
 * @clks: The clocks.
 * @irq: Irq fired when buffer is ready.
 * @pipeline: Media pipeline information.
 * @subdev: The V4L2 sub-device instance.
 * @subdev_pads: Media pads of this sub-device.
 * @vdev: The video device node.
 * @seninf: Pointer to the seninf pad.
 * @sequence: Buffer sequence number.
 * @buf_list_lock: Protects the buffer list, @hw_slots, @hw_num_slots and
 *		   @hw_active.
 * @buf_list: List head for the buffer list.
 * @hw_slots: Buffers queued to the hardware, oldest first, NULL for the
 *	      scratch buffer.
 * @hw_num_slots: Number of valid entries in @hw_slots.
 * @hw_active: The hardware is streaming and may consume buffers.
 * @err_burst: Error interrupts since the last frame start or end.
 * @recover_work: Restarts the hardware after an error it does not leave.
 * @recover_done: Frames completed when the hardware was last restarted.
 * @recover_fails: Restarts in a row that no frame followed.
 * @scratch: CPU cookie of the buffer frames are dropped into.
 * @scratch_daddr: DMA address of @scratch.
 * @scratch_size: Size of @scratch.
 */
struct mtk_cam_dev {
	struct device *dev;
	void __iomem *regs;

	unsigned int num_clks;
	struct clk_bulk_data *clks;
	unsigned int irq;

	struct media_pipeline pipeline;
	struct v4l2_subdev subdev;
	struct media_pad subdev_pads[MTK_CAM_CIO_NUM_PADS];
	struct mtk_cam_video_device vdev;
	struct media_pad *seninf;
	unsigned int sequence;
	bool streaming;

	/* protects buf_list and the hardware slot queue */
	spinlock_t buf_list_lock;
	struct list_head buf_list;
	struct mtk_cam_dev_buffer *hw_slots[2];
	unsigned int hw_num_slots;
	bool hw_active;
	unsigned int err_burst;
	struct work_struct recover_work;
	unsigned int recover_done;
	unsigned int recover_fails;
	void *scratch;
	dma_addr_t scratch_daddr;
	size_t scratch_size;
};

/* mtk_camsv_hw.c */
int mtk_camsv_prepare(struct mtk_cam_dev *cam_dev, u32 bpl, u32 height);
void mtk_camsv_unprepare(struct mtk_cam_dev *cam_dev);
void mtk_camsv_setup(struct mtk_cam_dev *cam_dev, unsigned int count,
		     u32 width, u32 height, u32 bpl,
		     const struct mtk_cam_format_info *fmtinfo);
void mtk_camsv_buf_queue(struct mtk_cam_dev *cam_dev,
			 struct mtk_cam_dev_buffer *buf, bool streaming);
void mtk_camsv_stream_on(struct mtk_cam_dev *cam_dev);
void mtk_camsv_stream_off(struct mtk_cam_dev *cam_dev);
void mtk_camsv_resume(struct mtk_cam_dev *cam_dev);

int mtk_cam_dev_init(struct mtk_cam_dev *cam_dev);
void mtk_cam_dev_cleanup(struct mtk_cam_dev *cam_dev);
int mtk_cam_video_register(struct mtk_cam_dev *cam_dev);
void mtk_cam_video_unregister(struct mtk_cam_video_device *vdev);
void mtk_cam_vb2_return_all_buffers(struct mtk_cam_dev *cam,
				    enum vb2_buffer_state state);

#endif /* __MTK_CAMSV_H__ */
