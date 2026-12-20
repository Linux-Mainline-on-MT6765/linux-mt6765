/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#ifndef PVR_DEVFREQ_H
#define PVR_DEVFREQ_H

#include <linux/devfreq.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct device;
struct pvr_device;
struct pvr_job;
struct thermal_cooling_device;

/**
 * struct pvr_devfreq - Device frequency scaling data
 */
struct pvr_devfreq {
#if IS_ENABLED(CONFIG_PM_DEVFREQ)
	/** @devfreq: Devfreq device, %NULL if DVFS is not supported. */
	struct devfreq *devfreq;

	/** @cooling: Thermal cooling device, %NULL if not registered. */
	struct thermal_cooling_device *cooling;

	/** @profile: Devfreq profile passed to devfreq. */
	struct devfreq_dev_profile profile;

	/** @gov_data: simple_ondemand governor parameters. */
	struct devfreq_simple_ondemand_data gov_data;

	/** @fw_boot_id: Updated when the firmware boots again. */
	u32 fw_boot_id;

	/** @notified_boot_id: Firmware boot associated with @notified_freq. */
	u32 notified_boot_id;

	/** @notified_freq: Acknowledged firmware clock rate, or zero. */
	unsigned long notified_freq;

	/** @time: Busy/idle time accounting. */
	struct {
		/** @time.last_update: Time of the last utilization update. */
		ktime_t last_update;

		/** @time.busy: Total time the GPU was busy. */
		ktime_t busy;

		/** @time.idle: Total time the GPU was idle. */
		ktime_t idle;
	} time;

	/** @busy_count: Number of jobs currently executing on the GPU. */
	unsigned long busy_count;

	/** @lock: Protects the time accounting fields and @busy_count. */
	spinlock_t lock;
#endif
};

#if IS_ENABLED(CONFIG_PM_DEVFREQ)
int pvr_devfreq_init(struct pvr_device *pvr_dev);
void pvr_devfreq_fini(struct pvr_device *pvr_dev);

void pvr_devfreq_suspend(struct pvr_device *pvr_dev);
void pvr_devfreq_resume(struct pvr_device *pvr_dev);
void pvr_devfreq_fw_booted(struct pvr_device *pvr_dev);

void pvr_devfreq_job_busy(struct pvr_job *job);
void pvr_devfreq_job_idle(struct pvr_job *job);
#else
static inline int pvr_devfreq_init(struct pvr_device *pvr_dev)
{
	return 0;
}

static inline void pvr_devfreq_fini(struct pvr_device *pvr_dev)
{
}

static inline void pvr_devfreq_suspend(struct pvr_device *pvr_dev)
{
}

static inline void pvr_devfreq_resume(struct pvr_device *pvr_dev)
{
}

static inline void pvr_devfreq_fw_booted(struct pvr_device *pvr_dev)
{
}

static inline void pvr_devfreq_job_busy(struct pvr_job *job)
{
}

static inline void pvr_devfreq_job_idle(struct pvr_job *job)
{
}
#endif

#endif /* PVR_DEVFREQ_H */
