// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include "pvr_device.h"
#include "pvr_devfreq.h"
#include "pvr_job.h"
#include "pvr_rogue_fwif.h"

#include <drm/drm_print.h>

#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/ktime.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/spinlock.h>

static void pvr_devfreq_update_utilization(struct pvr_devfreq *devfreq)
{
	ktime_t now = ktime_get();
	ktime_t diff = ktime_sub(now, devfreq->time.last_update);

	if (devfreq->busy_count)
		devfreq->time.busy = ktime_add(devfreq->time.busy, diff);
	else
		devfreq->time.idle = ktime_add(devfreq->time.idle, diff);

	devfreq->time.last_update = now;
}

static int pvr_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct pvr_device *pvr_dev = to_pvr_device(dev_get_drvdata(dev));
	struct pvr_devfreq *devfreq = &pvr_dev->devfreq;
	struct dev_pm_opp *opp;
	int err;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	dev_pm_opp_put(opp);

	err = dev_pm_opp_set_rate(dev, *freq);
	if (err)
		return err;

	/*
	 * Inform the firmware about the new core clock speed, but only if the
	 * GPU is currently active. pm_runtime_get_if_in_use() does not resume
	 * the device, so this can not deadlock with the devfreq workqueue.
	 */
	if (pm_runtime_get_if_in_use(dev) <= 0)
		return 0;

	if (READ_ONCE(pvr_dev->fw_dev.initialised)) {
		struct rogue_fwif_kccb_cmd cmd = {};
		u32 boot_id = READ_ONCE(devfreq->fw_boot_id);
		u32 slot;

		if (devfreq->notified_boot_id == boot_id &&
		    devfreq->notified_freq == *freq)
			goto put_runtime;

		cmd.cmd_type = ROGUE_FWIF_KCCB_CMD_CORECLKSPEEDCHANGE;
		cmd.cmd_data.core_clk_speed_change_data.new_clock_speed = *freq;

		err = pvr_kccb_send_cmd_powered(pvr_dev, &cmd, &slot);
		if (!err) {
			/*
			 * Wait for the firmware to consume the command, so that
			 * the KCCB is idle when the runtime PM reference is
			 * dropped. Otherwise the runtime idle callback can see a
			 * busy KCCB and autosuspend is never armed again.
			 */
			err = pvr_kccb_wait_for_completion(pvr_dev, slot,
							   msecs_to_jiffies(100),
							   NULL);
		} else if (err != -EIO) {
			drm_warn(from_pvr_device(pvr_dev),
				 "Failed to send core clock speed change (%d)\n", err);
		}

		/* Tag the reply with the boot on which the command was sent. */
		devfreq->notified_boot_id = boot_id;
		devfreq->notified_freq = err ? 0 : *freq;
	}

put_runtime:
	pm_runtime_put(dev);

	return 0;
}

void pvr_devfreq_fw_booted(struct pvr_device *pvr_dev)
{
	struct pvr_devfreq *devfreq = &pvr_dev->devfreq;

	/* Runtime resume and firmware recovery are serialized by runtime PM. */
	WRITE_ONCE(devfreq->fw_boot_id, READ_ONCE(devfreq->fw_boot_id) + 1);
}

static int pvr_devfreq_get_dev_status(struct device *dev, struct devfreq_dev_status *status)
{
	struct pvr_device *pvr_dev = to_pvr_device(dev_get_drvdata(dev));
	struct pvr_devfreq *devfreq = &pvr_dev->devfreq;
	unsigned long flags;

	status->current_frequency = clk_get_rate(pvr_dev->core_clk);

	spin_lock_irqsave(&devfreq->lock, flags);

	pvr_devfreq_update_utilization(devfreq);

	status->total_time = ktime_to_ns(ktime_add(devfreq->time.busy, devfreq->time.idle));
	status->busy_time = ktime_to_ns(devfreq->time.busy);

	devfreq->time.busy = 0;
	devfreq->time.idle = 0;

	spin_unlock_irqrestore(&devfreq->lock, flags);

	return 0;
}

/**
 * pvr_devfreq_init() - Initialize device frequency scaling
 * @pvr_dev: Target PowerVR device
 *
 * Setup optional OPP/devfreq support and register a thermal cooling device.
 * This is a no-op on devices without an operating-points-v2 table.
 *
 * Return:
 *  * 0 on success, or
 *  * Any error returned by the OPP or devfreq helpers.
 */
int pvr_devfreq_init(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	struct pvr_devfreq *devfreq = &pvr_dev->devfreq;
	struct dev_pm_opp *opp;
	unsigned long freq;
	int err;

	if (!device_property_present(dev, "operating-points-v2"))
		return 0;

	spin_lock_init(&devfreq->lock);

	err = devm_pm_opp_set_clkname(dev, "core");
	if (err)
		return err;

	err = devm_pm_opp_set_regulators(dev, (const char *const[]){ "gpu", NULL });
	if (err) {
		/* The regulator is optional. */
		if (err != -ENODEV)
			return err;
	}

	err = devm_pm_opp_of_add_table(dev);
	if (err)
		return err;

	devfreq->time.last_update = ktime_get();

	freq = clk_get_rate(pvr_dev->core_clk);
	opp = devfreq_recommended_opp(dev, &freq, 0);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	dev_pm_opp_put(opp);

	devfreq->profile.timer = DEVFREQ_TIMER_DELAYED;
	devfreq->profile.polling_ms = 50;
	devfreq->profile.target = pvr_devfreq_target;
	devfreq->profile.get_dev_status = pvr_devfreq_get_dev_status;
	devfreq->profile.initial_freq = freq;

	/* Setup default thresholds for the simple_ondemand governor. */
	devfreq->gov_data.upthreshold = 30;
	devfreq->gov_data.downdifferential = 5;

	devfreq->devfreq = devm_devfreq_add_device(dev, &devfreq->profile,
						   DEVFREQ_GOV_SIMPLE_ONDEMAND,
						   &devfreq->gov_data);
	if (IS_ERR(devfreq->devfreq)) {
		err = PTR_ERR(devfreq->devfreq);
		devfreq->devfreq = NULL;
		return err;
	}

#if IS_ENABLED(CONFIG_DEVFREQ_THERMAL)
	devfreq->cooling = of_devfreq_cooling_register(dev->of_node, devfreq->devfreq);
	if (IS_ERR(devfreq->cooling)) {
		drm_info(from_pvr_device(pvr_dev), "Failed to register cooling device\n");
		devfreq->cooling = NULL;
	}
#endif

	return 0;
}

/**
 * pvr_devfreq_fini() - Deinitialize device frequency scaling
 * @pvr_dev: Target PowerVR device
 *
 * Unregister the thermal cooling device and the devfreq device. Must be called
 * before the GPU device is torn down so polling stops while the device is
 * still functional.
 */
void pvr_devfreq_fini(struct pvr_device *pvr_dev)
{
	struct pvr_devfreq *devfreq = &pvr_dev->devfreq;

	if (devfreq->cooling) {
		devfreq_cooling_unregister(devfreq->cooling);
		devfreq->cooling = NULL;
	}

	if (devfreq->devfreq) {
		devm_devfreq_remove_device(from_pvr_device(pvr_dev)->dev, devfreq->devfreq);
		devfreq->devfreq = NULL;
	}
}

/**
 * pvr_devfreq_suspend() - Suspend device frequency scaling
 * @pvr_dev: Target PowerVR device
 *
 * Stop devfreq polling before the GPU is suspended. This is a no-op on devices
 * without DVFS support.
 */
void pvr_devfreq_suspend(struct pvr_device *pvr_dev)
{
	struct pvr_devfreq *devfreq = &pvr_dev->devfreq;

	if (!devfreq->devfreq)
		return;

	devfreq_suspend_device(devfreq->devfreq);
}

/**
 * pvr_devfreq_resume() - Resume device frequency scaling
 * @pvr_dev: Target PowerVR device
 *
 * Restart devfreq polling after the GPU has been resumed. This is a no-op on
 * devices without DVFS support.
 */
void pvr_devfreq_resume(struct pvr_device *pvr_dev)
{
	struct pvr_devfreq *devfreq = &pvr_dev->devfreq;

	if (!devfreq->devfreq)
		return;

	devfreq_resume_device(devfreq->devfreq);
}

static void pvr_devfreq_mark_busy(struct pvr_devfreq *devfreq, struct pvr_job *job)
{
	if (job->devfreq_busy)
		return;

	/* Account only the transition from idle to busy. */
	if (!devfreq->busy_count)
		pvr_devfreq_update_utilization(devfreq);
	devfreq->busy_count++;
	job->devfreq_busy = true;
}

/**
 * pvr_devfreq_job_busy() - Record jobs submitted by a kick
 * @job: Standalone job or the geometry job of a combined kick
 *
 * The combined kick submits both geometry and fragment through the geometry
 * scheduler. Track the paired fragment here so that geometry completion
 * cannot make the GPU look idle while the fragment is still in flight.
 */
void pvr_devfreq_job_busy(struct pvr_job *job)
{
	struct pvr_devfreq *devfreq = &job->pvr_dev->devfreq;
	unsigned long flags;

	if (!devfreq->devfreq)
		return;

	spin_lock_irqsave(&devfreq->lock, flags);

	pvr_devfreq_mark_busy(devfreq, job);
	if (job->type == DRM_PVR_JOB_TYPE_GEOMETRY && job->paired_job)
		pvr_devfreq_mark_busy(devfreq, job->paired_job);

	spin_unlock_irqrestore(&devfreq->lock, flags);
}

/**
 * pvr_devfreq_job_idle() - Record that a job is no longer executing
 * @job: Job that completed or is being released
 *
 * This is idempotent, so it is safe to call it both when the job's done fence
 * is signaled and from the job release path.
 */
void pvr_devfreq_job_idle(struct pvr_job *job)
{
	struct pvr_devfreq *devfreq = &job->pvr_dev->devfreq;
	unsigned long flags;

	if (!devfreq->devfreq)
		return;

	spin_lock_irqsave(&devfreq->lock, flags);

	if (job->devfreq_busy) {
		if (!WARN_ON(!devfreq->busy_count)) {
			if (devfreq->busy_count == 1)
				pvr_devfreq_update_utilization(devfreq);
			devfreq->busy_count--;
		}

		job->devfreq_busy = false;
	}

	spin_unlock_irqrestore(&devfreq->lock, flags);
}
