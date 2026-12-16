// SPDX-License-Identifier: GPL-2.0-only
/*
 * Flash/torch LED driver for the Realme C15 (RMX2180).
 *
 * The board has an SGM3785-style flash LED driver controlled by an enable
 * line (GPIO152) and the MT6765 PWM channel routed to GPIO153 (pinmux
 * function "PWM3", hwpwm index 3).  The pin sequences below mirror the
 * vendor flashlights_pascal driver.
 */

#include <linux/delay.h>
#include <linux/led-class-flash.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/pwm.h>
#include <linux/workqueue.h>

#define RMX_FLASH_MIN_UA		80000
#define RMX_FLASH_MAX_UA		1000000
#define RMX_FLASH_STEP_UA		40000
#define RMX_FLASH_MAX_TIMEOUT_US	1000000
#define RMX_FLASH_DEFAULT_TIMEOUT_US	250000

#define RMX_FLASH_TORCH_DUTY		80
#define RMX_FLASH_PWM_PERIOD_NS		50000

/* Vendor duty table for the 24 flash current levels (80..1000 mA). */
static const u8 rmx_flash_duty[] = {
	8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64, 68, 72, 76,
	80, 84, 88, 92, 96, 100,
};

struct rmx_flash {
	struct led_classdev_flash fled;
	struct device *dev;
	struct mutex lock;
	struct pinctrl *pinctrl;
	struct pinctrl_state *state_default;
	struct pinctrl_state *state_torch;
	struct pinctrl_state *state_pwm;
	struct pinctrl_state *state_strobe;
	struct pwm_device *pwm;
	struct delayed_work powerdown_work;
	bool torch_on;
	bool strobe_on;
};

static struct rmx_flash *to_rmx_flash(struct led_classdev_flash *fled)
{
	return container_of(fled, struct rmx_flash, fled);
}

static int rmx_flash_pwm_set_duty(struct rmx_flash *rf, unsigned int duty_pct)
{
	struct pwm_state state;

	pwm_init_state(rf->pwm, &state);
	state.period = RMX_FLASH_PWM_PERIOD_NS;
	state.duty_cycle = state.period * duty_pct / 100;
	state.enabled = duty_pct > 0;

	return pwm_apply_might_sleep(rf->pwm, &state);
}

static void rmx_flash_off(struct rmx_flash *rf)
{
	pinctrl_select_state(rf->pinctrl, rf->state_default);
	rmx_flash_pwm_set_duty(rf, 0);
	rf->torch_on = false;
	rf->strobe_on = false;
	rf->fled.led_cdev.brightness = LED_OFF;
}

static int rmx_flash_brightness_set(struct led_classdev *led_cdev,
				    enum led_brightness brightness)
{
	struct rmx_flash *rf = to_rmx_flash(lcdev_to_flcdev(led_cdev));
	int ret = 0;

	cancel_delayed_work_sync(&rf->powerdown_work);
	mutex_lock(&rf->lock);

	if (brightness == LED_OFF) {
		rmx_flash_off(rf);
		goto unlock;
	}

	if (rf->torch_on && !rf->strobe_on)
		goto unlock;

	if (rf->strobe_on)
		rmx_flash_off(rf);

	/*
	 * Torch mode: drive the FLASH/TORCH pin high as GPIO for >5 ms so the
	 * LED driver enters torch mode, then switch it to PWM3 at 80%.
	 */
	ret = pinctrl_select_state(rf->pinctrl, rf->state_torch);
	if (!ret) {
		msleep(6);
		ret = pinctrl_select_state(rf->pinctrl, rf->state_pwm);
	}
	if (!ret)
		ret = rmx_flash_pwm_set_duty(rf, RMX_FLASH_TORCH_DUTY);
	if (ret)
		rmx_flash_off(rf);
	else
		rf->torch_on = true;

unlock:
	mutex_unlock(&rf->lock);
	return ret;
}

static unsigned int rmx_flash_duty_for_ua(struct rmx_flash *rf)
{
	u32 ua = rf->fled.brightness.val;
	unsigned int idx;

	if (ua <= RMX_FLASH_MIN_UA)
		return rmx_flash_duty[0];

	idx = (ua - RMX_FLASH_MIN_UA) / RMX_FLASH_STEP_UA;
	if (idx >= ARRAY_SIZE(rmx_flash_duty))
		idx = ARRAY_SIZE(rmx_flash_duty) - 1;

	return rmx_flash_duty[idx];
}

static int rmx_flash_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct rmx_flash *rf = to_rmx_flash(fled);
	int ret = 0;

	cancel_delayed_work_sync(&rf->powerdown_work);
	mutex_lock(&rf->lock);

	if (!state) {
		rmx_flash_off(rf);
		goto unlock;
	}

	if (rf->torch_on || rf->strobe_on)
		rmx_flash_off(rf);

	/* Strobe: set current via PWM3 while EN is low, then raise EN. */
	ret = pinctrl_select_state(rf->pinctrl, rf->state_pwm);
	if (ret)
		goto fail;

	ret = rmx_flash_pwm_set_duty(rf, rmx_flash_duty_for_ua(rf));
	if (ret)
		goto fail;

	usleep_range(500, 1000);

	ret = pinctrl_select_state(rf->pinctrl, rf->state_strobe);
	if (ret)
		goto fail;

	rf->strobe_on = true;
	fled->led_cdev.brightness = LED_OFF;
	schedule_delayed_work(&rf->powerdown_work,
			      usecs_to_jiffies(fled->timeout.val));
	goto unlock;

fail:
	rmx_flash_off(rf);
unlock:
	mutex_unlock(&rf->lock);
	return ret;
}

static int rmx_flash_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct rmx_flash *rf = to_rmx_flash(fled);

	mutex_lock(&rf->lock);
	*state = rf->strobe_on;
	mutex_unlock(&rf->lock);

	return 0;
}

static int rmx_flash_flash_brightness_set(struct led_classdev_flash *fled,
					  u32 brightness)
{
	return 0;
}

static int rmx_flash_flash_brightness_get(struct led_classdev_flash *fled,
					  u32 *brightness)
{
	*brightness = fled->brightness.val;
	return 0;
}

static int rmx_flash_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	return 0;
}

static const struct led_flash_ops rmx_flash_ops = {
	.flash_brightness_set = rmx_flash_flash_brightness_set,
	.flash_brightness_get = rmx_flash_flash_brightness_get,
	.strobe_set = rmx_flash_strobe_set,
	.strobe_get = rmx_flash_strobe_get,
	.timeout_set = rmx_flash_timeout_set,
};

static void rmx_flash_powerdown_work(struct work_struct *work)
{
	struct rmx_flash *rf = container_of(work, struct rmx_flash,
					    powerdown_work.work);

	mutex_lock(&rf->lock);
	rmx_flash_off(rf);
	mutex_unlock(&rf->lock);
}

static int rmx_flash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rmx_flash *rf;
	struct led_classdev_flash *fled;
	struct led_classdev *led_cdev;
	struct led_init_data init_data = {};
	struct fwnode_handle *child;
	struct led_flash_setting *s;
	u32 max_ua = RMX_FLASH_MAX_UA;
	u32 max_timeout_us = RMX_FLASH_MAX_TIMEOUT_US;
	int ret;

	rf = devm_kzalloc_obj(dev, *rf);
	if (!rf)
		return -ENOMEM;

	rf->dev = dev;
	mutex_init(&rf->lock);
	INIT_DELAYED_WORK(&rf->powerdown_work, rmx_flash_powerdown_work);

	rf->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(rf->pinctrl))
		return dev_err_probe(dev, PTR_ERR(rf->pinctrl),
				     "failed to get pinctrl\n");

	rf->state_default = pinctrl_lookup_state(rf->pinctrl, "default");
	if (IS_ERR(rf->state_default))
		return dev_err_probe(dev, PTR_ERR(rf->state_default),
				     "missing default pinctrl state\n");

	rf->state_torch = pinctrl_lookup_state(rf->pinctrl, "torch");
	if (IS_ERR(rf->state_torch))
		return dev_err_probe(dev, PTR_ERR(rf->state_torch),
				     "missing torch pinctrl state\n");

	rf->state_pwm = pinctrl_lookup_state(rf->pinctrl, "pwm");
	if (IS_ERR(rf->state_pwm))
		return dev_err_probe(dev, PTR_ERR(rf->state_pwm),
				     "missing pwm pinctrl state\n");

	rf->state_strobe = pinctrl_lookup_state(rf->pinctrl, "strobe");
	if (IS_ERR(rf->state_strobe))
		return dev_err_probe(dev, PTR_ERR(rf->state_strobe),
				     "missing strobe pinctrl state\n");

	rf->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(rf->pwm))
		return dev_err_probe(dev, PTR_ERR(rf->pwm),
				     "failed to get PWM\n");

	child = device_get_next_child_node(dev, NULL);
	if (!child)
		return dev_err_probe(dev, -EINVAL,
				     "missing flash LED child node\n");

	fwnode_property_read_u32(child, "flash-max-microamp", &max_ua);
	fwnode_property_read_u32(child, "flash-max-timeout-us",
				 &max_timeout_us);

	fled = &rf->fled;
	led_cdev = &fled->led_cdev;
	fled->ops = &rmx_flash_ops;

	led_cdev->max_brightness = LED_ON;
	led_cdev->brightness_set_blocking = rmx_flash_brightness_set;
	led_cdev->flags |= LED_CORE_SUSPENDRESUME | LED_DEV_CAP_FLASH;

	s = &fled->brightness;
	s->min = RMX_FLASH_MIN_UA;
	max_ua = clamp_t(u32, max_ua, RMX_FLASH_MIN_UA, RMX_FLASH_MAX_UA);
	s->step = RMX_FLASH_STEP_UA;
	s->max = s->min + s->step * ((max_ua - s->min) / s->step);
	s->val = s->max;

	s = &fled->timeout;
	s->min = 1;
	s->max = max_timeout_us;
	s->step = 1;
	s->val = min(max_timeout_us, (u32)RMX_FLASH_DEFAULT_TIMEOUT_US);

	pinctrl_select_state(rf->pinctrl, rf->state_default);
	rmx_flash_pwm_set_duty(rf, 0);

	platform_set_drvdata(pdev, rf);

	init_data.fwnode = child;
	ret = devm_led_classdev_flash_register_ext(dev, fled, &init_data);
	if (ret) {
		fwnode_handle_put(child);
		mutex_destroy(&rf->lock);
		return dev_err_probe(dev, ret, "failed to register flash LED\n");
	}

	fwnode_handle_put(child);
	return 0;
}

static void rmx_flash_remove(struct platform_device *pdev)
{
	struct rmx_flash *rf = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&rf->powerdown_work);
	mutex_lock(&rf->lock);
	rmx_flash_off(rf);
	mutex_unlock(&rf->lock);
	mutex_destroy(&rf->lock);
}

static const struct of_device_id rmx_flash_of_match[] = {
	{ .compatible = "realme,rmx2180-flash" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rmx_flash_of_match);

static struct platform_driver rmx_flash_driver = {
	.probe = rmx_flash_probe,
	.remove = rmx_flash_remove,
	.driver = {
		.name = "rmx2180-flash",
		.of_match_table = rmx_flash_of_match,
	},
};
module_platform_driver(rmx_flash_driver);

MODULE_DESCRIPTION("Realme C15 (RMX2180) flash/torch LED driver");
MODULE_LICENSE("GPL");
