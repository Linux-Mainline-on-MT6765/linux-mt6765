// SPDX-License-Identifier: GPL-2.0-only
/*
 * Realme C15 (RMX2180) fingerprint identification probe.
 *
 * Stock 206A1 overlay: one SPI1 device ("mediatek,fingerspi-fp", CS0,
 * 8 MHz, mode 0), reset on GPIO7, chip-ID strap on GPIO166.  The vendor
 * oplus_fp_common driver reads the strap with pull-up then pull-down:
 *   1/0 -> Egis E520, 0/0 -> Silead GSL6150, 1/1 -> ChipOne IC7332.
 * All three vendor drivers only forward ioctls to TEE, which owns the
 * actual SPI protocol.  This driver enables the 3.3 V rail (MT6357 VMCH),
 * pulses reset, reports the strap and leaves the chip bound on SPI1 as a
 * starting point for protocol work.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>

struct rmx_fp {
	struct pinctrl *pinctrl;
	struct gpio_desc *id;
	const char *chip;
};

static ssize_t chip_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct rmx_fp *fp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", fp->chip);
}
static DEVICE_ATTR_RO(chip);

static struct attribute *rmx_fp_attrs[] = {
	&dev_attr_chip.attr,
	NULL,
};
static const struct attribute_group rmx_fp_group = {
	.attrs = rmx_fp_attrs,
};

static const char *rmx_fp_chip_name(int up, int down)
{
	if (up == 1 && down == 0)
		return "egis,e520";
	if (up == 0 && down == 0)
		return "silead,gsl6150";
	if (up == 1 && down == 1)
		return "chipone,ic7332";
	return "unknown";
}

static void rmx_fp_regulator_off(void *data)
{
	regulator_disable(data);
}

static int rmx_fp_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct pinctrl_state *id_up, *id_down, *rst_low, *rst_high;
	struct rmx_fp *fp;
	struct regulator *vmch;
	int up, down, ret;

	fp = devm_kzalloc_obj(dev, *fp);
	if (!fp)
		return -ENOMEM;
	dev_set_drvdata(dev, fp);

	fp->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(fp->pinctrl))
		return dev_err_probe(dev, PTR_ERR(fp->pinctrl),
				     "missing pinctrl\n");

	id_up = pinctrl_lookup_state(fp->pinctrl, "id-up");
	if (IS_ERR(id_up))
		return dev_err_probe(dev, PTR_ERR(id_up),
				     "missing id-up state\n");
	id_down = pinctrl_lookup_state(fp->pinctrl, "id-down");
	if (IS_ERR(id_down))
		return dev_err_probe(dev, PTR_ERR(id_down),
				     "missing id-down state\n");
	rst_low = pinctrl_lookup_state(fp->pinctrl, "rst-low");
	if (IS_ERR(rst_low))
		return dev_err_probe(dev, PTR_ERR(rst_low),
				     "missing rst-low state\n");
	rst_high = pinctrl_lookup_state(fp->pinctrl, "rst-high");
	if (IS_ERR(rst_high))
		return dev_err_probe(dev, PTR_ERR(rst_high),
				     "missing rst-high state\n");

	fp->id = devm_gpiod_get(dev, "id", GPIOD_IN);
	if (IS_ERR(fp->id))
		return dev_err_probe(dev, PTR_ERR(fp->id),
				     "missing id-gpios\n");

	vmch = devm_regulator_get(dev, "vmch");
	if (IS_ERR(vmch))
		return dev_err_probe(dev, PTR_ERR(vmch),
				     "missing vmch supply\n");

	ret = pinctrl_select_state(fp->pinctrl, rst_low);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert reset\n");

	ret = regulator_set_voltage(vmch, 3300000, 3300000);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set vmch to 3.3V\n");
	ret = regulator_enable(vmch);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vmch\n");
	ret = devm_add_action_or_reset(dev, rmx_fp_regulator_off, vmch);
	if (ret)
		return ret;

	msleep(10);
	ret = pinctrl_select_state(fp->pinctrl, rst_high);
	if (ret)
		return dev_err_probe(dev, ret, "failed to release reset\n");
	msleep(10);

	ret = pinctrl_select_state(fp->pinctrl, id_up);
	if (ret)
		return dev_err_probe(dev, ret, "failed to pull id-up\n");
	usleep_range(1000, 2000);
	up = gpiod_get_value_cansleep(fp->id);

	ret = pinctrl_select_state(fp->pinctrl, id_down);
	if (ret)
		return dev_err_probe(dev, ret, "failed to pull id-down\n");
	usleep_range(1000, 2000);
	down = gpiod_get_value_cansleep(fp->id);

	fp->chip = rmx_fp_chip_name(up, down);
	dev_info(dev, "strap up=%d down=%d -> %s (SPI %u Hz, mode 0x%x)\n",
		 up, down, fp->chip, spi->max_speed_hz, spi->mode);

	ret = devm_device_add_group(dev, &rmx_fp_group);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add sysfs group\n");

	return 0;
}

static const struct of_device_id rmx_fp_of_match[] = {
	{ .compatible = "realme,rmx2180-fp" },
	{ }
};
MODULE_DEVICE_TABLE(of, rmx_fp_of_match);

static struct spi_driver rmx_fp_driver = {
	.driver = {
		.name = "rmx2180-fp",
		.of_match_table = rmx_fp_of_match,
	},
	.probe = rmx_fp_probe,
};
module_spi_driver(rmx_fp_driver);

MODULE_DESCRIPTION("Realme C15 (RMX2180) fingerprint identification probe");
MODULE_LICENSE("GPL");
