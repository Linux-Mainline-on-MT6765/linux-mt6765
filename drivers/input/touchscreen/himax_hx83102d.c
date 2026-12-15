// SPDX-License-Identifier: GPL-2.0-only
/* Himax HX83102D SPI touchscreen, Oppo zero-flash protocol. */
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#define HX_POINTS	10
#define HX_CHUNK	4080
#define HX_CODE		0x20000000
#define HX_CONFIG	0x10000000
#define HX_FW_NAME	"himax/rmx2180-hx83102d.bin"

struct hx_ts {
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct input_dev *input;
	struct touchscreen_properties props;
	const char *fw_name;
	struct delayed_work poll;
	unsigned int dbg_frames;
	u8 tx[HX_CHUNK + 6];
};

static int hx_bus_write(struct hx_ts *ts, u8 cmd, const void *data, size_t len)
{
	u8 buf[16];

	if (len > sizeof(buf) - 2)
		return -EINVAL;
	buf[0] = 0xf2;
	buf[1] = cmd;
	memcpy(buf + 2, data, len);
	return spi_write(ts->spi, buf, len + 2);
}

static int hx_bus_read(struct hx_ts *ts, u8 cmd, void *data, size_t len)
{
	u8 hdr[] = { 0xf3, cmd, 0 };

	return spi_write_then_read(ts->spi, hdr, sizeof(hdr), data, len);
}

/* Vendor himax_burst_enable(): 0x13=0x31, 0x0d=0x10|auto_add_4. */
static int hx_burst(struct hx_ts *ts, bool incr4)
{
	u8 val = 0x31;
	int ret;

	ret = hx_bus_write(ts, 0x13, &val, 1);
	if (ret)
		return ret;
	val = incr4 ? 0x11 : 0x10;
	return hx_bus_write(ts, 0x0d, &val, 1);
}

/* Vendor himax_register_read(): 4-byte AHB address via cmd 0, data via 0x08. */
static int hx_reg_read(struct hx_ts *ts, u32 addr, void *data, size_t len)
{
	u8 a[4], dir = 0;
	int ret;

	ret = hx_burst(ts, len > 4);
	if (ret)
		return ret;
	put_unaligned_le32(addr, a);
	ret = hx_bus_write(ts, 0x00, a, sizeof(a));
	if (!ret)
		ret = hx_bus_write(ts, 0x0c, &dir, 1);
	if (!ret)
		ret = hx_bus_read(ts, 0x08, data, len);
	if (!ret && len > 4)
		ret = hx_burst(ts, false);
	return ret;
}

/* Vendor himax_register_write() for up to four bytes. */
static int hx_reg_write(struct hx_ts *ts, u32 addr, u32 val)
{
	u8 buf[8];
	int ret;

	ret = hx_burst(ts, false);
	if (ret)
		return ret;
	put_unaligned_le32(addr, buf);
	put_unaligned_le32(val, buf + 4);
	return hx_bus_write(ts, 0x00, buf, sizeof(buf));
}

/* Vendor himax_flash_write_burst_length() / mcu SRAM download. */
static int hx_sram_write(struct hx_ts *ts, u32 addr, const u8 *src, size_t len)
{
	int ret;

	ret = hx_burst(ts, true);
	while (!ret && len) {
		size_t n = min_t(size_t, HX_CHUNK, len);

		ts->tx[0] = 0xf2;
		ts->tx[1] = 0x00;
		put_unaligned_le32(addr, ts->tx + 2);
		memcpy(ts->tx + 6, src, n);
		ret = spi_write(ts->spi, ts->tx, n + 6);
		if (ret)
			break;
		src += n;
		addr += n;
		len -= n;
		udelay(100);
	}
	return ret;
}

/* Vendor himax_mcu_sys_reset(). */
static int hx_sys_reset(struct hx_ts *ts)
{
	u8 val;
	u32 st;
	int i, ret;

	for (i = 0; i < 5; i++) {
		val = 0x27;
		ret = hx_bus_write(ts, 0x31, &val, 1);
		if (ret)
			return ret;
		val = 0x95;
		ret = hx_bus_write(ts, 0x32, &val, 1);
		if (ret)
			return ret;
		val = 0x00;
		ret = hx_bus_write(ts, 0x31, &val, 1);
		if (ret)
			return ret;
		usleep_range(1000, 1100);
		ret = hx_reg_read(ts, 0x900000e4, &st, sizeof(st));
		if (ret)
			return ret;
		if ((st & 0xffff) == 0x0200)
			return 0;
	}
	pr_info("hx83102d: sys reset status %08x\n", st);
	return 0;
}

/*
 * Vendor himax_sense_off(): lock 0x5c=0xa5, wait for 0x87, then release the
 * TCON/ADC so the MCU SRAM is accessible for the download.
 */
static void hx_sense_off(struct hx_ts *ts)
{
	u32 val, lock = 0xffffffff;
	u8 val8;
	int i, cnt;

	for (cnt = 0; cnt < 50; cnt++) {
		if (cnt == 0 || ((lock & 0xff) != 0xa5 &&
				 (lock & 0xff) != 0x00 &&
				 (lock & 0xff) != 0x87)) {
			hx_reg_write(ts, 0x9000005c, 0xa5);
		}
		usleep_range(1000, 1100);
		if (hx_reg_read(ts, 0x900000a8, &val, sizeof(val)))
			return;
		if ((val & 0xff) != 0x05)
			break;
		usleep_range(10000, 11000);
		if (hx_reg_read(ts, 0x9000005c, &lock, sizeof(lock)))
			return;
		if ((lock & 0xff) == 0x87)
			break;
	}

	for (i = 0; i < 15; i++) {
		val8 = 0x27;
		hx_bus_write(ts, 0x31, &val8, 1);
		val8 = 0x95;
		hx_bus_write(ts, 0x32, &val8, 1);
		if (hx_reg_read(ts, 0x900000a8, &val, sizeof(val)))
			return;
		if ((val & 0xff) == 0x0c) {
			hx_reg_write(ts, 0x80020020, 0);
			usleep_range(1000, 1100);
			hx_reg_write(ts, 0x80020020, 1);
			hx_reg_write(ts, 0x80020094, 0);
			usleep_range(1000, 1100);
			hx_reg_write(ts, 0x80020094, 1);
			return;
		}
		usleep_range(10000, 11000);
		hx_sys_reset(ts);
	}
	pr_info("hx83102d: sense-off did not complete (a8=%02x)\n", val & 0xff);
}

/* Vendor himax_interface_on(): knock the AHB then leave it at 0x0d=0x10. */
static int hx_interface_on(struct hx_ts *ts)
{
	u8 a, b;
	int i, ret;

	ret = hx_bus_read(ts, 0x08, ts->tx, 4);
	if (ret)
		return ret;
	for (i = 0; i < 10; i++) {
		ret = hx_burst(ts, false);
		if (ret)
			return ret;
		ret = hx_bus_read(ts, 0x13, &a, 1);
		if (!ret)
			ret = hx_bus_read(ts, 0x0d, &b, 1);
		if (ret)
			return ret;
		if (a == 0x31 && b == 0x10)
			break;
		usleep_range(1000, 1100);
	}
	return 0;
}

/* Vendor himax_hx83102d_reload_to_active(). */
static int hx_reload_to_active(struct hx_ts *ts)
{
	u32 st;
	int i, ret;

	for (i = 0; i < 10; i++) {
		ret = hx_reg_write(ts, 0x90000048, 0xec);
		if (ret)
			return ret;
		usleep_range(1000, 1100);
		ret = hx_reg_read(ts, 0x90000048, &st, sizeof(st));
		if (ret)
			return ret;
		if ((st & 0xffff) == 0x01ec)
			return 0;
	}
	pr_info("hx83102d: reload_to_active status %08x\n", st);
	return -ETIMEDOUT;
}

/* Vendor himax_sense_on(0). */
static int hx_sense_on(struct hx_ts *ts)
{
	int ret;

	ret = hx_interface_on(ts);
	if (ret)
		return ret;
	ret = hx_reg_write(ts, 0x9000005c, 0);
	if (ret)
		return ret;
	ret = hx_sys_reset(ts);
	if (ret)
		return ret;
	ret = hx_reload_to_active(ts);
	if (ret) {
		/* Alternate vendor reset used by the runtime overlay path. */
		hx_reg_write(ts, 0x90000018, 0x55);
		ret = hx_reload_to_active(ts);
	}
	return ret;
}

static int hx_load_image(struct hx_ts *ts, const struct firmware *fw)
{
	/* Older fixed-layout 64 KiB images duplicate these regions in DSRAM. */
	static const struct { u32 addr; u16 off, len; } fixed[] = {
		{ 0x10007000, 0xc000, 128 }, { 0x10007084, 0xc100, 528 },
		{ 0x10007300, 0xca00, 128 }, { 0x10006a00, 0xd640, 1200 },
		{ 0x10007b28, 0xd320, 800 }, { 0x10007500, 0xe000, 1536 },
		{ 0x10007294, 0xc30c, 4 },
	};
	const u8 *table, *overlay = NULL;
	u32 hdr, n, code_len, overlay_addr = 0, overlay_len = 0;
	u32 low = SZ_64K, high = 0, legacy_idx = 0;
	u8 *cfg;
	int i, ret;

	if (fw->size < SZ_64K)
		return -EINVAL;
	if (fw->size == SZ_64K) {
		ret = hx_sram_write(ts, HX_CODE, fw->data, SZ_64K);
		for (i = 0; !ret && i < ARRAY_SIZE(fixed); i++)
			ret = hx_sram_write(ts, fixed[i].addr,
					    fw->data + fixed[i].off, fixed[i].len);
		return ret;
	}
	hdr = !memchr_inv(fw->data, 0, 8) && fw->data[14] == 0x87 ? SZ_1K : 0;
	if (fw->size < hdr + SZ_64K + 16)
		return -EINVAL;
	table = fw->data + hdr + SZ_64K;
	n = table[12];
	code_len = get_unaligned_le16(table + 4);
	if (n < 2 || !code_len || fw->size < hdr + SZ_64K + 16 * n)
		return -EINVAL;
	cfg = kzalloc(SZ_64K, GFP_KERNEL);
	if (!cfg)
		return -ENOMEM;
	ret = -EINVAL;
	for (i = 1; i < n; i++) {
		const u8 *p = table + 16 * i;
		u32 addr = get_unaligned_le32(p);
		u32 len = get_unaligned_le16(p + 4);
		u32 off = get_unaligned_le24(p + 8);
		bool tagged = p[14] == 0x66 && p[15] == 0x55;

		if (off > fw->size || len > fw->size - off)
			goto out;
		if (tagged || addr == HX_CODE + 0x8ce0) {
			/* Normal reporting uses overlay 2 (border), not gesture. */
			if ((tagged ? p[13] : legacy_idx++) != 2)
				continue;
			if (!len || addr < HX_CODE || addr - HX_CODE > SZ_64K - len)
				goto out;
			overlay = fw->data + off;
			overlay_addr = addr;
			overlay_len = len;
			continue;
		}
		if (!len || addr < HX_CONFIG || addr - HX_CONFIG > SZ_64K - len)
			goto out;
		addr = round_down(addr - HX_CONFIG, 4);
		low = min(low, addr);
		high = max(high, addr + len);
		memcpy(cfg + addr, fw->data + off, len);
	}
	if (low >= high)
		goto out;
	ret = hx_sram_write(ts, HX_CODE, fw->data + hdr, code_len);
	if (!ret)
		ret = hx_sram_write(ts, HX_CONFIG + low, cfg + low,
				    ALIGN(high, 4) - low);
	if (!ret && overlay)
		ret = hx_sram_write(ts, overlay_addr, overlay, overlay_len);
	if (!ret)
		ret = hx_reg_write(ts, 0x10007ffc, 0x66);
	if (!ret)
		ret = hx_reg_write(ts, 0x10007294, 0);
out:
	kfree(cfg);
	return ret;
}

static int hx_boot(struct hx_ts *ts)
{
	const struct firmware *fw;
	u32 v;
	int ret, i;

	ret = request_firmware(&fw, ts->fw_name, &ts->spi->dev);
	if (ret)
		return ret;

	/* Vendor power-on: assert reset, then release it. */
	gpiod_set_value_cansleep(ts->reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(50);

	ret = hx_burst(ts, true);
	if (!ret)
		ret = hx_reg_read(ts, 0x900000d0, &v, sizeof(v));
	if (!ret && (v >> 8) != 0x83102d)
		ret = -ENODEV;
	if (!ret)
		hx_sys_reset(ts);
	if (!ret) {
		hx_sense_off(ts);
		ret = hx_load_image(ts, fw);
	}
	release_firmware(fw);
	if (ret)
		return ret;

	/* Vendor hx_dis_rload_0f(): disable flash reload, verify it stuck. */
	for (i = 0; i < 10; i++) {
		hx_reg_write(ts, 0x10007f00, 0x9aa9);
		if (hx_reg_read(ts, 0x10007f00, &v, sizeof(v)))
			break;
		if ((v & 0xffff) == 0x9aa9)
			break;
		usleep_range(5000, 5100);
	}
	msleep(10);

	/* Vendor himax_read_OPPO_FW_ver(): plain reads while MCU runs. */
	if (!hx_reg_read(ts, 0x10007014, &v, sizeof(v)))
		pr_info("hx83102d: fw id %08x\n", v);
	if (!hx_reg_read(ts, 0x10007084, &v, sizeof(v)))
		pr_info("hx83102d: cfg/fw version %08x\n", v);
	if (!hx_reg_read(ts, 0x10007000, &v, sizeof(v)))
		pr_info("hx83102d: cid version %08x\n", v);
	msleep(10);

	/* Vendor himax_sense_on(0x00): interface, unlock, sys reset, reload. */
	ret = hx_sense_on(ts);
	msleep(10);

	if (!hx_reg_read(ts, 0x900000a8, &v, sizeof(v)))
		pr_info("hx83102d: sense status a8=%02x\n", v & 0xff);
	if (!hx_reg_read(ts, 0x9000005c, &v, sizeof(v)))
		pr_info("hx83102d: sense lock 5c=%02x\n", v & 0xff);
	return ret;
}

static int hx_read_frame(struct hx_ts *ts, u8 *frame)
{
	u8 cmd = 0, dir = 0;
	int i, ret;

	/* Vendor himax_read_event_stack(): AHB burst off, read 0x30, burst on. */
	ret = hx_burst(ts, false);
	if (!ret)
		ret = hx_bus_write(ts, 0x11, &cmd, 1);
	if (!ret)
		ret = hx_bus_read(ts, 0x30, frame, 56);
	cmd = 1;
	hx_bus_write(ts, 0x11, &cmd, 1);
	if (ret)
		return ret;
	for (i = 0; i < 56; i++)
		if (frame[i])
			return 0;

	/* Some firmware revisions also want the AHB direction set first. */
	hx_bus_write(ts, 0x0c, &dir, 1);
	return hx_bus_read(ts, 0x30, frame, 56);
}

static irqreturn_t hx_irq(int irq, void *arg)
{
	struct hx_ts *ts = arg;
	u8 frame[56];
	unsigned int count;
	int i, ret;
	u8 sum = 0;

	ret = hx_read_frame(ts, frame);
	if (ret)
		return IRQ_HANDLED;

	for (i = 0; i < sizeof(frame); i++)
		sum += frame[i];

	if (sum && !ts->dbg_frames) {
		ts->dbg_frames++;
		pr_info("hx83102d frame: %*ph\n", (int)sizeof(frame), frame);
	}
	/* All-zero means the controller is not scanning; vendor treats it as ESD. */
	if (!sum || (sum & 0xff))
		return IRQ_HANDLED;

	count = frame[52] == 0xff ? 0 : frame[52] & 0x0f;
	if (count > HX_POINTS)
		count = HX_POINTS;
	for (i = 0; i < count; i++) {
		u16 x = get_unaligned_be16(frame + 4 * i);
		u16 y = get_unaligned_be16(frame + 4 * i + 2);
		u8 w = frame[40 + i];

		if (x == 0xffff || y == 0xffff || x > ts->props.max_x ||
		    y > ts->props.max_y)
			continue;
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->props, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, w ? w : 1);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	return IRQ_HANDLED;
}

static void hx_poll(struct work_struct *work)
{
	struct hx_ts *ts = container_of(to_delayed_work(work), struct hx_ts, poll);

	hx_irq(0, ts);
	schedule_delayed_work(&ts->poll, msecs_to_jiffies(8));
}

static void hx_cancel_poll(void *data)
{
	struct hx_ts *ts = data;

	cancel_delayed_work_sync(&ts->poll);
}

static int hx_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct hx_ts *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	spi_set_drvdata(spi, ts);
	ret = device_property_read_string(dev, "firmware-name", &ts->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "missing firmware-name\n");
	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "VDD unavailable\n");
	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "reset unavailable\n");
	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "Himax HX83102D";
	ts->input->id.bustype = BUS_SPI;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 719, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 1599, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->props);
	ret = input_mt_init_slots(ts->input, HX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = hx_boot(ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start %s\n", ts->fw_name);
	ret = input_register_device(ts->input);
	if (ret)
		return ret;
	/* The EINT line stays silent on this board: poll the report register. */
	INIT_DELAYED_WORK(&ts->poll, hx_poll);
	ret = devm_add_action_or_reset(dev, hx_cancel_poll, ts);
	if (ret)
		return ret;
	schedule_delayed_work(&ts->poll, msecs_to_jiffies(8));
	return 0;
}

static int hx_suspend(struct device *dev)
{
	struct hx_ts *ts = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&ts->poll);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	gpiod_set_value_cansleep(ts->reset, 1);
	return 0;
}

static int hx_resume(struct device *dev)
{
	struct hx_ts *ts = dev_get_drvdata(dev);
	int ret = hx_boot(ts);

	if (!ret)
		schedule_delayed_work(&ts->poll, msecs_to_jiffies(8));
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hx_pm, hx_suspend, hx_resume);
static const struct of_device_id hx_of_match[] = {
	{ .compatible = "himax,hx83102d" }, {}
};
MODULE_DEVICE_TABLE(of, hx_of_match);

static const struct spi_device_id hx_ids[] = {
	{ "hx83102d" }, {}
};
MODULE_DEVICE_TABLE(spi, hx_ids);

static struct spi_driver hx_driver = {
	.driver = {
		.name = "himax-hx83102d",
		.of_match_table = hx_of_match,
		.pm = pm_sleep_ptr(&hx_pm),
	},
	.id_table = hx_ids,
	.probe = hx_probe,
};
module_spi_driver(hx_driver);

MODULE_FIRMWARE(HX_FW_NAME);
MODULE_DESCRIPTION("Himax HX83102D no-flash SPI touchscreen");
MODULE_LICENSE("GPL");
