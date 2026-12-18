// SPDX-License-Identifier: GPL-2.0-only
/* Himax HX83102D SPI touchscreen, Oppo zero-flash protocol. */
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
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

#define HX_RELOAD_STATUS0	0x10007f00
#define HX_RELOAD_STATUS1	0x100072c0

/* A silent MCU reports all-zero frames; re-init it after ~4 s of zeros.
 * HX_RECOVER_MIN_INTERVAL (~8 s) spaces attempts out, and healthy data
 * refills the recovery budget. */
#define HX_ZERO_RECOVER_FRAMES	250
#define HX_RECOVER_MAX		3
#define HX_RECOVER_MIN_INTERVAL	(8 * HZ)

#define HX_MODE_SWITCH		0x10007294
#define HX_MODE_SWITCH_OFF	0xC30C

struct hx_ts {
	struct spi_device *spi;
	struct gpio_desc *reset;
	struct input_dev *input;
	struct touchscreen_properties props;
	const char *fw_name;
	const struct firmware *fw;
	struct delayed_work poll;
	unsigned int zero_frames;
	unsigned int recoveries;
	unsigned int spi_errors;
	unsigned int data_logged;
	unsigned int multi_logged;
	unsigned long last_recovery;
	bool touch_down;
	u8 wbuf[16];
	u8 tx[HX_CHUNK + 6];
};

/*
 * The vendor writes through a kmalloc'd staging buffer (their VMAP_STACK path
 * uses spi_write_then_read(), whose buffer is DMA-safe).  Keep the same
 * property here: never hand a stack buffer to the SPI core.
 */
static int hx_bus_write(struct hx_ts *ts, u8 cmd, const void *data, size_t len)
{
	if (len > sizeof(ts->wbuf) - 2)
		return -EINVAL;
	ts->wbuf[0] = 0xf2;
	ts->wbuf[1] = cmd;
	memcpy(ts->wbuf + 2, data, len);
	return spi_write(ts->spi, ts->wbuf, len + 2);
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

/* Vendor himax_flash_write_burst(): 4-byte addr + 4-byte data, no burst
 * register access.  Vendor uses this where touching 0x13/0x0d is unwanted. */
static int hx_reg_write_raw(struct hx_ts *ts, u32 addr, u32 val)
{
	u8 buf[8];

	put_unaligned_le32(addr, buf);
	put_unaligned_le32(val, buf + 4);
	return hx_bus_write(ts, 0x00, buf, sizeof(buf));
}

/* Vendor himax_register_write() for up to four bytes. */
static int hx_reg_write(struct hx_ts *ts, u32 addr, u32 val)
{
	int ret = hx_burst(ts, false);

	if (ret)
		return ret;
	return hx_reg_write_raw(ts, addr, val);
}

/* Write and read back, so a dead write path can never go unnoticed again. */
static int hx_write_check(struct hx_ts *ts, const char *what, u32 addr,
			  u32 val, u32 mask)
{
	u32 rb = 0;
	int ret;

	ret = hx_reg_write(ts, addr, val);
	if (ret) {
		pr_err("hx83102d: %s [%08x] <= %08x WRITE ERROR %d\n",
		       what, addr, val, ret);
		return ret;
	}
	ret = hx_reg_read(ts, addr, &rb, sizeof(rb));
	if (ret) {
		pr_err("hx83102d: %s [%08x] <= %08x, readback error %d\n",
		       what, addr, val, ret);
		return ret;
	}
	if ((rb & mask) != (val & mask)) {
		pr_err("hx83102d: %s [%08x] <= %08x, readback %08x MISMATCH\n",
		       what, addr, val, rb);
		return -EIO;
	}
	pr_debug("hx83102d: %s [%08x] <= %08x, readback %08x OK\n",
		 what, addr, val, rb);
	return 0;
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

/* Read the SRAM back and compare: proves the download actually landed. */
static void hx_verify(struct hx_ts *ts, const char *tag, u32 addr,
		      const u8 *src, size_t len)
{
	u32 first, last, got;
	int ret;

	if (len < 4) {
		pr_debug("hx83102d: verify %s skipped (%zu bytes)\n", tag, len);
		return;
	}
	first = get_unaligned_le32(src);
	last = get_unaligned_le32(src + len - 4);

	ret = hx_reg_read(ts, addr, &got, sizeof(got));
	pr_debug("hx83102d: verify %s @%08x+0 exp %08x got %08x %s\n", tag,
		 addr, first, got, ret ? "(read error)" :
		 (got == first ? "OK" : "MISMATCH"));
	ret = hx_reg_read(ts, addr + len - 4, &got, sizeof(got));
	pr_debug("hx83102d: verify %s @%08x+%zx exp %08x got %08x %s\n", tag,
		 addr, len - 4, last, got, ret ? "(read error)" :
		 (got == last ? "OK" : "MISMATCH"));
}

/* Vendor himax_mcu_Calculate_CRC_with_AP(): CRC32C over LE words. */
static u32 hx_ap_crc(const u8 *p, size_t len)
{
	u32 crc = 0xffffffff;
	size_t i;
	int j;

	for (i = 0; i < len / 4; i++) {
		crc ^= get_unaligned_le32(p + 4 * i);
		for (j = 0; j < 32; j++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x82f63b78 : crc >> 1;
	}
	return crc;
}

/* Vendor himax_hw_check_CRC(): let the MCU CRC its own SRAM, 0 = match. */
static u32 hx_hw_crc(struct hx_ts *ts, u32 addr, size_t len)
{
	u32 v = 0;
	int i;

	(void)hx_reg_write(ts, 0x80050020, addr);
	(void)hx_reg_write(ts, 0x80050028, 0x00990000 | ((len / 4) & 0xffff));
	for (i = 0; i < 100; i++) {
		if (hx_reg_read(ts, 0x80050000, &v, sizeof(v)))
			return 0xffffffff;
		if (!(v & 1))
			break;
		usleep_range(1000, 1100);
	}
	if (hx_reg_read(ts, 0x80050018, &v, sizeof(v)))
		return 0xffffffff;
	return v;
}

/* Verify the whole region, not just the two words hx_verify() samples. */
static void hx_crc_check(struct hx_ts *ts, const char *tag, u32 addr,
			 const u8 *buf, size_t len)
{
	u32 ap, hw;

	if (len < 4 || (len & 3)) {
		pr_debug("hx83102d: crc %s skipped (%zu bytes)\n", tag, len);
		return;
	}
	ap = hx_ap_crc(buf, len);
	hw = hx_hw_crc(ts, addr, len);
	pr_debug("hx83102d: crc %s @%08x len %zu: hw %08x ap %08x %s\n",
		 tag, addr, len, hw, ap,
		 hw == ap ? "OK" : "MISMATCH (SRAM differs from file)");
}

/*
 * Vendor himax_sram_write_crc_check() (code/overlay want HW CRC 0) and the
 * cfg retry loop in hx83102d_nf_zf_part_info() (HW CRC must equal AP CRC).
 * Retry the whole rewrite up to 10 times instead of trusting two words.
 */
static int hx_sram_write_checked(struct hx_ts *ts, const char *tag, u32 addr,
				 const u8 *src, size_t len, bool zero_crc)
{
	u32 ap = (len >= 4 && !(len & 3)) ? hx_ap_crc(src, len) : 0;
	u32 expect = zero_crc ? 0 : ap;
	u32 hw = 0xffffffff;
	int i, ret = 0;

	for (i = 0; i < 10; i++) {
		ret = hx_sram_write(ts, addr, src, len);
		if (ret)
			break;
		hw = hx_hw_crc(ts, addr, len);
		pr_debug("hx83102d: crc %s try %d @%08x len %zu: hw %08x ap %08x expect %08x %s\n",
			 tag, i + 1, addr, len, hw, ap, expect,
			 hw == expect ? "OK" : "RETRY");
		if (hw == expect)
			return 0;
		usleep_range(2000, 2100);
	}
	if (!ret)
		ret = -EIO;
	pr_err("hx83102d: crc %s FAILED after %d tries (hw %08x expect %08x)\n",
	       tag, i + 1, hw, expect);
	return ret;
}

/* Vendor himax_mcu_sys_reset(). */
static int hx_sys_reset(struct hx_ts *ts)
{
	u8 val;
	u32 st = 0;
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
		if ((st & 0xffff) == 0x0200) {
			pr_debug("hx83102d: sys reset done, e4=%08x try %d\n",
				 st, i + 1);
			return 0;
		}
	}
	pr_debug("hx83102d: sys reset did not ack, e4=%08x\n", st);
	return 0;
}

/*
 * Vendor himax_sense_off(): lock 0x5c=0xa5, wait for 0x87, then release the
 * TCON/ADC so the MCU SRAM is accessible for the download.
 */
static int hx_sense_off(struct hx_ts *ts)
{
	u32 a8 = 0xffffffff, lock = 0xffffffff;
	u8 val8;
	int cnt, i;

	for (cnt = 0; cnt < 50; cnt++) {
		if (cnt == 0 || ((lock & 0xff) != 0xa5 &&
				 (lock & 0xff) != 0x00 &&
				 (lock & 0xff) != 0x87)) {
			hx_reg_write_raw(ts, 0x9000005c, 0xa5);
			if (cnt == 0) {
				u32 rb = 0;

				if (!hx_reg_read(ts, 0x9000005c, &rb, sizeof(rb)))
					pr_debug("hx83102d: sense-off lock <= a5 readback %08x\n", rb);
			}
		}
		usleep_range(1000, 1100);
		if (hx_reg_read(ts, 0x900000a8, &a8, sizeof(a8)))
			return -EIO;
		if (cnt < 3 || !(cnt % 10))
			pr_debug("hx83102d: sense-off[%d] a8=%02x 5c=%02x\n",
				 cnt, a8 & 0xff, lock & 0xff);
		if ((a8 & 0xff) != 0x05)
			break;
		usleep_range(10000, 11000);
		if (hx_reg_read(ts, 0x9000005c, &lock, sizeof(lock)))
			return -EIO;
		if ((lock & 0xff) == 0x87)
			break;
	}
	pr_debug("hx83102d: sense-off lock loop: a8=%02x 5c=%02x cnt=%d\n",
		 a8 & 0xff, lock & 0xff, cnt + 1);

	for (i = 0; i < 15; i++) {
		val8 = 0x27;
		hx_bus_write(ts, 0x31, &val8, 1);
		val8 = 0x95;
		hx_bus_write(ts, 0x32, &val8, 1);
		if (hx_reg_read(ts, 0x900000a8, &a8, sizeof(a8)))
			return -EIO;
		pr_debug("hx83102d: sense-off safe[%d] a8=%02x\n", i, a8 & 0xff);
		if ((a8 & 0xff) == 0x0c) {
			hx_reg_write_raw(ts, 0x80020020, 0);
			usleep_range(1000, 1100);
			hx_reg_write_raw(ts, 0x80020020, 1);
			hx_reg_write_raw(ts, 0x80020094, 0);
			usleep_range(1000, 1100);
			hx_reg_write_raw(ts, 0x80020094, 1);
			pr_debug("hx83102d: sense-off complete (tcon/adc reset)\n");
			return 0;
		}
		usleep_range(10000, 11000);
		hx_sys_reset(ts);
	}
	pr_err("hx83102d: sense-off FAILED a8=%02x\n", a8 & 0xff);
	return -ETIMEDOUT;
}

/* Vendor himax_interface_on(): knock the AHB then leave it at 0x0d=0x10. */
static int hx_interface_on(struct hx_ts *ts)
{
	u8 a = 0, b = 0;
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
	pr_debug("hx83102d: interface on: 13=%02x 0d=%02x after %d try %s\n",
		 a, b, i + 1, (a == 0x31 && b == 0x10) ? "OK" : "FAIL");
	return (a == 0x31 && b == 0x10) ? 0 : -ETIMEDOUT;
}

/* Vendor himax_hx83102d_reload_to_active(). */
static int hx_reload_to_active(struct hx_ts *ts)
{
	u32 st = 0;
	int i, ret;

	for (i = 0; i < 10; i++) {
		ret = hx_reg_write(ts, 0x90000048, 0xec);
		if (ret)
			return ret;
		usleep_range(1000, 1100);
		ret = hx_reg_read(ts, 0x90000048, &st, sizeof(st));
		if (ret)
			return ret;
		if ((st & 0xffff) == 0x01ec) {
			pr_debug("hx83102d: reload_to_active done, 48=%08x try %d\n",
				 st, i + 1);
			return 0;
		}
		if (i < 3)
			pr_debug("hx83102d: reload_to_active[%d] 48=%08x\n", i, st);
	}
	pr_err("hx83102d: reload_to_active FAILED, 48=%08x\n", st);
	return -ETIMEDOUT;
}

/* Vendor himax_sense_on(0): interface on, 5c=0, sys reset, reload to active. */
static int hx_sense_on(struct hx_ts *ts)
{
	int ret;

	ret = hx_interface_on(ts);
	if (ret)
		return ret;
	ret = hx_reg_write_raw(ts, 0x9000005c, 0);
	if (ret)
		return ret;
	ret = hx_sys_reset(ts);
	if (ret)
		return ret;
	return hx_reload_to_active(ts);
}

/*
 * Vendor hx_dis_rload_0f(): write A9 9A 00 00 to 0x10007f00 and require ALL
 * four bytes to read back, otherwise retry.  The old low-16-bit check hid
 * the upper half coming back as 9A A9.
 */
static int hx_reload_disabled(struct hx_ts *ts)
{
	u32 v = 0;
	int i;

	for (i = 0; i < 10; i++) {
		int ret = hx_reg_write_raw(ts, 0x10007f00, 0x00009aa9);

		if (ret)
			break;
		if (hx_reg_read(ts, 0x10007f00, &v, sizeof(v)))
			break;
		pr_debug("hx83102d: reload disable try %d [10007f00]=%08x want 00009aa9 %s\n",
			 i + 1, v, v == 0x00009aa9 ? "OK" : "RETRY");
		if (v == 0x00009aa9)
			return 0;
		usleep_range(5000, 5100);
	}
	pr_debug("hx83102d: reload disable FAILED [10007f00]=%08x\n", v);
	return -EIO;
}

/* Vendor himax_read_FW_ver(): the MCU posts 0x3aa3/0x72c0 once it is up. */
static int hx_wait_reload_ok(struct hx_ts *ts)
{
	u32 a = 0, b = 0;
	int i;

	for (i = 0; i < 200; i++) {
		hx_reg_read(ts, HX_RELOAD_STATUS0, &a, sizeof(a));
		hx_reg_read(ts, HX_RELOAD_STATUS1, &b, sizeof(b));
		if ((a & 0xffff) == 0x3aa3 || (b & 0xffff) == 0x72c0) {
			pr_debug("hx83102d: fw reload OK after %d ms (10=%08x c0=%08x)\n",
				 i * 10, a, b);
			return 0;
		}
		msleep(10);
	}
	pr_debug("hx83102d: fw reload NOT OK (10=%08x c0=%08x)\n", a, b);
	return -ETIMEDOUT;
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
	u32 hdr, n, code_len, overlay_addr = 0, overlay_len = 0, overlay_off = 0;
	int overlay_id = -1;
	u32 low = SZ_64K, high = 0, legacy_idx = 0;
	u8 *cfg;
	int i, ret;

	if (fw->size < SZ_64K)
		return -EINVAL;
	if (fw->size == SZ_64K) {
		pr_debug("hx83102d: legacy 64K image\n");
		ret = hx_sram_write(ts, HX_CODE, fw->data, SZ_64K);
		pr_debug("hx83102d: code 64K write -> %d\n", ret);
		if (!ret)
			hx_verify(ts, "code", HX_CODE, fw->data, SZ_64K);
		for (i = 0; !ret && i < ARRAY_SIZE(fixed); i++) {
			ret = hx_sram_write(ts, fixed[i].addr,
					    fw->data + fixed[i].off, fixed[i].len);
			if (!ret)
				hx_verify(ts, "cfg", fixed[i].addr,
					  fw->data + fixed[i].off, fixed[i].len);
		}
		return ret;
	}
	hdr = !memchr_inv(fw->data, 0, 8) && fw->data[14] == 0x87 ? SZ_1K : 0;
	if (fw->size < hdr + SZ_64K + 16)
		return -EINVAL;
	table = fw->data + hdr + SZ_64K;
	n = table[12];
	code_len = get_unaligned_le16(table + 4);
	pr_debug("hx83102d: image size %zu hdr %u parts %u code_len %u\n",
		 fw->size, hdr, n, code_len);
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
			overlay_off = off;
			overlay_id = tagged ? p[13] : -1;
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
	pr_debug("hx83102d: cfg range %05x..%05x, overlay @%08x len %u id %d off %06x\n",
		 low, high, overlay_addr, overlay_len, overlay_id, overlay_off);
	/* Vendor hx83102d_nf_zf_part_info(): code is CRC-checked (HW CRC
	 * must be 0) BEFORE cfg and before the overlay replaces 0x7800.. */
	ret = hx_sram_write_checked(ts, "code-early", HX_CODE, fw->data + hdr,
				    code_len, true);
	pr_debug("hx83102d: code-early write+crc (%u bytes) -> %d\n",
		 code_len, ret);
	if (!ret)
		hx_verify(ts, "code", HX_CODE, fw->data + hdr, code_len);
	if (!ret) {
		ret = hx_sram_write_checked(ts, "cfg", HX_CONFIG + low,
					    cfg + low, ALIGN(high, 4) - low,
					    false);
		pr_debug("hx83102d: cfg write+crc (%u bytes) -> %d\n",
			 ALIGN(high, 4) - low, ret);
	}
	if (!ret && overlay) {
		/* Vendor himax_sram_write_crc_check(): HW CRC must be 0. */
		ret = hx_sram_write_checked(ts, "overlay", overlay_addr, overlay,
					    overlay_len, true);
		pr_debug("hx83102d: overlay write+crc -> %d\n", ret);
	}
	if (!ret && overlay)
		hx_crc_check(ts, "code-after-overlay", HX_CODE, fw->data + hdr,
			     code_len);
	if (!ret)
		(void)hx_write_check(ts, "overlay ack", 0x10007ffc, 0x66,
				     ~0U);
	/*
	 * Vendor himax_mcu_firmware_update_0f(): after the download and the
	 * overlay handshake, write the mode-switch word from firmware offset
	 * 0xC30C into SRAM @0x10007294 via fp_write_sram_0f().  Zeroing it
	 * leaves the MCU out of reporting mode.
	 */
	if (!ret) {
		u32 mode_sw, rb = 0;

		if (fw->size < HX_MODE_SWITCH_OFF + 4) {
			ret = -EINVAL;
			goto out;
		}
		mode_sw = get_unaligned_le32(fw->data + HX_MODE_SWITCH_OFF);
		/* Vendor fp_clean_sram_0f(mode_switch, 4, 0) first. */
		{
			static const u8 zero4[4];

			(void)hx_sram_write(ts, HX_MODE_SWITCH, zero4, 4);
		}
		ret = hx_sram_write(ts, HX_MODE_SWITCH,
				    fw->data + HX_MODE_SWITCH_OFF, 4);
		pr_debug("hx83102d: mode switch @%08x <= %08x (fw+0x%x) write -> %d\n",
			 HX_MODE_SWITCH, mode_sw, HX_MODE_SWITCH_OFF, ret);
		if (!ret) {
			if (hx_reg_read(ts, HX_MODE_SWITCH, &rb, sizeof(rb)))
				pr_err("hx83102d: mode switch readback error\n");
			else if (rb != mode_sw)
				pr_err("hx83102d: mode switch readback %08x MISMATCH\n",
				       rb);
			else
				pr_debug("hx83102d: mode switch readback OK\n");
		}
	}
out:
	kfree(cfg);
	return ret;
}

/*
 * Keep the firmware cached from probe: the file only exists while the
 * initramfs is mounted, so a later recovery (or resume) cannot reload it
 * from the rootfs.  Still fall back to request_firmware() and cache on
 * success if probe did not leave an image behind.
 */
static const struct firmware *hx_get_fw(struct hx_ts *ts)
{
	const struct firmware *fw;
	int ret;

	if (ts->fw)
		return ts->fw;
	ret = request_firmware(&fw, ts->fw_name, &ts->spi->dev);
	if (ret)
		return ERR_PTR(ret);
	ts->fw = fw;
	return fw;
}

static void hx_put_fw(void *data)
{
	struct hx_ts *ts = data;

	if (!ts->fw)
		return;
	release_firmware(ts->fw);
	ts->fw = NULL;
}

static int hx_boot(struct hx_ts *ts)
{
	const struct firmware *fw;
	u32 v = 0, ic_id = 0;
	int ret;

	fw = hx_get_fw(ts);
	if (IS_ERR(fw))
		return PTR_ERR(fw);

	/* Vendor power-on: assert reset, then release it. */
	gpiod_set_value_cansleep(ts->reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(50);

	ret = hx_burst(ts, true);
	if (!ret)
		ret = hx_reg_read(ts, 0x900000d0, &v, sizeof(v));
	if (ret)
		goto err;
	ic_id = v;
	if ((v >> 8) != 0x83102d) {
		ret = -ENODEV;
		goto err;
	}

	hx_sys_reset(ts);

	/* Vendor himax_read_FW_ver(): the id registers are read from SRAM. */
	ret = hx_sense_off(ts);
	if (ret)
		goto err;

	/* Vendor himax_power_on_init(): raw-out + DSRAM func select, then a
	 * full sense_on(0) before the update flow restarts with reset. */
	(void)hx_write_check(ts, "rawout", 0x800204f4, 0, ~0U);
	(void)hx_write_check(ts, "dsram", 0x10007ffc, 0, ~0U);
	ret = hx_sense_on(ts);
	if (ret)
		goto err;

	/* Vendor hx83102d_nf_zf_part_info(): sys_reset + sense_off again. */
	hx_sys_reset(ts);
	ret = hx_sense_off(ts);
	if (ret)
		goto err;

	ret = hx_load_image(ts, fw);
	if (ret)
		goto err;

	/* Vendor hx_dis_rload_0f(): disable flash reload, require all 4 bytes. */
	if (hx_reload_disabled(ts))
		pr_warn("hx83102d: reload disable not verified\n");
	msleep(10);

	/* Vendor himax_read_FW_ver(): sense on, then wait for the MCU. */
	ret = hx_sense_on(ts);
	if (!ret)
		ret = hx_wait_reload_ok(ts);
	if (ret)
		goto err;

	hx_sense_off(ts);
	if (!hx_reg_read(ts, 0x10007004, &v, sizeof(v)))
		pr_debug("hx83102d: panel/fw ver %08x\n", v);
	if (!hx_reg_read(ts, 0x10007014, &v, sizeof(v)))
		pr_debug("hx83102d: fw id %08x\n", v);
	if (!hx_reg_read(ts, 0x10007084, &v, sizeof(v)))
		pr_debug("hx83102d: cfg/fw ver %08x\n", v);
	if (!hx_reg_read(ts, 0x10007000, &v, sizeof(v)))
		pr_debug("hx83102d: cid ver %08x\n", v);
	msleep(10);

	/*
	 * Do NOT clear 0x10007ffc here: the vendor leaves the overlay
	 * handshake reply (0x66) in place across the final sense_on.
	 * Clearing it boots the FW without its report code loaded.
	 */
	ret = hx_sense_on(ts);
	if (ret)
		goto err;
	/* Vendor himax_mcu_0f_operation() ends here (himax_sense_on(0)).
	 * Do not overwrite it with the 0x18=0x55 overlay/sys_rst variant;
	 * give the MCU time to finish reloading before polling. */
	msleep(300);
	pr_info("hx83102d: ready (ic %08x, fw %zu bytes)\n", ic_id, fw->size);
	return 0;
err:
	pr_err("hx83102d: boot failed %d\n", ret);
	return ret;
}

/*
 * Bounded, rate-limited MCU re-init.  Recovery budget is refilled whenever a
 * healthy report arrives, and the minimum interval keeps idle/repeated faults
 * from re-downloading firmware in a loop.
 */
static void hx_recover(struct hx_ts *ts, const char *why, unsigned int frames)
{
	int ret;

	if (ts->recoveries >= HX_RECOVER_MAX)
		return;
	if (ts->last_recovery &&
	    time_before(jiffies, ts->last_recovery + HX_RECOVER_MIN_INTERVAL))
		return;

	ts->last_recovery = jiffies;
	pr_info("hx83102d: recovery %u/%u (%s, %u frames)\n",
		ts->recoveries + 1, HX_RECOVER_MAX, why, frames);
	if (ts->touch_down) {
		ts->touch_down = false;
		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
	}
	ret = hx_boot(ts);
	if (ret)
		pr_warn("hx83102d: recovery failed %d\n", ret);
	else
		ts->recoveries++;
	if (ret) {
		/*
		 * Do not charge the budget when re-init failed: the TDDI
		 * shares its power rails with the panel, so attempts made
		 * while the display is blanked cannot reach the MCU.  Keep
		 * zero_frames saturated so hx_recover() retries (throttled
		 * by HX_RECOVER_MIN_INTERVAL) once the panel powers it back.
		 */
		ts->spi_errors = 0;
		return;
	}
	ts->zero_frames = 0;
	ts->spi_errors = 0;
}

static int hx_read_frame(struct hx_ts *ts, u8 *frame)
{
	u8 cmd = 0;
	int ret;

	/* Vendor himax_read_event_stack(): AHB burst off, read 0x30, burst on. */
	ret = hx_burst(ts, false);
	if (!ret)
		ret = hx_bus_write(ts, 0x11, &cmd, 1);
	if (!ret)
		ret = hx_bus_read(ts, 0x30, frame, 56);
	/* Do not re-enable the report gate after a failed read: a wedged
	 * controller would just stall for a second timeout. */
	if (ret)
		return ret;
	cmd = 1;
	return hx_bus_write(ts, 0x11, &cmd, 1);
}

static void hx_log_frame(const u8 *frame, unsigned int count)
{
	char line[256];
	unsigned int i;
	int n = 0;

	for (i = 0; i < count && i < HX_POINTS; i++) {
		u16 x = get_unaligned_be16(frame + 4 * i);
		u16 y = get_unaligned_be16(frame + 4 * i + 2);
		u8 w = frame[40 + i];

		n += scnprintf(line + n, sizeof(line) - n, " [%u]=(%u,%u,w%u)",
			       i, x, y, w);
		if (n >= sizeof(line) - 32)
			break;
	}
	pr_info("hx83102d: touch count=%u%s\n", count, line);
}

static irqreturn_t hx_irq(int irq, void *arg)
{
	struct hx_ts *ts = arg;
	u8 frame[56];
	unsigned int count;
	int i, ret;
	u16 sum = 0;
	bool reported = false;

	ret = hx_read_frame(ts, frame);
	if (ret) {
		ts->spi_errors++;
		if (ts->spi_errors == 1 || !(ts->spi_errors % 100))
			pr_warn_ratelimited("hx83102d: SPI read failed %d (%u in a row)\n",
					    ret, ts->spi_errors);
		if (ts->touch_down) {
			ts->touch_down = false;
			input_mt_sync_frame(ts->input);
			input_sync(ts->input);
		}
		/* A timed-out SPI transfer means the controller stalled, not
		 * the MCU: hx_boot() needs the same bus and cannot help. */
		if (ts->spi_errors >= 20 && ret != -ETIMEDOUT)
			hx_recover(ts, "SPI errors", ts->spi_errors);
		return IRQ_HANDLED;
	}
	ts->spi_errors = 0;

	for (i = 0; i < sizeof(frame); i++)
		sum += frame[i];

	/* Vendor checksum: the 56 report bytes must sum to a multiple of 256.
	 * All-zero frames are the vendor's ESD/MCU-fault state. */
	if (!sum || (sum & 0xff)) {
		if (!sum) {
			ts->zero_frames++;
			if (ts->zero_frames >= HX_ZERO_RECOVER_FRAMES)
				hx_recover(ts, "MCU silent",
					   ts->zero_frames);
		}
		if (ts->touch_down) {
			ts->touch_down = false;
			input_mt_sync_frame(ts->input);
			input_sync(ts->input);
		}
		return IRQ_HANDLED;
	}
	if (ts->zero_frames >= 50)
		pr_info("hx83102d: data resumed after %u zero frames\n",
			ts->zero_frames);
	ts->zero_frames = 0;
	/* Healthy data proves the MCU is alive: refill the recovery budget. */
	ts->recoveries = 0;

	count = frame[52] == 0xff ? 0 : frame[52] & 0x0f;
	if (count > HX_POINTS)
		count = HX_POINTS;

	if (count && (ts->data_logged < 10 ||
		      (count > 1 && ts->multi_logged < 10))) {
		hx_log_frame(frame, count);
		if (count > 1)
			ts->multi_logged++;
		else
			ts->data_logged++;
	}

	for (i = 0; i < count; i++) {
		u16 x = get_unaligned_be16(frame + 4 * i);
		u16 y = get_unaligned_be16(frame + 4 * i + 2);
		u8 w = frame[40 + i];

		if (x == 0xffff || y == 0xffff || x > ts->props.max_x ||
		    y > ts->props.max_y)
			continue;
		reported = true;
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->props, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, w ? w : 1);
	}
	ts->touch_down = reported;
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	return IRQ_HANDLED;
}

static void hx_poll(struct work_struct *work)
{
	struct hx_ts *ts = container_of(to_delayed_work(work), struct hx_ts, poll);
	unsigned int delay = 16;

	hx_irq(0, ts);
	/* If the MCU/SPI is unresponsive, back off instead of hammering the
	 * bus with 16 ms timeouts (log storm + busy workqueue). */
	if (ts->spi_errors)
		delay = ts->spi_errors >= 5 ? 1000 : 100;
	schedule_delayed_work(&ts->poll, msecs_to_jiffies(delay));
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
	/* Fetch once while the initramfs is mounted; keep it for recovery. */
	ret = devm_add_action_or_reset(dev, hx_put_fw, ts);
	if (ret)
		return ret;
	ret = request_firmware(&ts->fw, ts->fw_name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "firmware %s unavailable\n",
				     ts->fw_name);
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
	schedule_delayed_work(&ts->poll, msecs_to_jiffies(16));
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

	ts->recoveries = 0;
	ts->last_recovery = 0;
	ts->spi_errors = 0;
	if (!ret)
		ts->zero_frames = 0;
	schedule_delayed_work(&ts->poll, msecs_to_jiffies(16));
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
