// SPDX-License-Identifier: GPL-2.0
/*
 * STP host bridge over a BTIF 8250 serial port (serdev).
 *
 * This is a userspace-hardware-tested transport: BTIF is exposed as a plain
 * 8250 tty (mediatek,mtk-btif) and this driver speaks STP framing over it,
 * registering an stp_host so existing stp_bt/raw_wmt clients can attach.
 */
#include <linux/completion.h>
#include <linux/crc-ccitt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/serdev.h>
#include <linux/stp.h>
#include <linux/workqueue.h>

extern bool consys_init_ready;


#define STP_HDR_SIZE		4
#define STP_TRAILER_SIZE	2
#define STP_MAX_PAYLOAD		0x0fff

#define WMT_OPCODE_STP_CONF	4
#define WMT_QUERY_STP_CMD	{ 0x01, 0x04, 0x01, 0x00, 0x04 }
#define WMT_SET_STP_CMD		{ 0x01, 0x04, 0x05, 0x00, 0x03, \
				  0xdb, 0x0e, 0x68, 0x01 }

enum stp_rx_state {
	STP_RX_SYNC,
	STP_RX_TYPE,
	STP_RX_LEN,
	STP_RX_CKSUM,
	STP_RX_DATA,
	STP_RX_CRC1,
	STP_RX_CRC2,
};

struct stp_serdev {
	struct stp_host host;
	struct serdev_device *serdev;
	struct device *dev;
	struct mutex tx_lock;
	struct delayed_work hif_work;
	bool full_mode;
	bool open;
	u8 txseq;
	u8 txack;
	u8 tx_frame[STP_HDR_SIZE + STP_MAX_PAYLOAD + STP_TRAILER_SIZE];

	enum stp_rx_state rx_state;
	u8 rx_b0, rx_b1, rx_seq, rx_ack, rx_resync, rx_chan, rx_crc_lo;
	bool rx_nak;
	u16 rx_len, rx_count;
	u8 rx_buf[STP_MAX_PAYLOAD + 1];
	unsigned long rx_bad_crc, rx_bad_cksum, rx_frames, rx_resyncs;
};

static void stp_serdev_rx_reset(struct stp_serdev *b)
{
	b->rx_state = STP_RX_SYNC;
	b->rx_resync = 0;
}

static void stp_serdev_rx_byte(struct stp_serdev *b, u8 c)
{
	u8 cksum;

	switch (b->rx_state) {
	case STP_RX_SYNC:
		if (c == 0x55)
			return;
		if (c == 0x7f) {
			b->rx_resync++;
			if (b->rx_resync >= 4) {
				b->rx_resyncs++;
				b->rx_resync = 0;
				dev_info_ratelimited(b->dev, "STP RX resync\n");
			}
			return;
		}
		b->rx_resync = 0;
		if ((c & 0xc0) == 0x80) {
			b->rx_b0 = c;
			b->rx_seq = (c >> 3) & 7;
			b->rx_ack = c & 7;
			b->rx_state = STP_RX_TYPE;
		}
		return;
	case STP_RX_TYPE:
		b->rx_b1 = c;
		b->rx_nak = !!(c & 0x80);
		b->rx_chan = (c & 0x70) >> 4;
		b->rx_len = (c & 0x0f) << 8;
		b->rx_state = STP_RX_LEN;
		return;
	case STP_RX_LEN:
		b->rx_len |= c;
		b->rx_state = STP_RX_CKSUM;
		return;
	case STP_RX_CKSUM:
		cksum = (b->rx_b0 + b->rx_b1 + (u8)b->rx_len) & 0xff;
		if (b->full_mode && cksum != c) {
			b->rx_bad_cksum++;
			dev_warn_ratelimited(b->dev, "STP bad csum got=%02x calc=%02x\n", c, cksum);
			stp_serdev_rx_reset(b);
			return;
		}
		if (b->rx_len == 0) {
			if (b->full_mode)
				b->txack = b->rx_seq;
			stp_serdev_rx_reset(b);
			return;
		}
		if (b->rx_len > STP_MAX_PAYLOAD) {
			stp_serdev_rx_reset(b);
			return;
		}
		b->rx_count = 0;
		b->rx_state = STP_RX_DATA;
		return;
	case STP_RX_DATA:
		b->rx_buf[b->rx_count++] = c;
		if (b->rx_count == b->rx_len)
			b->rx_state = STP_RX_CRC1;
		return;
	case STP_RX_CRC1:
		b->rx_crc_lo = c;
		b->rx_state = STP_RX_CRC2;
		return;
	case STP_RX_CRC2:
		if (b->full_mode) {
			u16 calc = crc_ccitt(0, b->rx_buf, b->rx_len);
			u16 got = b->rx_crc_lo | ((u16)c << 8);
			if (calc != got) {
				b->rx_bad_crc++;
				dev_warn_ratelimited(b->dev, "STP CRC fail got=%04x calc=%04x len=%u\n", got, calc, b->rx_len);
				stp_serdev_rx_reset(b);
				return;
			}
			b->txack = b->rx_seq;
		}
		b->rx_frames++;
		dev_info_ratelimited(b->dev, "STP RX chan=%u len=%u seq=%u ack=%u: %*ph\n",
				     b->rx_chan, b->rx_len, b->rx_seq, b->rx_ack,
				     (int)min_t(u16, b->rx_len, 32), b->rx_buf);
		stp_host_rx(&b->host, b->rx_chan, b->rx_buf, b->rx_len);
		stp_serdev_rx_reset(b);
		return;
	}
}

static size_t stp_serdev_receive_buf(struct serdev_device *serdev,
				      const u8 *data, size_t count)
{
	struct stp_serdev *b = serdev_device_get_drvdata(serdev);
	size_t i;

	for (i = 0; i < count; i++)
		stp_serdev_rx_byte(b, data[i]);
	return count;
}

static const struct serdev_device_ops stp_serdev_ops = {
	.receive_buf = stp_serdev_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

static int stp_serdev_xmit(struct stp_host *host, u8 chan,
			   const void *buf, size_t len)
{
	struct stp_serdev *b = host->priv;
	u8 *frame = b->tx_frame;
	u16 crc;
	int ret;

	if (!b || !buf || len > STP_MAX_PAYLOAD)
		return -EMSGSIZE;

	mutex_lock(&b->tx_lock);
	frame[0] = 0x80;
	frame[1] = ((chan & 0x7) << 4) | ((len >> 8) & 0xf);
	frame[2] = len & 0xff;
	if (b->full_mode) {
		frame[0] |= ((b->txseq & 7) << 3) | (b->txack & 7);
		frame[3] = (frame[0] + frame[1] + frame[2]) & 0xff;
		crc = crc_ccitt(0, buf, len);
		frame[STP_HDR_SIZE + len] = crc & 0xff;
		frame[STP_HDR_SIZE + len + 1] = (crc >> 8) & 0xff;
	} else {
		frame[3] = 0x00;
		frame[STP_HDR_SIZE + len] = 0x00;
		frame[STP_HDR_SIZE + len + 1] = 0x00;
	}
	memcpy(frame + STP_HDR_SIZE, buf, len);

	ret = serdev_device_write_buf(b->serdev, frame, STP_HDR_SIZE + len + STP_TRAILER_SIZE);
	if (ret >= 0) {
		dev_info_ratelimited(b->dev, "STP TX chan=%u len=%zu mode=%s: %*ph\n",
				     chan, len, b->full_mode ? "full" : "mand",
				     (int)min_t(size_t, len, 32), buf);
		if (b->full_mode)
			b->txseq = (b->txseq + 1) & 7;
		ret = len;
	}
	mutex_unlock(&b->tx_lock);
	return ret;
}

static void stp_serdev_hif_work(struct work_struct *work)
{
	struct stp_serdev *b = container_of(to_delayed_work(work),
					    struct stp_serdev, hif_work);

	/* [UNVERIFIED] HIF switch (QUERY/SET_STP) disabled for bring-up:
	 * it triggered STP resync/repeated-event flood on MT6765 BTIF path.
	 */
	dev_info(b->dev, "HIF switch skipped (mandatory mode)\n");
	(void)b;
}

static int stp_serdev_open(struct stp_host *host)
{
	struct stp_serdev *b = host->priv;

	if (!consys_init_ready)
		return -EPROBE_DEFER;

	b->open = true;
	schedule_delayed_work(&b->hif_work, msecs_to_jiffies(100));
	return 0;
}

static void stp_serdev_close(struct stp_host *host)
{
	struct stp_serdev *b = host->priv;

	b->open = false;
	cancel_delayed_work_sync(&b->hif_work);
}

static const struct stp_host_ops stp_serdev_host_ops = {
	.open = stp_serdev_open,
	.close = stp_serdev_close,
	.xmit = stp_serdev_xmit,
};

static int stp_serdev_probe(struct serdev_device *serdev)
{
	struct stp_serdev *b;
	int ret;

	b = devm_kzalloc(&serdev->dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->serdev = serdev;
	b->dev = &serdev->dev;
	mutex_init(&b->tx_lock);
	INIT_DELAYED_WORK(&b->hif_work, stp_serdev_hif_work);
	stp_serdev_rx_reset(b);

	serdev_device_set_drvdata(serdev, b);
	serdev_device_set_client_ops(serdev, &stp_serdev_ops);

	ret = devm_serdev_device_open(&serdev->dev, serdev);
	if (ret)
		return ret;

	serdev_device_set_baudrate(serdev, 115200);
	serdev_device_set_flow_control(serdev, false);

	b->host.dev = &serdev->dev;
	b->host.ops = &stp_serdev_host_ops;
	b->host.priv = b;

	ret = stp_host_register(&b->host);
	if (ret)
		return ret;

	dev_info(&serdev->dev, "STP serdev bridge registered\n");
	return 0;
}

static void stp_serdev_remove(struct serdev_device *serdev)
{
	struct stp_serdev *b = serdev_device_get_drvdata(serdev);

	cancel_delayed_work_sync(&b->hif_work);
	stp_host_unregister(&b->host);
}

static const struct of_device_id stp_serdev_of_match[] = {
	{ .compatible = "mediatek,mt6765-stp-btif" },
	{}
};
MODULE_DEVICE_TABLE(of, stp_serdev_of_match);

static struct serdev_device_driver stp_serdev_driver = {
	.probe = stp_serdev_probe,
	.remove = stp_serdev_remove,
	.driver = {
		.name = "stp-btif-serdev",
		.of_match_table = stp_serdev_of_match,
	},
};
module_serdev_device_driver(stp_serdev_driver);

MODULE_DESCRIPTION("STP host bridge over BTIF serdev");
MODULE_LICENSE("GPL");
