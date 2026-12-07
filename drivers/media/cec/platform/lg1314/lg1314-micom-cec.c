// SPDX-License-Identifier: GPL-2.0
/*
 * HDMI-CEC of LG1314 (LJ9 / OLED55B9PLA) TVs, through the standby MICOM (MFD
 * child of lg1314-micom). The MICOM drives the CEC line; the host exchanges
 * whole frames with it, as stock tvservice does (DIL_MICOM_SendCecData,
 * MICOM_Task):
 *
 *   {0x49}                     host CEC ready (CECM_READY)
 *   {0x48, 0x00, 0x01}         CEC mode on (CECM_SETMODE)
 *   {0x47, id, frame[8]}       transmit; id 1..254, echoed with the result
 *   event 0xa3, query 0xa3     -> {id, result}: 1 = acknowledged
 *   event 0xa2, query 0xa2     -> received frame[20]
 *   event 0xa5, query 0xa5     -> forwarded frame[3]: the one that woke the TV
 *                              (e.g. a source's <Image View On>), read at resume
 *   {0x4f, 0x01}               CEC power sync: in standby, a device's <Image View On>
 *                              powers the TV on (stock CECP_SetSyncPowerMode)
 *
 * A frame is the CEC bit stream, MSB first: per block 8 data bits, EOM, ACK
 * (10 bits), zero-padded. The transmit command is 10 bytes, so at most 6 blocks
 * (header, opcode, 4 operands) go out: stock (DIL_MICOM_SendCecData) cuts longer
 * frames to 8 bytes, and a longer command stops the MICOM transmitting (no result)
 * for a minute or so. Longer messages are refused here.
 *
 * Every result must be collected (query 0xa3): until the host reads one, the
 * MICOM transmits nothing more and reports nothing.
 *
 * The MICOM receives (and acknowledges) frames for logical address 0 (TV) and
 * broadcasts only: a reply to another LA never arrives. So only LA 0 can be
 * claimed.
 *
 * The forwarded wake frame arrives before userspace is listening again (at resume
 * the framework even reconfigures the adapter by itself first): it's held until LA 0
 * is claimed and a follower (libCEC) is attached, for MICOM_CEC_FWD_WAIT at most, so
 * the TV learns who woke it.
 */

#include <linux/delay.h>
#include <linux/mfd/lg1314-micom.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <media/cec.h>

#define MICOM_CEC_CMD_TRANSMIT	0x47
#define MICOM_CEC_CMD_SETMODE	0x48
#define MICOM_CEC_CMD_READY	0x49
#define MICOM_CEC_CMD_SYNC_POWER	0x4f
#define MICOM_CEC_QRY_RX	0xa2
#define MICOM_CEC_QRY_RESULT	0xa3
#define MICOM_CEC_QRY_FORWARD	0xa5

#define MICOM_CEC_RX_LEN	20	/* 16 blocks of 10 bits */
#define MICOM_CEC_FWD_LEN	3
#define MICOM_CEC_TX_LEN	8	/* frame bytes of the transmit command */
#define MICOM_CEC_TX_MAX_MSG	6	/* blocks that fit in them */
#define MICOM_CEC_RESULT_ACK	1
#define MICOM_CEC_FWD_POLL_MS	100
#define MICOM_CEC_FWD_WAIT	100	/* polls: 10 s */

struct micom_cec {
	struct lg1314_micom *micom;
	struct device *dev;
	struct cec_adapter *adap;
	struct notifier_block nb;
	u8 next_id;
	u8 pending_id;		/* 0: none */
	bool pending_bcast;

	struct mutex fwd_lock;		/* the held forwarded frame */
	struct delayed_work fwd_work;
	struct cec_msg fwd_msg;		/* len 0: none */
	unsigned int fwd_polls;
};

/* Pack msg into the MICOM's bit stream; returns the frame length in bytes. */
static unsigned int micom_cec_pack(const struct cec_msg *msg, u8 *frame)
{
	unsigned int bit = 0, i, k;

	for (i = 0; i < msg->len; i++) {
		u16 block = msg->msg[i] << 2;

		if (i == msg->len - 1)
			block |= BIT(1);		/* EOM */
		block |= BIT(0);			/* ACK: initiator sends 1 */
		for (k = 0; k < 10; k++, bit++)
			if (block & BIT(9 - k))
				frame[bit / 8] |= BIT(7 - bit % 8);
	}
	return DIV_ROUND_UP(bit, 8);
}

static void micom_cec_unpack(const u8 *frame, unsigned int len, struct cec_msg *msg)
{
	unsigned int bit, k;

	msg->len = 0;
	for (bit = 0; bit + 10 <= len * 8 && msg->len < CEC_MAX_MSG_SIZE; bit += 10) {
		u16 block = 0;

		for (k = 0; k < 10; k++)
			block = block << 1 | !!(frame[(bit + k) / 8] & BIT(7 - (bit + k) % 8));
		msg->msg[msg->len++] = block >> 2;
		if (block & BIT(1))			/* EOM */
			break;
	}
}

static int micom_cec_enable(struct cec_adapter *adap, bool enable)
{
	static const u8 ready = MICOM_CEC_CMD_READY;
	static const u8 mode[] = { MICOM_CEC_CMD_SETMODE, 0x00, 0x01 };
	struct micom_cec *cec = cec_get_drvdata(adap);
	int ret;

	cec->pending_id = 0;
	if (!enable)
		return 0;
	ret = lg1314_micom_cmd(cec->micom, &ready, 1);
	if (ret)
		return ret;
	msleep(100);					/* as stock */
	return lg1314_micom_cmd(cec->micom, mode, sizeof(mode));
}

/* Wake on CEC; stock sets it again as CEC closes at shutdown, so do we (and at suspend) */
static void micom_cec_sync_power(struct micom_cec *cec)
{
	static const u8 cmd[] = { MICOM_CEC_CMD_SYNC_POWER, 0x01 };
	int ret = lg1314_micom_cmd(cec->micom, cmd, sizeof(cmd));

	if (ret)
		dev_warn(cec->dev, "CEC power sync: %d\n", ret);
}

static int micom_cec_log_addr(struct cec_adapter *adap, u8 logical_addr)
{
	if (logical_addr != CEC_LOG_ADDR_TV && logical_addr != CEC_LOG_ADDR_INVALID)
		return -EINVAL;
	return 0;
}

/* Someone to hand a frame for the TV to: LA 0 claimed, a follower attached */
static bool micom_cec_listening(struct cec_adapter *adap)
{
	bool ret;

	mutex_lock(&adap->lock);
	ret = adap->is_configured && (adap->log_addrs.log_addr_mask & BIT(CEC_LOG_ADDR_TV)) &&
	      adap->cec_follower;
	mutex_unlock(&adap->lock);
	return ret;
}

static void micom_cec_fwd_work(struct work_struct *work)
{
	struct micom_cec *cec = container_of(to_delayed_work(work), struct micom_cec, fwd_work);
	struct cec_msg msg;

	mutex_lock(&cec->fwd_lock);
	if (!cec->fwd_msg.len) {
		mutex_unlock(&cec->fwd_lock);
		return;
	}
	if (!micom_cec_listening(cec->adap)) {
		if (++cec->fwd_polls < MICOM_CEC_FWD_WAIT)
			schedule_delayed_work(&cec->fwd_work,
					      msecs_to_jiffies(MICOM_CEC_FWD_POLL_MS));
		else
			cec->fwd_msg.len = 0;
		mutex_unlock(&cec->fwd_lock);
		return;
	}
	msg = cec->fwd_msg;
	cec->fwd_msg.len = 0;
	mutex_unlock(&cec->fwd_lock);
	dev_dbg(cec->dev, "delivering held forwarded frame %*ph\n", msg.len, msg.msg);
	cec_received_msg(cec->adap, &msg);
}

static int micom_cec_transmit(struct cec_adapter *adap, u8 attempts,
			      u32 signal_free_time, struct cec_msg *msg)
{
	struct micom_cec *cec = cec_get_drvdata(adap);
	u8 buf[2 + MICOM_CEC_RX_LEN] = { MICOM_CEC_CMD_TRANSMIT };
	int ret;

	if (msg->len > MICOM_CEC_TX_MAX_MSG) {
		dev_dbg(cec->dev, "tx %*ph: too long for the MICOM\n", msg->len, msg->msg);
		return -EMSGSIZE;
	}
	if (++cec->next_id == 0xff)
		cec->next_id = 1;
	buf[1] = cec->next_id;
	micom_cec_pack(msg, buf + 2);

	WRITE_ONCE(cec->pending_bcast, cec_msg_is_broadcast(msg));
	WRITE_ONCE(cec->pending_id, buf[1]);
	ret = lg1314_micom_cmd(cec->micom, buf, 2 + MICOM_CEC_TX_LEN);
	if (ret)
		WRITE_ONCE(cec->pending_id, 0);
	dev_dbg(cec->dev, "tx id %u %*ph: %d\n", buf[1], msg->len, msg->msg, ret);
	return ret;
}

static void micom_cec_status(struct cec_adapter *adap, struct seq_file *file)
{
	struct micom_cec *cec = cec_get_drvdata(adap);

	seq_printf(file, "pending transmit id: %u\n", READ_ONCE(cec->pending_id));
}

static const struct cec_adap_ops micom_cec_ops = {
	.adap_enable	= micom_cec_enable,
	.adap_log_addr	= micom_cec_log_addr,
	.adap_transmit	= micom_cec_transmit,
	.adap_status	= micom_cec_status,
};

static void micom_cec_result(struct micom_cec *cec)
{
	u8 res[2];
	u8 id = READ_ONCE(cec->pending_id);
	bool ok;

	if (lg1314_micom_query(cec->micom, MICOM_CEC_QRY_RESULT, res, sizeof(res)))
		return;
	dev_dbg(cec->dev, "result id %u: %u (pending %u)\n", res[0], res[1], id);
	if (!id || res[0] != id)
		return;
	WRITE_ONCE(cec->pending_id, 0);
	/* a broadcast nobody rejects is a success, ACK bit or not */
	ok = res[1] == MICOM_CEC_RESULT_ACK || READ_ONCE(cec->pending_bcast);
	cec_transmit_attempt_done(cec->adap, ok ? CEC_TX_STATUS_OK : CEC_TX_STATUS_NACK);
}

static void micom_cec_receive(struct micom_cec *cec, u8 query, unsigned int len)
{
	struct cec_msg msg = {};
	u8 frame[MICOM_CEC_RX_LEN];

	if (lg1314_micom_query(cec->micom, query, frame, len))
		return;
	micom_cec_unpack(frame, len, &msg);
	dev_dbg(cec->dev, "rx %#04x %*ph -> %*ph\n", query, len, frame, msg.len, msg.msg);
	if (!msg.len)
		return;
	if (query == MICOM_CEC_QRY_FORWARD && !micom_cec_listening(cec->adap)) {
		mutex_lock(&cec->fwd_lock);
		cec->fwd_msg = msg;
		cec->fwd_polls = 0;
		mod_delayed_work(system_wq, &cec->fwd_work, msecs_to_jiffies(MICOM_CEC_FWD_POLL_MS));
		mutex_unlock(&cec->fwd_lock);
		return;
	}
	cec_received_msg(cec->adap, &msg);
}

static int micom_cec_event(struct notifier_block *nb, unsigned long type, void *data)
{
	struct micom_cec *cec = container_of(nb, struct micom_cec, nb);

	switch (type) {
	case LG1314_MICOM_EV_CEC_RESULT:
		micom_cec_result(cec);
		break;
	case LG1314_MICOM_EV_CEC_RX:
		micom_cec_receive(cec, MICOM_CEC_QRY_RX, MICOM_CEC_RX_LEN);
		break;
	case LG1314_MICOM_EV_CEC_FORWARD:
		micom_cec_receive(cec, MICOM_CEC_QRY_FORWARD, MICOM_CEC_FWD_LEN);
		break;
	default:
		return NOTIFY_DONE;
	}
	return NOTIFY_OK;
}

static void micom_cec_unregister_notifier(void *data)
{
	struct micom_cec *cec = data;

	lg1314_micom_unregister_event_notifier(cec->micom, &cec->nb);
	cancel_delayed_work_sync(&cec->fwd_work);
}

static void micom_cec_unregister_adapter(void *data)
{
	cec_unregister_adapter(data);
}

static int lg1314_micom_cec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct micom_cec *cec;
	int ret;

	cec = devm_kzalloc(dev, sizeof(*cec), GFP_KERNEL);
	if (!cec)
		return -ENOMEM;
	cec->micom = dev_get_drvdata(dev->parent);
	cec->dev = dev;
	mutex_init(&cec->fwd_lock);
	INIT_DELAYED_WORK(&cec->fwd_work, micom_cec_fwd_work);

	cec->adap = cec_allocate_adapter(&micom_cec_ops, cec, "lg1314-micom",
					 CEC_CAP_DEFAULTS, 1);
	ret = PTR_ERR_OR_ZERO(cec->adap);
	if (ret)
		return ret;
	ret = cec_register_adapter(cec->adap, dev);
	if (ret) {
		cec_delete_adapter(cec->adap);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, micom_cec_unregister_adapter, cec->adap);
	if (ret)
		return ret;

	cec->nb.notifier_call = micom_cec_event;
	ret = lg1314_micom_register_event_notifier(cec->micom, &cec->nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, micom_cec_unregister_notifier, cec);
	if (ret)
		return ret;

	/* the TV is the root of the HDMI tree */
	cec_s_phys_addr(cec->adap, 0, false);
	platform_set_drvdata(pdev, cec);
	micom_cec_sync_power(cec);
	return 0;
}

static void lg1314_micom_cec_shutdown(struct platform_device *pdev)
{
	struct micom_cec *cec = platform_get_drvdata(pdev);

	if (cec)
		micom_cec_sync_power(cec);
}

static int lg1314_micom_cec_suspend(struct device *dev)
{
	micom_cec_sync_power(dev_get_drvdata(dev));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(lg1314_micom_cec_pm_ops, lg1314_micom_cec_suspend, NULL);

static struct platform_driver lg1314_micom_cec_driver = {
	.driver = {
		.name	= "lg1314-micom-cec",
		.pm	= pm_sleep_ptr(&lg1314_micom_cec_pm_ops),
	},
	.probe	= lg1314_micom_cec_probe,
	.shutdown = lg1314_micom_cec_shutdown,
};
module_platform_driver(lg1314_micom_cec_driver);

MODULE_DESCRIPTION("LG1314 HDMI-CEC through the standby MICOM");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:lg1314-micom-cec");
