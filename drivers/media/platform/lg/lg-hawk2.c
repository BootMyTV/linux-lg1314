// SPDX-License-Identifier: GPL-2.0
/*
 * LG "HAWK2" HDMI 2.1 switch, between the HDMI connectors and the SoC's HDMI 2.0
 * receivers on LG's 2019 OLED TVs (B9 etc.). It owns the connectors' DDC, HPD and
 * EDID (EDIDs live in its flash and are picked by type/index) and forwards the
 * selected source to the SoC port with the same number.
 *
 * Host protocol (from tvservice's hdmi21sw_drv_* / hdmi21sw_ctl_*): 7-byte commands
 * {group | checksum << 4, opcode, p0..p4}, the checksum being the low nibble of the
 * sum of bytes 1..6; group 0xD = set, 0xE = get (a plain read of the answer follows).
 * The switch raises CMD_READY when it can take a command and again when the answer
 * is ready.
 *
 * Stock flow (hdmi21sw_ctl_polling_thread): wait for the boot magic, select the
 * EDID of every port, then poll the change flags. The switch drives HPD itself
 * after an EDID select. The receiver driver picks the source (lg_hawk2_select());
 * until it does, the source follows the port where 5V appeared last.
 *
 * eARC (tvservice AUDIO_SNDOUT_EARC_PeriodicTask, _AUDIO_SNDOUT_SPDIF_SetEARC_ARC):
 * the switch is the eARC transmitter on its HDMI 2 connector. Enabled once the switch
 * runs, it reports the link state (disconnected, connected, busy, legacy ARC); its
 * audio comes from an HDMI port (passthrough) or from the SoC's ARC line ("SoC" source
 * 5), muted until a source is picked. The SoC side asks for its audio to go out with
 * lg_hawk2_set_arc_audio(), or for an HDMI input's own audio (bitstreams, multichannel
 * as received) with lg_hawk2_set_earc_source().
 *
 * While the inputs' audio goes out over eARC, their EDIDs advertise what the eARC
 * receiver plays (its SADs and speaker allocation in place of the flash EDID's), so
 * sources send that; served as runtime EDIDs. Stock instead picks among fixed flash
 * EDIDs by a per-input "audio format" setting (SUMDSVC_CTRL_GetCurrentEdidForHDMI21Switch).
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <media/lg-hawk2.h>

#define HAWK2_PORTS		4
#define HAWK2_SET		0xd
#define HAWK2_GET		0xe

/* gets */
#define HAWK2_GET_FW_VER	0x00	/* 4 ASCII characters */
#define HAWK2_GET_SW_STATUS	0x01	/* 4 bytes, HAWK2_BOOT_MAGIC once booted */
#define HAWK2_GET_CHANGED	0x07	/* 4 bytes, clear on read */
#define HAWK2_GET_5V		0x06	/* port; 1 byte */
#define HAWK2_GET_TIMING	0x0b	/* port; 12 bytes (hdmi21sw_drv_get_rx_video_timing) */
#define HAWK2_GET_FRL		0x31	/* port; 1 byte, nonzero in FRL mode */
#define HAWK2_GET_RTEDID_OK	0x15	/* port; 1 byte, runtime EDID verify result */
#define HAWK2_GET_EDID		0x10	/* port; 256 bytes: the EDID served (blocks 0, 1) */
#define HAWK2_GET_EARC_STATUS	0x0c	/* 1 byte, enum hawk2_earc */
#define HAWK2_GET_EARC_CAPS	0x0d	/* 256 bytes: the receiver's capability data structure */
#define HAWK2_GET_EARC_LATENCY	0x0e	/* 1 byte: the receiver's audio latency, ms */
#define HAWK2_GET_EARC_AUDIO	0x0f	/* 3 bytes: sample rate code, channels - 1, codec */
/* sets */
#define HAWK2_SET_SOURCE	0x05	/* previous port, new port */
#define HAWK2_SET_EDID		0x12	/* port, type, index, user port */
#define HAWK2_SET_HPD		0x09	/* port, high */
#define HAWK2_SET_RTEDID_START	0x19	/* port */
#define HAWK2_SET_RTEDID_CHUNK	0x1a	/* chunk index, 4 bytes */
#define HAWK2_SET_AUDIO_MUTE	0x0d	/* eARC/ARC audio: 1 muted */
#define HAWK2_SET_AUDIO_SOURCE	0x0e	/* eARC/ARC audio source: current, new */
#define HAWK2_SET_EARC		0x0f	/* bit 0 eARC, bit 1 legacy ARC */
#define HAWK2_SET_EARC_LATENCY	0x11	/* video latency / 10 ms */

#define HAWK2_AUDIO_SOC		5	/* HDMISW_AUDIO_SOURCE_SOC5: the SoC's ARC line */
#define HAWK2_EARC_CONNECTOR	2	/* the connector the switch does (e)ARC on */
#define HAWK2_EARC_CAPS_LEN	256
#define HAWK2_EDID_LEN		256
#define HAWK2_EDID_SETTLE_MS	1000	/* after an EDID select, before reading it back */
#define HAWK2_HPD_PULSE_MS	500

/* HDMISW_EARC_CONNECT_STATUS */
enum hawk2_earc {
	HAWK2_EARC_DISCONNECTED,
	HAWK2_EARC_CONNECTED,
	HAWK2_EARC_BUSY,
	HAWK2_EARC_ARC,		/* legacy ARC (needs CEC to start) */
	HAWK2_EARC_UNKNOWN = -1,
};

#define HAWK2_BOOT_MAGIC	0x80336647
#define HAWK2_EDID_UHD		1	/* tvservice HDMI21SW_EDID_TYPE: 1 UHD, 2 FHD, 3 8K */
/*
 * UHD list entry (tvservice hdmi21sw_edid_list {video, audio, allm}): 0..8 video 2
 * or 1 (HDMI 2.0: up to 4K60), 9..14 video 3 (DEEPCOLOR_ON_8K: HDMI 2.1, FRL up to
 * 40 Gbps, 4K100/120). 9: video 3, audio 0, ALLM off.
 */
static unsigned int edid_index = 9;
module_param(edid_index, uint, 0644);
MODULE_PARM_DESC(edid_index, "HAWK2 UHD EDID list entry (0..14)");
#define HAWK2_EDID_ENTRIES	15

/* HAWK2_GET_CHANGED (hdmi21sw_drv_get_status_changed) */
#define CHG_EARC		BIT(1)
#define CHG_BOOT_DONE		BIT(2)
#define CHG_CHECKSUM_ERR	BIT(3)
#define CHG_5V(p)		BIT(7 + 5 * (p))
#define CHG_TIMING(p)		BIT(9 + 5 * (p))

#define HAWK2_POLL_MS		200
#define HAWK2_EARC_POLLS	5	/* eARC state read every 5 polls besides its change flag */
#define HAWK2_BOOT_TRIES	100	/* stock: 100 polls, then reboot the switch */
#define HAWK2_CMD_READY_US	1000000

struct lg_hawk2 {
	struct i2c_client *client;
	struct gpio_desc *reset;
	struct gpio_desc *standby;
	struct gpio_desc *cmd_ready;
	struct mutex lock;		/* command sequence */
	struct delayed_work work;
	u32 user_port[HAWK2_PORTS];	/* connector number (HDMI n) of each port */
	bool booted;
	unsigned int boot_polls;
	bool suspended;			/* the poll stays off */
	bool pwr5v[HAWK2_PORTS];
	int source;			/* -1: none selected yet */
	int prev_source;		/* stock sends the previous port along */
	int wanted;			/* lg_hawk2_select(); -1: follow 5V */
	unsigned int edid_applied;	/* edid_index in effect */
	u8 split[HAWK2_PORTS];		/* receiver ports the picture is split over */
	u16 width[HAWK2_PORTS];		/* of the picture received; 0: none */
	/* eARC, owned by the poll work; the receiver's data also read under earc_lock */
	struct mutex earc_lock;
	struct blocking_notifier_head earc_notifier;
	int earc;			/* enum hawk2_earc */
	unsigned int earc_polls;
	bool arc_audio_on;		/* eARC audio routed and unmuted */
	int earc_src_on;		/* the source applied: port, HAWK2_AUDIO_SOC; -1 none */
	bool arc_audio;			/* lg_hawk2_set_arc_audio() */
	int earc_src;			/* lg_hawk2_set_earc_source(): port, -1 the SoC */
	u8 earc_caps[HAWK2_EARC_CAPS_LEN];
	u8 earc_latency;
	/* input EDIDs with the eARC receiver's audio, owned by the poll work */
	bool earc_pass;			/* lg_hawk2_set_earc_source(): inputs' audio to eARC */
	u8 rx_caps[HAWK2_EARC_CAPS_LEN];	/* the last receiver's, kept over disconnects */
	unsigned int rx_caps_gen;	/* bumped when rx_caps change; 0: none seen yet */
	unsigned int edid_gen;		/* rx_caps_gen the input EDIDs were made for; 0 */
	bool rtedid_on;			/* runtime EDIDs served instead of the flash ones */
	unsigned long edid_selected;	/* jiffies of the last flash EDID select */
	u8 base_edid[HAWK2_PORTS][HAWK2_EDID_LEN];
	struct dentry *debugfs;
	char dbg_ans[3 * 128 + 2];
};

static int hawk2_wait_ready(struct lg_hawk2 *hw)
{
	int val;

	return read_poll_timeout(gpiod_get_value_cansleep, val, val > 0, 1000,
				 HAWK2_CMD_READY_US, false, hw->cmd_ready);
}

static int hawk2_cmd(struct lg_hawk2 *hw, u8 grp, u8 op, const u8 *par, unsigned int npar,
		     u8 *ans, unsigned int nans)
{
	u8 buf[7] = { 0, op };
	unsigned int i, sum = 0;
	int ret;

	memcpy(&buf[2], par, min(npar, 5u));
	for (i = 1; i < 7; i++)
		sum += buf[i];
	buf[0] = (grp & 0xf) | (sum & 0xf) << 4;

	mutex_lock(&hw->lock);
	ret = hawk2_wait_ready(hw);
	if (!ret)
		ret = i2c_master_send(hw->client, buf, sizeof(buf));
	if (ret >= 0 && nans) {
		ret = hawk2_wait_ready(hw);
		if (!ret)
			ret = i2c_master_recv(hw->client, ans, nans);
	}
	mutex_unlock(&hw->lock);
	return ret < 0 ? ret : 0;
}

static int hawk2_get(struct lg_hawk2 *hw, u8 op, int port, u8 *ans, unsigned int nans)
{
	u8 p = port;

	return hawk2_cmd(hw, HAWK2_GET, op, &p, port >= 0, ans, nans);
}

static int hawk2_set(struct lg_hawk2 *hw, u8 op, const u8 *par, unsigned int npar)
{
	return hawk2_cmd(hw, HAWK2_SET, op, par, npar, NULL, 0);
}

static int hawk2_get_u32(struct lg_hawk2 *hw, u8 op, u32 *val)
{
	u8 b[4];
	int ret = hawk2_get(hw, op, -1, b, sizeof(b));

	if (!ret)
		*val = get_unaligned_le32(b);
	return ret;
}

/* hdmi21sw_drv_gpio_reboot */
static void hawk2_reboot(struct lg_hawk2 *hw)
{
	dev_warn(&hw->client->dev, "rebooting the switch\n");
	gpiod_set_value_cansleep(hw->reset, 1);
	msleep(10);
	gpiod_set_value_cansleep(hw->reset, 0);
	hw->booted = false;
	hw->boot_polls = 0;
}

static void hawk2_select_source(struct lg_hawk2 *hw, int port)
{
	u8 par[2] = { hw->prev_source, port };
	int ret = hawk2_set(hw, HAWK2_SET_SOURCE, par, sizeof(par));

	if (ret) {
		dev_err(&hw->client->dev, "source %d: %d\n", port, ret);
		return;
	}
	dev_info(&hw->client->dev, "source: port %d (HDMI %u)\n", port, hw->user_port[port]);
	hw->prev_source = port;
	WRITE_ONCE(hw->source, port);
}

static void hawk2_update_5v(struct lg_hawk2 *hw, int port)
{
	u8 v;
	bool on;

	if (hawk2_get(hw, HAWK2_GET_5V, port, &v, 1))
		return;
	on = v & 1;
	if (on == hw->pwr5v[port])
		return;
	hw->pwr5v[port] = on;
	dev_info(&hw->client->dev, "port %d (HDMI %u): 5V %s\n", port, hw->user_port[port],
		 on ? "on" : "off");
	if (on && port != hw->source && hw->wanted < 0)
		hawk2_select_source(hw, port);
}

static void hawk2_select_edid(struct lg_hawk2 *hw)
{
	unsigned int idx = READ_ONCE(edid_index);
	int p, ret;

	if (idx >= HAWK2_EDID_ENTRIES)
		idx = 0;
	for (p = 0; p < HAWK2_PORTS; p++) {
		u8 par[4] = { p, HAWK2_EDID_UHD, idx, hw->user_port[p] };

		ret = hawk2_set(hw, HAWK2_SET_EDID, par, sizeof(par));
		if (ret)
			dev_err(&hw->client->dev, "port %d: EDID select: %d\n", p, ret);
	}
	hw->edid_applied = READ_ONCE(edid_index);
	hw->edid_selected = jiffies;
	hw->rtedid_on = false;
	hw->edid_gen = 0;
	dev_info(&hw->client->dev, "EDID: UHD entry %u\n", idx);
}

/* hdmi21sw_ctl_write_runtime_edid: served on @port until the next EDID select */
static int hawk2_write_rtedid(struct lg_hawk2 *hw, int port, const u8 *edid)
{
	u8 par[5], ok = 0;
	int i, ret;

	par[0] = port;
	ret = hawk2_set(hw, HAWK2_SET_RTEDID_START, par, 1);
	for (i = 0; !ret && i < HAWK2_EDID_LEN / 4; i++) {
		par[0] = i;
		memcpy(&par[1], &edid[i * 4], 4);
		ret = hawk2_set(hw, HAWK2_SET_RTEDID_CHUNK, par, 5);
	}
	if (!ret)
		ret = hawk2_get(hw, HAWK2_GET_RTEDID_OK, port, &ok, 1);
	dev_dbg(&hw->client->dev, "port %d: runtime EDID: %d, verify %u\n", port, ret, ok);
	return ret;
}

/* the sources on @mask's ports re-read the EDID on an HPD pulse */
static void hawk2_hpd_pulse(struct lg_hawk2 *hw, unsigned int mask)
{
	u8 hpd[2];
	int p;

	for (p = 0; p < HAWK2_PORTS; p++) {
		hpd[0] = p;
		hpd[1] = 0;
		if (mask & BIT(p))
			hawk2_set(hw, HAWK2_SET_HPD, hpd, 2);
	}
	msleep(HAWK2_HPD_PULSE_MS);
	for (p = 0; p < HAWK2_PORTS; p++) {
		hpd[0] = p;
		hpd[1] = 1;
		if (mask & BIT(p))
			hawk2_set(hw, HAWK2_SET_HPD, hpd, 2);
	}
}

/*
 * The audio of an eARC Capabilities Data Structure (version 1, then blocks {ID, length,
 * payload} until ID 0; block 1's payload is CTA-861 data blocks): its SADs (tag 1) and
 * speaker allocation (tag 4). Returns the SAD count.
 */
static unsigned int hawk2_cds_audio(const u8 *cds, unsigned int n, u8 (*sads)[3],
				    unsigned int max, u8 *spk, bool *has_spk)
{
	unsigned int i = 1, nsad = 0;

	*has_spk = false;
	if (!n || cds[0] != 1)
		return 0;
	while (i + 2 <= n && cds[i]) {
		unsigned int id = cds[i], blen = cds[i + 1];
		const u8 *p = cds + i + 2, *end = p + blen;

		if (i + 2 + blen > n)
			break;
		while (id == 1 && p < end) {
			unsigned int tag = p[0] >> 5, l = p[0] & 0x1f, k;

			if (p + 1 + l > end)
				break;
			for (k = 0; tag == 1 && k + 3 <= l && nsad < max; k += 3)
				memcpy(sads[nsad++], p + 1 + k, 3);
			if (tag == 4 && l >= 3) {
				memcpy(spk, p + 1, 3);
				*has_spk = true;
			}
			p += 1 + l;
		}
		i += 2 + blen;
	}
	return nsad;
}

static bool hawk2_edid_valid(const u8 *e)
{
	static const u8 hdr[8] = { 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0 };
	u8 s0 = 0, s1 = 0;
	int i;

	if (memcmp(e, hdr, sizeof(hdr)) || !e[126] || e[128] != 2 || e[130] < 4 ||
	    e[130] > 127)
		return false;
	for (i = 0; i < 128; i++) {
		s0 += e[i];
		s1 += e[128 + i];
	}
	return !s0 && !s1;
}

/*
 * @base with its CTA block's audio data block and speaker allocation replaced by the
 * given ones (where its audio block was); SADs that don't fit are left out (the
 * receiver lists its preferred formats first). Returns the SADs used, or an error.
 */
static int hawk2_edid_set_audio(const u8 *base, const u8 (*sads)[3], unsigned int nsad,
				const u8 *spk, bool has_spk, u8 *out)
{
	const u8 *c = base + 128;
	unsigned int d = c[2], ndtd = 0, fixed = 0, room, i, l, n = 0;
	u8 blocks[123], *o = out + 128, sum = 0;
	bool placed = false;

	/* detailed timings follow the data blocks: kept */
	while (d + 18 * (ndtd + 1) <= 127 && (c[d + 18 * ndtd] || c[d + 18 * ndtd + 1]))
		ndtd++;
	for (i = 4; i < d; i += 1 + l) {
		l = c[i] & 0x1f;
		if (i + 1 + l > d)
			return -EINVAL;
		if (c[i] >> 5 != 1 && c[i] >> 5 != 4)
			fixed += 1 + l;
	}
	if (4 + fixed + 18 * ndtd > 127)
		return -EINVAL;
	room = 127 - 4 - fixed - 18 * ndtd;
	if (has_spk && room >= 4 + 4)
		room -= 4;
	else
		has_spk = false;
	nsad = min3(nsad, 10u, room >= 1 ? (room - 1) / 3 : 0);
	if (!nsad)
		return -ENOSPC;

	for (i = 4; i <= d; i += 1 + l) {
		bool audio = i == d ? !placed : c[i] >> 5 == 1;

		l = i < d ? c[i] & 0x1f : 0;
		if (audio && !placed) {
			blocks[n++] = 1 << 5 | 3 * nsad;
			memcpy(&blocks[n], sads, 3 * nsad);
			n += 3 * nsad;
			if (has_spk) {
				blocks[n++] = 4 << 5 | 3;
				memcpy(&blocks[n], spk, 3);
				n += 3;
			}
			placed = true;
		}
		if (i == d)
			break;
		if (c[i] >> 5 != 1 && c[i] >> 5 != 4) {
			memcpy(&blocks[n], &c[i], 1 + l);
			n += 1 + l;
		}
	}

	memcpy(out, base, 128);
	memset(o, 0, 128);
	o[0] = c[0];
	o[1] = c[1];
	o[2] = 4 + n;
	o[3] = c[3] | BIT(6);		/* basic audio */
	memcpy(&o[4], blocks, n);
	memcpy(&o[4 + n], &c[d], 18 * ndtd);
	for (i = 0; i < 127; i++)
		sum += o[i];
	o[127] = -sum;
	return nsad;
}

/*
 * The inputs' EDIDs: the receiver's audio while the inputs' audio goes out over eARC
 * (as of the last receiver seen: a receiver in standby isn't worth a source's
 * re-handshake), the flash ones otherwise.
 */
static void hawk2_edid_audio_apply(struct lg_hawk2 *hw)
{
	struct device *dev = &hw->client->dev;
	u8 sads[10][3], spk[3], edid[HAWK2_EDID_LEN];
	unsigned int nsad, mask = 0;
	bool has_spk;
	int p, skip = -1, ret = 0;

	if (!READ_ONCE(hw->earc_pass) || !hw->rx_caps_gen) {
		if (hw->rtedid_on)
			hawk2_select_edid(hw);	/* the switch pulses HPD itself */
		return;
	}
	if (hw->edid_gen == hw->rx_caps_gen)
		return;
	nsad = hawk2_cds_audio(hw->rx_caps, sizeof(hw->rx_caps), sads, ARRAY_SIZE(sads), spk,
			       &has_spk);
	if (!nsad) {
		if (hw->rtedid_on)
			hawk2_select_edid(hw);
		hw->edid_gen = hw->rx_caps_gen;
		return;
	}
	if (!hw->rtedid_on) {
		/* the flash EDIDs as selected (the switch puts in each port's address) */
		if (time_before(jiffies, hw->edid_selected +
				msecs_to_jiffies(HAWK2_EDID_SETTLE_MS)))
			return;
		for (p = 0; p < HAWK2_PORTS && !ret; p++) {
			ret = hawk2_get(hw, HAWK2_GET_EDID, p, hw->base_edid[p], HAWK2_EDID_LEN);
			if (!ret && !hawk2_edid_valid(hw->base_edid[p]))
				ret = -EINVAL;
		}
		if (ret) {
			dev_err(dev, "port %d: EDID read: %d\n", p - 1, ret);
			hw->edid_gen = hw->rx_caps_gen;
			return;
		}
	}
	hw->edid_gen = hw->rx_caps_gen;
	/*
	 * The (e)ARC receiver's port keeps its flash EDID: the receiver doesn't read it,
	 * and loading one there drops the link (the switch cycles that port's HPD).
	 */
	if (hw->earc != HAWK2_EARC_DISCONNECTED && hw->earc != HAWK2_EARC_UNKNOWN)
		skip = lg_hawk2_connector_port(hw, HAWK2_EARC_CONNECTOR);
	for (p = 0; p < HAWK2_PORTS; p++) {
		if (p == skip)
			continue;
		ret = hawk2_edid_set_audio(hw->base_edid[p], sads, nsad, spk, has_spk, edid);
		if (ret >= 0)
			ret = hawk2_write_rtedid(hw, p, edid);
		if (ret < 0) {
			dev_err(dev, "port %d: runtime EDID: %d\n", p, ret);
			continue;
		}
		mask |= BIT(p);
	}
	if (!mask)
		return;
	hw->rtedid_on = true;
	hawk2_hpd_pulse(hw, mask);
	dev_info(dev, "EDID: the eARC receiver's audio (%u formats%s)\n", nsad,
		 has_spk ? ", speakers" : "");
}

/*
 * hdmi21sw_drv_get_rx_video_timing: {u16 width, height, htotal, vtotal; u32: frame
 * rate in 0.01 Hz [15:0], progressive [22], switch mode [27:24]}. Switch modes: 1
 * one to one, 2 split over two receiver ports, 3 over four, 4 duplicate, 5 8K.
 */
static void hawk2_read_timing(struct lg_hawk2 *hw, int port)
{
	u8 b[12], frl = 0, split;
	u32 w;

	if (hawk2_get(hw, HAWK2_GET_TIMING, port, b, sizeof(b))) {
		WRITE_ONCE(hw->split[port], 1);
		WRITE_ONCE(hw->width[port], 0);
		return;
	}
	WRITE_ONCE(hw->width[port], get_unaligned_le16(&b[0]));
	hawk2_get(hw, HAWK2_GET_FRL, port, &frl, 1);
	w = get_unaligned_le32(&b[8]);
	switch ((w >> 24) & 0xf) {
	case 2:
		split = 2;
		break;
	case 3:
		split = 4;
		break;
	default:
		split = 1;
	}
	WRITE_ONCE(hw->split[port], split);
	dev_info(&hw->client->dev, "port %d: %ux%u%s %u.%02u Hz, mode %u, frl %u [%*ph]\n",
		 port, get_unaligned_le16(&b[0]), get_unaligned_le16(&b[2]),
		 w & BIT(22) ? "p" : "i", (w & 0xffff) / 100, (w & 0xffff) % 100,
		 (w >> 24) & 0xf, frl, (int)sizeof(b), b);
}

static const char * const hawk2_earc_names[] = {
	[HAWK2_EARC_DISCONNECTED] = "disconnected",
	[HAWK2_EARC_CONNECTED] = "eARC",
	[HAWK2_EARC_BUSY] = "busy",
	[HAWK2_EARC_ARC] = "legacy ARC",
};

static const char *hawk2_earc_name(int st)
{
	return st >= 0 && st < ARRAY_SIZE(hawk2_earc_names) ? hawk2_earc_names[st] : "unknown";
}

/*
 * The SoC's audio, or an HDMI input's own (passthrough), out over eARC
 * (_AUDIO_SNDOUT_SPDIF_SetEARC_ARC(1, 1): AudioSourceChange(src, src) with src = the
 * input's hardware port or SOC5, video latency, unmute), or muted.
 */
static void hawk2_arc_audio_apply(struct lg_hawk2 *hw)
{
	int port = READ_ONCE(hw->earc_src);
	bool on = (READ_ONCE(hw->arc_audio) || port >= 0) && hw->earc == HAWK2_EARC_CONNECTED;
	u8 s = port >= 0 ? port : HAWK2_AUDIO_SOC;
	u8 src[2] = { s, s }, lat = 0, mute = !on;
	int ret = 0;

	if (on == hw->arc_audio_on && (!on || s == hw->earc_src_on))
		return;
	if (on) {
		ret = hawk2_set(hw, HAWK2_SET_AUDIO_SOURCE, src, sizeof(src));
		if (!ret)
			ret = hawk2_set(hw, HAWK2_SET_EARC_LATENCY, &lat, 1);
	}
	if (!ret)
		ret = hawk2_set(hw, HAWK2_SET_AUDIO_MUTE, &mute, 1);
	if (ret) {
		dev_err(&hw->client->dev, "eARC audio %s: %d\n", on ? "on" : "off", ret);
		return;
	}
	hw->arc_audio_on = on;
	hw->earc_src_on = on ? s : -1;
	if (!on)
		dev_info(&hw->client->dev, "eARC audio: muted\n");
	else if (s == HAWK2_AUDIO_SOC)
		dev_info(&hw->client->dev, "eARC audio: SoC\n");
	else
		dev_info(&hw->client->dev, "eARC audio: port %u (HDMI %u)\n", s, hw->user_port[s]);
}

/*
 * hdmi21sw_ctl_get_earc_amp_capability + _latency, once connected. The capability
 * data structure (version byte first, 1) takes a moment to arrive after the link is
 * up: stock (_AUDIO_SNDOUT_SetEARCCapability) re-reads it every 200 ms, 11 times at
 * most, while its first byte is 0.
 */
#define HAWK2_EARC_CAPS_TRIES	12
#define HAWK2_EARC_CAPS_MS	200

static void hawk2_earc_connected(struct lg_hawk2 *hw)
{
	struct device *dev = &hw->client->dev;
	u8 caps[HAWK2_EARC_CAPS_LEN] = {}, lat = 0;
	int i;

	for (i = 0; i < HAWK2_EARC_CAPS_TRIES; i++) {
		if (i)
			msleep(HAWK2_EARC_CAPS_MS);
		if (hawk2_get(hw, HAWK2_GET_EARC_CAPS, -1, caps, sizeof(caps)))
			dev_warn(dev, "eARC capabilities: read failed\n");
		else if (caps[0])
			break;
	}
	hawk2_get(hw, HAWK2_GET_EARC_LATENCY, -1, &lat, 1);
	if (caps[0] && memcmp(caps, hw->rx_caps, sizeof(caps))) {
		memcpy(hw->rx_caps, caps, sizeof(caps));
		if (!++hw->rx_caps_gen)
			hw->rx_caps_gen = 1;
	}
	mutex_lock(&hw->earc_lock);
	memcpy(hw->earc_caps, caps, sizeof(caps));
	hw->earc_latency = lat;
	mutex_unlock(&hw->earc_lock);
	dev_info(dev, "eARC receiver: latency %u ms, capabilities %*ph\n", hw->earc_latency,
		 16, hw->earc_caps);
}

static void hawk2_earc_poll(struct lg_hawk2 *hw)
{
	u8 st;

	if (hawk2_get(hw, HAWK2_GET_EARC_STATUS, -1, &st, 1))
		return;
	if (st != hw->earc) {
		dev_info(&hw->client->dev, "eARC: %s\n", hawk2_earc_name(st));
		mutex_lock(&hw->earc_lock);
		hw->earc = st;
		mutex_unlock(&hw->earc_lock);
		if (st == HAWK2_EARC_CONNECTED)
			hawk2_earc_connected(hw);
		blocking_notifier_call_chain(&hw->earc_notifier, st, NULL);
	}
	hawk2_arc_audio_apply(hw);
}

/*
 * API_AUDIO_SNDOUT_EARC_Init with eArcSupport on: eARC enabled, legacy ARC off (that
 * one needs CEC, which isn't there). The switch starts with its eARC audio muted.
 */
static void hawk2_earc_enable(struct lg_hawk2 *hw)
{
	u8 en = BIT(0);
	int ret = hawk2_set(hw, HAWK2_SET_EARC, &en, 1);

	if (ret)
		dev_err(&hw->client->dev, "eARC enable: %d\n", ret);
	mutex_lock(&hw->earc_lock);
	hw->earc = HAWK2_EARC_UNKNOWN;
	mutex_unlock(&hw->earc_lock);
	hw->arc_audio_on = true;	/* forces the mute state out */
	hw->earc_src_on = -1;		/* and the source */
	hw->earc_polls = 0;
	hawk2_earc_poll(hw);
}

/* hdmi21sw_ctl_polling_thread, BOOT_READY: EDID per port, then the active source */
static void hawk2_setup(struct lg_hawk2 *hw)
{
	struct device *dev = &hw->client->dev;
	u8 fw[4] = { '?', '?', '?', '?' };
	int p;

	hawk2_get(hw, HAWK2_GET_FW_VER, -1, fw, sizeof(fw));
	dev_info(dev, "switch ready, firmware %.4s\n", fw);
	for (p = 0; p < HAWK2_PORTS; p++) {
		WRITE_ONCE(hw->split[p], 1);
		WRITE_ONCE(hw->width[p], 0);
	}
	hawk2_select_edid(hw);
	if (hw->wanted >= 0)
		WRITE_ONCE(hw->source, hw->wanted);
	if (hw->source >= 0)
		hawk2_select_source(hw, hw->source);
	for (p = 0; p < HAWK2_PORTS; p++) {
		hw->pwr5v[p] = false;
		hawk2_update_5v(hw, p);
	}
	hawk2_earc_enable(hw);
}

static void hawk2_apply_wanted(struct lg_hawk2 *hw);

static void hawk2_work(struct work_struct *work)
{
	struct lg_hawk2 *hw = container_of(work, struct lg_hawk2, work.work);
	u32 val;
	int p;

	if (READ_ONCE(hw->suspended))
		return;
	if (!hw->booted) {
		if (!hawk2_get_u32(hw, HAWK2_GET_SW_STATUS, &val) && val == HAWK2_BOOT_MAGIC) {
			hw->booted = true;
			hawk2_get_u32(hw, HAWK2_GET_CHANGED, &val);	/* clear */
			hawk2_setup(hw);
		} else if (++hw->boot_polls >= HAWK2_BOOT_TRIES) {
			hawk2_reboot(hw);
		}
		goto out;
	}

	hawk2_apply_wanted(hw);
	if (hawk2_get_u32(hw, HAWK2_GET_CHANGED, &val))
		goto out;
	if (val & CHG_CHECKSUM_ERR) {
		hawk2_reboot(hw);
		goto out;
	}
	if (val & CHG_BOOT_DONE) {
		/* the switch restarted on its own: its EDID selection is gone */
		hw->booted = false;
		hw->boot_polls = 0;
		goto out;
	}
	if (hw->edid_applied != READ_ONCE(edid_index))
		hawk2_select_edid(hw);
	for (p = 0; p < HAWK2_PORTS; p++) {
		if (val & CHG_5V(p))
			hawk2_update_5v(hw, p);
		if (val & CHG_TIMING(p))
			hawk2_read_timing(hw, p);
	}
	if ((val & CHG_EARC) || ++hw->earc_polls >= HAWK2_EARC_POLLS) {
		hw->earc_polls = 0;
		hawk2_earc_poll(hw);
	} else {
		hawk2_arc_audio_apply(hw);
	}
	hawk2_edid_audio_apply(hw);
out:
	schedule_delayed_work(&hw->work, msecs_to_jiffies(HAWK2_POLL_MS));
}

/*
 * debugfs edid0..edid3: write a 256-byte EDID to serve on that port instead of the
 * flash one (stock hdmi21sw_ctl_write_runtime_edid, "debug purpose only"). It lasts
 * until the next EDID select (edid_index change, switch restart).
 */
static ssize_t hawk2_rtedid_write(struct file *file, const char __user *ubuf, size_t len,
				  loff_t *ppos)
{
	struct lg_hawk2 *hw = file_inode(file)->i_private;
	struct device *dev = &hw->client->dev;
	int port = file->f_path.dentry->d_name.name[4] - '0';
	u8 edid[HAWK2_EDID_LEN];
	int ret;

	if (*ppos || len != sizeof(edid))
		return -EINVAL;
	if (copy_from_user(edid, ubuf, sizeof(edid)))
		return -EFAULT;

	cancel_delayed_work_sync(&hw->work);
	ret = hawk2_write_rtedid(hw, port, edid);
	if (!ret)
		hawk2_hpd_pulse(hw, BIT(port));
	schedule_delayed_work(&hw->work, 0);
	dev_info(dev, "port %d: runtime EDID: %d\n", port, ret);
	if (ret)
		return ret;
	*ppos = len;
	return len;
}

/* debugfs get: write "op port len" (hex op, port -1 for none), read the answer in hex */
static ssize_t hawk2_dbg_get_write(struct file *file, const char __user *ubuf, size_t len,
				   loff_t *ppos)
{
	struct lg_hawk2 *hw = file_inode(file)->i_private;
	unsigned int op, n;
	int port, ret, i;
	u8 ans[128];
	char buf[32];

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%x %d %u", &op, &port, &n) != 3 || !n || n > sizeof(ans))
		return -EINVAL;
	ret = hawk2_get(hw, op, port, ans, n);
	if (ret)
		return ret;
	for (i = 0; i < n && 3 * i + 4 < sizeof(hw->dbg_ans); i++)
		snprintf(hw->dbg_ans + 3 * i, 4, "%02x ", ans[i]);
	strcat(hw->dbg_ans, "\n");
	return len;
}

static ssize_t hawk2_dbg_get_read(struct file *file, char __user *ubuf, size_t len,
				  loff_t *ppos)
{
	struct lg_hawk2 *hw = file_inode(file)->i_private;

	return simple_read_from_buffer(ubuf, len, ppos, hw->dbg_ans, strlen(hw->dbg_ans));
}

static const struct file_operations hawk2_dbg_get_fops = {
	.owner = THIS_MODULE,
	.write = hawk2_dbg_get_write,
	.read = hawk2_dbg_get_read,
};

/* debugfs set: write "op p0 .." (hex), a raw set command (experiments) */
static ssize_t hawk2_dbg_set_write(struct file *file, const char __user *ubuf, size_t len,
				   loff_t *ppos)
{
	struct lg_hawk2 *hw = file_inode(file)->i_private;
	unsigned int v[6];
	u8 par[5];
	char buf[48];
	int n, i, ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	n = sscanf(buf, "%x %x %x %x %x %x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
	if (n < 1)
		return -EINVAL;
	for (i = 1; i < n; i++)
		par[i - 1] = v[i];
	ret = hawk2_set(hw, v[0], par, n - 1);
	return ret ? ret : len;
}

/* debugfs earc: the link state, what the switch transmits, the receiver's data */
static int hawk2_dbg_earc_show(struct seq_file *m, void *unused)
{
	struct lg_hawk2 *hw = m->private;
	u8 st = 0xff, aud[3] = {};

	hawk2_get(hw, HAWK2_GET_EARC_STATUS, -1, &st, 1);
	hawk2_get(hw, HAWK2_GET_EARC_AUDIO, -1, aud, sizeof(aud));
	seq_printf(m, "state: %s (%u)\n", hawk2_earc_name(st), st);
	if (!READ_ONCE(hw->arc_audio_on))
		seq_puts(m, "audio: muted");
	else if (READ_ONCE(hw->earc_src_on) == HAWK2_AUDIO_SOC)
		seq_puts(m, "audio: SoC");
	else
		seq_printf(m, "audio: port %d", READ_ONCE(hw->earc_src_on));
	seq_printf(m, ", rate code %u, channels %u, codec %u\n", aud[0], aud[1] + 1, aud[2]);
	seq_printf(m, "input EDIDs: %s\n", READ_ONCE(hw->rtedid_on) ? "the receiver's audio" :
		   "flash");
	seq_printf(m, "receiver latency: %u ms\ncapabilities:\n", hw->earc_latency);
	seq_hex_dump(m, "", DUMP_PREFIX_OFFSET, 16, 1, hw->earc_caps, sizeof(hw->earc_caps),
		     false);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hawk2_dbg_earc);

static const struct file_operations hawk2_dbg_set_fops = {
	.owner = THIS_MODULE,
	.write = hawk2_dbg_set_write,
};

static const struct file_operations hawk2_rtedid_fops = {
	.owner = THIS_MODULE,
	.write = hawk2_rtedid_write,
};

struct lg_hawk2 *lg_hawk2_get(struct device_node *np)
{
	struct i2c_client *client = of_find_i2c_device_by_node(np);
	struct lg_hawk2 *hw;

	if (!client)
		return ERR_PTR(-EPROBE_DEFER);
	hw = i2c_get_clientdata(client);
	if (!hw || !try_module_get(client->dev.driver->owner)) {
		put_device(&client->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	return hw;
}
EXPORT_SYMBOL_GPL(lg_hawk2_get);

void lg_hawk2_put(struct lg_hawk2 *hw)
{
	module_put(hw->client->dev.driver->owner);
	put_device(&hw->client->dev);
}
EXPORT_SYMBOL_GPL(lg_hawk2_put);

int lg_hawk2_connector_port(struct lg_hawk2 *hw, unsigned int connector)
{
	int p;

	for (p = 0; p < HAWK2_PORTS; p++)
		if (hw->user_port[p] == connector)
			return p;
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(lg_hawk2_connector_port);

/* The receiver port the switch currently routes its source to, -1 for none. */
int lg_hawk2_source(struct lg_hawk2 *hw)
{
	return READ_ONCE(hw->source);
}
EXPORT_SYMBOL_GPL(lg_hawk2_source);

unsigned int lg_hawk2_split(struct lg_hawk2 *hw, int port)
{
	if (port < 0 || port >= HAWK2_PORTS)
		return 1;
	return READ_ONCE(hw->split[port]);
}
EXPORT_SYMBOL_GPL(lg_hawk2_split);

unsigned int lg_hawk2_width(struct lg_hawk2 *hw, int port)
{
	if (port < 0 || port >= HAWK2_PORTS)
		return 0;
	return READ_ONCE(hw->width[port]);
}
EXPORT_SYMBOL_GPL(lg_hawk2_width);

/* Runs from the poll work, which owns the switch state. */
static void hawk2_apply_wanted(struct lg_hawk2 *hw)
{
	int want = READ_ONCE(hw->wanted);

	if (want >= 0 && hw->booted && want != hw->source)
		hawk2_select_source(hw, want);
}

void lg_hawk2_select(struct lg_hawk2 *hw, int port)
{
	if (port >= HAWK2_PORTS)
		port = -1;
	WRITE_ONCE(hw->wanted, port);
	mod_delayed_work(system_wq, &hw->work, 0);
}
EXPORT_SYMBOL_GPL(lg_hawk2_select);

void lg_hawk2_set_arc_audio(struct lg_hawk2 *hw, bool on)
{
	WRITE_ONCE(hw->arc_audio, on);
	mod_delayed_work(system_wq, &hw->work, 0);
}
EXPORT_SYMBOL_GPL(lg_hawk2_set_arc_audio);

void lg_hawk2_set_earc_source(struct lg_hawk2 *hw, bool inputs, int port)
{
	WRITE_ONCE(hw->earc_pass, inputs);
	WRITE_ONCE(hw->earc_src, inputs && port >= 0 && port < HAWK2_PORTS ? port : -1);
	mod_delayed_work(system_wq, &hw->work, 0);
}
EXPORT_SYMBOL_GPL(lg_hawk2_set_earc_source);

int lg_hawk2_earc_caps(struct lg_hawk2 *hw, u8 *caps, unsigned int len, u8 *latency)
{
	int ret = -ENODATA;

	mutex_lock(&hw->earc_lock);
	if (hw->earc == HAWK2_EARC_CONNECTED && hw->earc_caps[0]) {
		memcpy(caps, hw->earc_caps, min_t(unsigned int, len, sizeof(hw->earc_caps)));
		*latency = hw->earc_latency;
		ret = 0;
	}
	mutex_unlock(&hw->earc_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(lg_hawk2_earc_caps);

int lg_hawk2_register_earc_notifier(struct lg_hawk2 *hw, struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&hw->earc_notifier, nb);
}
EXPORT_SYMBOL_GPL(lg_hawk2_register_earc_notifier);

int lg_hawk2_unregister_earc_notifier(struct lg_hawk2 *hw, struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&hw->earc_notifier, nb);
}
EXPORT_SYMBOL_GPL(lg_hawk2_unregister_earc_notifier);

static int hawk2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lg_hawk2 *hw;
	int ret;

	hw = devm_kzalloc(dev, sizeof(*hw), GFP_KERNEL);
	if (!hw)
		return -ENOMEM;
	hw->client = client;
	hw->source = -1;
	hw->wanted = -1;
	hw->earc = HAWK2_EARC_UNKNOWN;
	hw->earc_src = -1;
	hw->earc_src_on = -1;
	mutex_init(&hw->earc_lock);
	BLOCKING_INIT_NOTIFIER_HEAD(&hw->earc_notifier);
	memset(hw->split, 1, sizeof(hw->split));
	mutex_init(&hw->lock);
	i2c_set_clientdata(client, hw);

	ret = of_property_read_u32_array(dev->of_node, "lge,user-ports", hw->user_port,
					 HAWK2_PORTS);
	if (ret)
		return dev_err_probe(dev, ret, "lge,user-ports\n");

	/* stock hdmi21sw_drv_gpio_init: reset released, power-management (standby) off */
	hw->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(hw->reset))
		return dev_err_probe(dev, PTR_ERR(hw->reset), "reset gpio\n");
	hw->standby = devm_gpiod_get_optional(dev, "standby", GPIOD_OUT_LOW);
	if (IS_ERR(hw->standby))
		return dev_err_probe(dev, PTR_ERR(hw->standby), "standby gpio\n");
	hw->cmd_ready = devm_gpiod_get(dev, "cmd-ready", GPIOD_IN);
	if (IS_ERR(hw->cmd_ready))
		return dev_err_probe(dev, PTR_ERR(hw->cmd_ready), "cmd-ready gpio\n");

	INIT_DELAYED_WORK(&hw->work, hawk2_work);
	hw->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	{
		char name[8];
		int p;

		for (p = 0; p < HAWK2_PORTS; p++) {
			snprintf(name, sizeof(name), "edid%d", p);
			debugfs_create_file(name, 0200, hw->debugfs, hw, &hawk2_rtedid_fops);
		}
		debugfs_create_file("get", 0600, hw->debugfs, hw, &hawk2_dbg_get_fops);
		debugfs_create_file("set", 0200, hw->debugfs, hw, &hawk2_dbg_set_fops);
		debugfs_create_file("earc", 0400, hw->debugfs, hw, &hawk2_dbg_earc_fops);
	}
	schedule_delayed_work(&hw->work, 0);
	return 0;
}

static void hawk2_remove(struct i2c_client *client)
{
	struct lg_hawk2 *hw = i2c_get_clientdata(client);

	debugfs_remove_recursive(hw->debugfs);
	cancel_delayed_work_sync(&hw->work);
}

/* Released from standby, the switch boots afresh. */
static int hawk2_suspend(struct device *dev)
{
	struct lg_hawk2 *hw = dev_get_drvdata(dev);

	WRITE_ONCE(hw->suspended, true);
	cancel_delayed_work_sync(&hw->work);
	gpiod_set_value_cansleep(hw->standby, 1);
	return 0;
}

static int hawk2_resume(struct device *dev)
{
	struct lg_hawk2 *hw = dev_get_drvdata(dev);

	gpiod_set_value_cansleep(hw->standby, 0);
	hw->booted = false;
	hw->boot_polls = 0;
	WRITE_ONCE(hw->suspended, false);
	schedule_delayed_work(&hw->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hawk2_pm_ops, hawk2_suspend, hawk2_resume);

static const struct of_device_id hawk2_of_match[] = {
	{ .compatible = "lge,hawk2" },
	{ }
};
MODULE_DEVICE_TABLE(of, hawk2_of_match);

static struct i2c_driver hawk2_driver = {
	.probe = hawk2_probe,
	.remove = hawk2_remove,
	.driver = {
		.name = "lg-hawk2",
		.of_match_table = hawk2_of_match,
		.pm = pm_sleep_ptr(&hawk2_pm_ops),
	},
};
module_i2c_driver(hawk2_driver);

MODULE_DESCRIPTION("LG HAWK2 HDMI 2.1 switch");
MODULE_LICENSE("GPL");
