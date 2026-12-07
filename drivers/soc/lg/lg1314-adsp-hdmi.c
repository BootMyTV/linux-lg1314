// SPDX-License-Identifier: GPL-2.0
/*
 * LG1314 audio DSPs: HDMI input audio follows the picture. The HDMI receiver
 * (lge,hdmirx) knows the connector being shown (the display selects it) and
 * whether its audio is live; while it is, its port plays through the speakers'
 * mixer (lg1314-adsp-se.c).
 *
 * The receiver also owns the audio return channel (its port 0's ARC line and the
 * HDMI switch's eARC audio source): the ARC output turns it on through here. The
 * eARC receiver's capabilities come back the same way and become the eARC card's
 * ELD.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/workqueue.h>

#include <drm/drm_eld.h>

#include <media/lg1314-hdmirx.h>

#include "lg1314-adsp.h"

#define HDMI_LOOKUP_MS		1000
#define HDMI_LOOKUP_TRIES	120

struct adsp_hdmi {
	struct lg1314_adsp *adsp;
	struct device_node *np;
	struct lg1314_hdmirx *rx;
	struct notifier_block nb;
	struct delayed_work lookup;
	struct work_struct update;
	unsigned int tries;
	int port;			/* playing, -1: none */
	u32 rate;			/* its sample rate */
	struct mutex arc_lock;		/* adsp->arc, adsp->earc_src and the ones below */
	bool arc_set;			/* applied to the receiver */
	bool earc_pass_set;		/* applied */
	int earc_src_set;		/* applied: input port, -1 none */
};

/* arc_lock held (or no adsp_hdmi yet) */
static void adsp_hdmi_arc_apply(struct adsp_hdmi *h)
{
	bool on = h->adsp->arc;
	bool pass = h->adsp->earc_pass;
	int src = h->adsp->earc_src;

	if (!h->rx)
		return;
	if (on != h->arc_set) {
		lg1314_hdmirx_set_arc(h->rx, on);
		h->arc_set = on;
	}
	if (pass != h->earc_pass_set || src != h->earc_src_set) {
		lg1314_hdmirx_set_earc_source(h->rx, pass, src);
		h->earc_pass_set = pass;
		h->earc_src_set = src;
	}
}

/*
 * @inputs: the HDMI inputs' own audio out over eARC instead of the ARC output's, from
 * input @port (-1: none)
 */
void adsp_hdmi_set_earc_source(struct lg1314_adsp *adsp, bool inputs, int port)
{
	struct adsp_hdmi *h = adsp->hdmi;

	if (!h) {
		adsp->earc_pass = inputs;
		adsp->earc_src = port;
		return;
	}
	mutex_lock(&h->arc_lock);
	adsp->earc_pass = inputs;
	adsp->earc_src = port;
	adsp_hdmi_arc_apply(h);
	mutex_unlock(&h->arc_lock);
}

void adsp_hdmi_set_arc(struct lg1314_adsp *adsp, bool on)
{
	struct adsp_hdmi *h = adsp->hdmi;

	if (!h) {
		/* the outputs start before the HDMI glue: it applies this when it does */
		adsp->arc = on;
		return;
	}
	mutex_lock(&h->arc_lock);
	adsp->arc = on;
	adsp_hdmi_arc_apply(h);
	mutex_unlock(&h->arc_lock);
}

/*
 * HDMI 2.1 eARC Capabilities Data Structure -> ELD (the form ALSA's HDMI drivers give
 * players: CTA-861 SADs and speaker allocation). CDS: version 1, then blocks {ID,
 * length, payload} until ID 0; block 1's payload is CTA data blocks (tag 1 audio:
 * SADs, tag 4 speaker allocation). The receiver has no name in it. Returns the ELD
 * length, 0 for none.
 */
static int adsp_hdmi_cds_to_eld(struct device *dev, const u8 *cds, unsigned int n,
				u8 latency, u8 *eld, unsigned int eld_size)
{
	u8 sads[15][3], spk = 0;
	unsigned int i = 1, nsad = 0, len;

	if (!n || cds[0] != 1) {
		dev_warn(dev, "eARC: capabilities version %u\n", n ? cds[0] : 0);
		return 0;
	}
	while (i + 2 <= n && cds[i]) {
		unsigned int id = cds[i], blen = cds[i + 1];
		const u8 *p = cds + i + 2, *end = p + blen;

		if (i + 2 + blen > n)
			break;
		while (id == 1 && p < end) {
			unsigned int tag = p[0] >> 5, l = p[0] & 0x1f, k;

			if (p + 1 + l > end)
				break;
			for (k = 0; tag == 1 && k + 3 <= l && nsad < ARRAY_SIZE(sads); k += 3)
				memcpy(sads[nsad++], p + 1 + k, 3);
			if (tag == 4 && l >= 1)
				spk = p[1];
			p += 1 + l;
		}
		i += 2 + blen;
	}

	len = DRM_ELD_CEA_SAD(0, nsad);
	if (len > eld_size)
		return 0;
	memset(eld, 0, eld_size);
	eld[DRM_ELD_VER] = DRM_ELD_VER_CEA861D;
	eld[DRM_ELD_BASELINE_ELD_LEN] = DIV_ROUND_UP(len - DRM_ELD_HEADER_BLOCK_SIZE, 4);
	eld[DRM_ELD_CEA_EDID_VER_MNL] = DRM_ELD_CEA_EDID_VER_CEA861BCD;
	eld[DRM_ELD_SAD_COUNT_CONN_TYPE] = nsad << DRM_ELD_SAD_COUNT_SHIFT |
					   DRM_ELD_CONN_TYPE_HDMI;
	eld[DRM_ELD_AUD_SYNCH_DELAY] = min_t(unsigned int, latency / 2,
					     DRM_ELD_AUD_SYNCH_DELAY_MAX);
	eld[DRM_ELD_SPEAKER] = spk & DRM_ELD_SPEAKER_MASK;
	memcpy(eld + DRM_ELD_CEA_SAD(0, 0), sads, 3 * nsad);
	return DRM_ELD_HEADER_BLOCK_SIZE + 4 * eld[DRM_ELD_BASELINE_ELD_LEN];
}

/* The eARC card's ELD from the receiver connected now (none: empty). */
static void adsp_hdmi_update_eld(struct adsp_hdmi *h)
{
	u8 cds[256], latency, eld[ADSP_ELD_SIZE];
	int len = 0;

	if (!lg1314_hdmirx_earc_caps(h->rx, cds, sizeof(cds), &latency))
		len = adsp_hdmi_cds_to_eld(h->adsp->dev, cds, sizeof(cds), latency, eld,
					   sizeof(eld));
	adsp_pcm_set_eld(h->adsp, len ? eld : NULL, len);
}

static void adsp_hdmi_update(struct work_struct *work)
{
	struct adsp_hdmi *h = container_of(work, struct adsp_hdmi, update);
	struct lg1314_hdmirx_audio aud;
	int port = lg1314_hdmirx_selected_audio(h->rx, &aud);
	u32 rate;

	adsp_hdmi_update_eld(h);
	/* the input shown, whose audio the switch forwards over eARC, live audio or not */
	adsp_pcm_hdmi_select(h->adsp, lg1314_hdmirx_selected_port(h->rx));
	/* PCM for now; compressed / HBR streams need DSP0's decoders */
	if (port >= 0 && aud.type != LG1314_HDMIRX_AUDIO_PCM)
		port = -1;
	if (port < 0)
		port = -1;
	rate = port >= 0 && aud.rate ? aud.rate : 48000;
	if (port == h->port && (port < 0 || rate == h->rate))
		return;
	if (adsp_pcm_hdmi(h->adsp, port, rate) && port >= 0)
		port = -1;
	h->port = port;
	h->rate = rate;
}

static int adsp_hdmi_notify(struct notifier_block *nb, unsigned long connector, void *data)
{
	struct adsp_hdmi *h = container_of(nb, struct adsp_hdmi, nb);

	schedule_work(&h->update);
	return NOTIFY_OK;
}

static void adsp_hdmi_lookup(struct work_struct *work)
{
	struct adsp_hdmi *h = container_of(work, struct adsp_hdmi, lookup.work);
	struct lg1314_hdmirx *rx = lg1314_hdmirx_get(h->np);

	if (rx == ERR_PTR(-EPROBE_DEFER) && ++h->tries < HDMI_LOOKUP_TRIES) {
		schedule_delayed_work(&h->lookup, msecs_to_jiffies(HDMI_LOOKUP_MS));
		return;
	}
	if (IS_ERR(rx)) {
		dev_warn(h->adsp->dev, "no HDMI receiver: %ld\n", PTR_ERR(rx));
		return;
	}
	mutex_lock(&h->arc_lock);
	h->rx = rx;
	adsp_hdmi_arc_apply(h);
	mutex_unlock(&h->arc_lock);
	h->nb.notifier_call = adsp_hdmi_notify;
	lg1314_hdmirx_register_notifier(rx, &h->nb);
	schedule_work(&h->update);
}

void adsp_hdmi_init(struct lg1314_adsp *adsp)
{
	struct device_node *np = of_parse_phandle(adsp->dev->of_node, "lge,hdmirx", 0);
	struct adsp_hdmi *h;

	if (!np)
		return;
	h = devm_kzalloc(adsp->dev, sizeof(*h), GFP_KERNEL);
	if (!h) {
		of_node_put(np);
		return;
	}
	h->adsp = adsp;
	h->np = np;
	h->port = -1;
	h->earc_src_set = -1;
	mutex_init(&h->arc_lock);
	INIT_DELAYED_WORK(&h->lookup, adsp_hdmi_lookup);
	INIT_WORK(&h->update, adsp_hdmi_update);
	adsp->hdmi = h;
	schedule_delayed_work(&h->lookup, 0);
}

void adsp_hdmi_restart(struct lg1314_adsp *adsp)
{
	struct adsp_hdmi *h = adsp->hdmi;

	if (!h || !h->rx)
		return;
	cancel_work_sync(&h->update);
	h->port = -1;
	schedule_work(&h->update);
}

void adsp_hdmi_exit(struct lg1314_adsp *adsp)
{
	struct adsp_hdmi *h = adsp->hdmi;

	if (!h)
		return;
	cancel_delayed_work_sync(&h->lookup);
	if (h->rx) {
		struct lg1314_hdmirx *rx = h->rx;

		lg1314_hdmirx_unregister_notifier(h->rx, &h->nb);
		cancel_work_sync(&h->update);
		if (h->port >= 0)
			adsp_pcm_hdmi(adsp, -1, 0);
		mutex_lock(&h->arc_lock);
		if (h->arc_set)
			lg1314_hdmirx_set_arc(h->rx, false);
		if (h->earc_pass_set || h->earc_src_set >= 0)
			lg1314_hdmirx_set_earc_source(h->rx, false, -1);
		h->rx = NULL;
		mutex_unlock(&h->arc_lock);
		lg1314_hdmirx_put(rx);
	}
	of_node_put(h->np);
	adsp->hdmi = NULL;
}
