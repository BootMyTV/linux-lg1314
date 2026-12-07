/* SPDX-License-Identifier: GPL-2.0 */
/*
 * LG "HAWK2" HDMI 2.1 switch: interface for the SoC's HDMI receiver driver.
 */
#ifndef _MEDIA_LG_HAWK2_H
#define _MEDIA_LG_HAWK2_H

#include <linux/types.h>

struct device_node;
struct lg_hawk2;
struct notifier_block;

/* The switch behind @np; ERR_PTR(-EPROBE_DEFER) until it has probed. */
struct lg_hawk2 *lg_hawk2_get(struct device_node *np);
void lg_hawk2_put(struct lg_hawk2 *hw);

/* The switch port (= SoC receiver port) of connector HDMI @connector (1-based). */
int lg_hawk2_connector_port(struct lg_hawk2 *hw, unsigned int connector);

/* Route @port to the SoC; -1: follow the port where 5V appeared last. */
void lg_hawk2_select(struct lg_hawk2 *hw, int port);

/*
 * The number of SoC receiver ports the switch spreads the picture it receives on
 * @port over (1, 2 or 4: left to right over the ports of connectors HDMI 1, 2, ...),
 * for signals beyond one HDMI 2.0 receiver (4K100/120 over FRL).
 */
int lg_hawk2_source(struct lg_hawk2 *hw);
unsigned int lg_hawk2_split(struct lg_hawk2 *hw, int port);
/*
 * The active width of the picture the switch receives on @port (0: none). Its split
 * report reads 0 for some FRL modes that are split all the same (2560x1440@120 over
 * four ports), so the receiver driver compares this with what its ports measure.
 */
unsigned int lg_hawk2_width(struct lg_hawk2 *hw, int port);

/*
 * Send the SoC's ARC line out over eARC (HDMI 2) while an eARC receiver is
 * connected; off: the switch mutes its eARC audio.
 */
void lg_hawk2_set_arc_audio(struct lg_hawk2 *hw, bool on);

/*
 * @inputs: the HDMI inputs' own audio goes out over eARC (the switch forwards it as
 * received: bitstreams, multichannel), from input @port (-1: none for now), while an
 * eARC receiver is connected; the inputs' EDIDs then advertise the receiver's audio
 * formats. Off: the SoC's ARC line again (as lg_hawk2_set_arc_audio() asks).
 */
void lg_hawk2_set_earc_source(struct lg_hawk2 *hw, bool inputs, int port);

/*
 * The eARC receiver's Capabilities Data Structure (HDMI 2.1: version byte, then
 * {block ID, length, CTA-861 data blocks} blocks) and its audio latency (ms), while
 * one is connected over eARC; else -ENODATA.
 */
int lg_hawk2_earc_caps(struct lg_hawk2 *hw, u8 *caps, unsigned int len, u8 *latency);
/* Called (process context) when the eARC link state changes; action: the new state. */
int lg_hawk2_register_earc_notifier(struct lg_hawk2 *hw, struct notifier_block *nb);
int lg_hawk2_unregister_earc_notifier(struct lg_hawk2 *hw, struct notifier_block *nb);

#endif
