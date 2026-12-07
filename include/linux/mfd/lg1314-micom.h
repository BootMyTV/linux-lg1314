/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Standby MICOM of LG1314-based TVs: shared access for the MFD child drivers.
 */
#ifndef __LINUX_MFD_LG1314_MICOM_H
#define __LINUX_MFD_LG1314_MICOM_H

#include <linux/notifier.h>
#include <linux/types.h>

struct device;
struct i2c_client;

/*
 * Event queue (query 0xc0): {type, data, data}, {0xff, 0xff, 0xff} when empty. The core
 * polls it every 40 ms, as stock does; the poll is also the MICOM's host watchdog
 * (~30 s without one and it power-cycles the SoC). Events go to the children through
 * lg1314_micom_register_event_notifier(), in process context, as
 * (action = type, data = u8[LG1314_MICOM_EVENT_LEN]).
 */
#define LG1314_MICOM_EVENT_LEN		3
#define LG1314_MICOM_EV_REMOTE_PRESS	0x02
#define LG1314_MICOM_EV_REMOTE_REPEAT	0x03
#define LG1314_MICOM_EV_REMOTE_RELEASE	0x0a
#define LG1314_MICOM_EV_REMOTE_TAP	0x11	/* a release that carries its press */
#define LG1314_MICOM_EV_CEC_RX		0xa2	/* CEC frame received: query 0xa2 */
#define LG1314_MICOM_EV_CEC_RESULT	0xa3	/* CEC transmit done: query 0xa3 */
#define LG1314_MICOM_EV_CEC_POWERON	0xa4
#define LG1314_MICOM_EV_CEC_FORWARD	0xa5	/* query 0xa5 */

/*
 * Cancel the forced SoC power-off the MICOM arms on a power-key press (it cuts
 * power ~8 s later otherwise, whatever the host is doing).
 */
#define LG1314_MICOM_CMD_CANCEL_POWEROFF	0x52

struct lg1314_micom {
	struct device *dev;
	struct i2c_client *client;
	struct blocking_notifier_head event_nh;
};

int lg1314_micom_register_event_notifier(struct lg1314_micom *micom,
					 struct notifier_block *nb);
void lg1314_micom_unregister_event_notifier(struct lg1314_micom *micom,
					    struct notifier_block *nb);

/* Send a command: buf[0] is the opcode, the rest its arguments. */
int lg1314_micom_cmd(struct lg1314_micom *micom, const u8 *buf, size_t len);

/* Send a one-byte query opcode, then read len bytes of reply. */
int lg1314_micom_query(struct lg1314_micom *micom, u8 opcode, u8 *buf,
		       size_t len);

#endif /* __LINUX_MFD_LG1314_MICOM_H */
