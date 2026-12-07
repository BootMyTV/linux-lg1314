// SPDX-License-Identifier: GPL-2.0
/*
 * Standby MICOM of LG1314 (LJ9 / OLED55B9PLA) TVs, on I2C at 0x29.
 *
 * The MICOM stays powered while the TV is in standby. Besides hosting the
 * child functions (RTC, IR power key), it switches power and reset of the on-board MT7668
 * Wi-Fi/Bluetooth combo, which sits on the SoC's internal USB port:
 *
 *   {0xd2, on}   combo power
 *   {0x94, on}   combo reset (0 = asserted)
 *
 * An SoC-only reset leaves the combo powered and running whatever firmware the
 * previous kernel loaded, after which it no longer enumerates. So the combo is
 * powered down on shutdown/reboot and power-cycled at probe (the latter also
 * covering resets that skip shutdown, e.g. a watchdog after a hang).
 *
 * A forced power-off the MICOM may have armed before the kernel came up (a
 * power-key press during boot) is cancelled at probe.
 *
 * Suspend-to-RAM: after an instant wake the MICOM cuts power again within
 * seconds unless the host reports the active state. It also keeps the combo
 * powered throughout, with stale firmware, so the combo is power-cycled too.
 *
 * Commands are plain I2C writes (no register address); queries write an opcode
 * and read the reply. Every transfer is retried, as the vendor stack does.
 *
 * The core polls the MICOM's event queue (remote keys, CEC) and passes events to
 * the children. The poll doubles as the host watchdog the MICOM expects, so it
 * runs whenever the host is active, whoever listens.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mfd/core.h>
#include <linux/mfd/lg1314-micom.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#define MICOM_RETRIES		3

#define MICOM_CMD_COMBO_POWER	0xd2
#define MICOM_CMD_COMBO_RESET	0x94
#define MICOM_CMD_POWERON_REASON	0x21
#define MICOM_CMD_HOST_READY		0x23
#define MICOM_CMD_POWER_STATE		0x25
#define MICOM_CMD_INSTANT		0x26	/* {state, power-off reason, real} */
#define MICOM_CMD_INSTANT_TIMEOUT	0xd5
#define MICOM_QRY_POWERON_REASON	0x9a
#define MICOM_QRY_EVENT			0xc0
#define MICOM_EVENT_NONE		0xff

#define MICOM_POLL_MS			40	/* as the vendor stack polls */
#define MICOM_MAX_EVENTS_PER_POLL	8	/* drain bursts without hogging the bus */

#define MICOM_POWER_STATE_ACTIVE	0x03
#define MICOM_POWER_STATE_SUSPEND	0x07
#define MICOM_HOST_READY_NORMAL		0x02
#define MICOM_POWERON_BY_REMOTE_KEY	0x20
#define MICOM_POWERON_BY_LAST_SUSPEND	0x3a
#define MICOM_POWEROFF_BY_CPU_CMD	0x00
#define MICOM_INSTANT_TIMEOUT		0x28
#define MICOM_INSTANT_REAL		1

/* Combo off time for the boot-time power cycle, and power-to-reset delay. */
#define COMBO_OFF_MS		500
#define COMBO_POWER_TO_RESET_MS	10

struct lg1314_micom_priv {
	struct lg1314_micom micom;	/* first: it is the i2c clientdata */
	struct work_struct combo_work;
	struct delayed_work poll_work;
	struct notifier_block pm_nb;
	bool armed;
	bool combo_off;
};

int lg1314_micom_cmd(struct lg1314_micom *micom, const u8 *buf, size_t len)
{
	int ret = -EIO, i;

	for (i = 0; i < MICOM_RETRIES; i++) {
		ret = i2c_master_send(micom->client, buf, len);
		if (ret == len)
			return 0;
	}
	return ret < 0 ? ret : -EIO;
}
EXPORT_SYMBOL_GPL(lg1314_micom_cmd);

int lg1314_micom_query(struct lg1314_micom *micom, u8 opcode, u8 *buf,
		       size_t len)
{
	struct i2c_msg msgs[] = {
		{ .addr = micom->client->addr, .len = 1, .buf = &opcode },
		{ .addr = micom->client->addr, .flags = I2C_M_RD,
		  .len = len, .buf = buf },
	};
	int ret = -EIO, i;

	for (i = 0; i < MICOM_RETRIES; i++) {
		ret = i2c_transfer(micom->client->adapter, msgs,
				   ARRAY_SIZE(msgs));
		if (ret == ARRAY_SIZE(msgs))
			return 0;
	}
	return ret < 0 ? ret : -EIO;
}
EXPORT_SYMBOL_GPL(lg1314_micom_query);

int lg1314_micom_register_event_notifier(struct lg1314_micom *micom,
					 struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&micom->event_nh, nb);
}
EXPORT_SYMBOL_GPL(lg1314_micom_register_event_notifier);

void lg1314_micom_unregister_event_notifier(struct lg1314_micom *micom,
					    struct notifier_block *nb)
{
	blocking_notifier_chain_unregister(&micom->event_nh, nb);
}
EXPORT_SYMBOL_GPL(lg1314_micom_unregister_event_notifier);

static void micom_poll_work(struct work_struct *work)
{
	struct lg1314_micom_priv *priv =
		container_of(to_delayed_work(work), struct lg1314_micom_priv, poll_work);
	struct lg1314_micom *micom = &priv->micom;
	u8 ev[LG1314_MICOM_EVENT_LEN];
	int i;

	for (i = 0; i < MICOM_MAX_EVENTS_PER_POLL; i++) {
		if (lg1314_micom_query(micom, MICOM_QRY_EVENT, ev, sizeof(ev)))
			break;
		if (ev[0] == MICOM_EVENT_NONE)
			break;
		dev_dbg(micom->dev, "event %*ph\n", (int)sizeof(ev), ev);
		blocking_notifier_call_chain(&micom->event_nh, ev[0], ev);
	}
	schedule_delayed_work(&priv->poll_work, msecs_to_jiffies(MICOM_POLL_MS));
}

static int micom_combo_set(struct lg1314_micom *micom, bool on)
{
	const u8 power[] = { MICOM_CMD_COMBO_POWER, on };
	const u8 reset[] = { MICOM_CMD_COMBO_RESET, on };
	int ret;

	ret = lg1314_micom_cmd(micom, power, sizeof(power));
	if (ret)
		return ret;
	if (on)
		msleep(COMBO_POWER_TO_RESET_MS);
	return lg1314_micom_cmd(micom, reset, sizeof(reset));
}

/* Boot-time combo power cycle, off the probe path (it sleeps ~0.5 s). */
static void micom_combo_cycle_work(struct work_struct *work)
{
	struct lg1314_micom_priv *priv =
		container_of(work, struct lg1314_micom_priv, combo_work);
	struct lg1314_micom *micom = &priv->micom;
	int ret;

	/* Cold-start the combo whatever state the last session left it in. */
	ret = micom_combo_set(micom, false);
	if (!ret) {
		msleep(COMBO_OFF_MS);
		ret = micom_combo_set(micom, true);
	}
	if (ret)
		dev_warn(micom->dev, "Wi-Fi/BT combo power cycle failed: %d\n",
			 ret);
}

static const struct mfd_cell lg1314_micom_cells[] = {
	{ .name = "lg1314-micom-rtc" },
	{ .name = "lg1314-micom-pwrkey" },
	{ .name = "lg1314-micom-gpio" },
	{ .name = "lg1314-micom-cec" },
};

/*
 * Powered on only once its USB host has resumed and found the port empty, so
 * it enumerates as a new device rather than being reset-resumed.
 */
static int lg1314_micom_pm_notify(struct notifier_block *nb, unsigned long action,
				  void *data)
{
	struct lg1314_micom_priv *priv = container_of(nb, struct lg1314_micom_priv, pm_nb);
	int ret;

	if (action != PM_POST_SUSPEND || !priv->combo_off)
		return NOTIFY_DONE;
	priv->combo_off = false;
	ret = micom_combo_set(&priv->micom, true);
	if (ret)
		dev_warn(priv->micom.dev, "Wi-Fi/BT combo power-on failed: %d\n", ret);
	return NOTIFY_OK;
}

static void lg1314_micom_activate(struct lg1314_micom_priv *priv);

static int lg1314_micom_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lg1314_micom_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->micom.dev = dev;
	priv->micom.client = client;
	INIT_WORK(&priv->combo_work, micom_combo_cycle_work);
	INIT_DELAYED_WORK(&priv->poll_work, micom_poll_work);
	BLOCKING_INIT_NOTIFIER_HEAD(&priv->micom.event_nh);
	i2c_set_clientdata(client, &priv->micom);

	lg1314_micom_activate(priv);

	/*
	 * Children (the RTC) first and synchronously, so the RTC exists by the
	 * time the kernel sets the system clock from it at late_initcall.
	 */
	ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO,
				   lg1314_micom_cells,
				   ARRAY_SIZE(lg1314_micom_cells),
				   NULL, 0, NULL);
	if (ret)
		return ret;

	schedule_work(&priv->combo_work);
	schedule_delayed_work(&priv->poll_work, 0);
	priv->pm_nb.notifier_call = lg1314_micom_pm_notify;
	register_pm_notifier(&priv->pm_nb);
	return 0;
}

static void lg1314_micom_remove(struct i2c_client *client)
{
	struct lg1314_micom_priv *priv = i2c_get_clientdata(client);

	unregister_pm_notifier(&priv->pm_nb);
	cancel_delayed_work_sync(&priv->poll_work);
	cancel_work_sync(&priv->combo_work);
}

static void lg1314_micom_shutdown(struct i2c_client *client)
{
	struct lg1314_micom_priv *priv = i2c_get_clientdata(client);
	int ret;

	cancel_delayed_work_sync(&priv->poll_work);
	cancel_work_sync(&priv->combo_work);
	ret = micom_combo_set(&priv->micom, false);
	if (ret)
		dev_warn(&client->dev, "Wi-Fi/BT combo power-off failed: %d\n",
			 ret);
}


static int lg1314_micom_suspend(struct device *dev)
{
	static const u8 timeout[] = {
		MICOM_CMD_INSTANT_TIMEOUT, MICOM_INSTANT_TIMEOUT,
	};
	static const u8 reason[] = {
		MICOM_CMD_POWERON_REASON, MICOM_POWERON_BY_LAST_SUSPEND,
	};
	static const u8 instant[] = {
		MICOM_CMD_INSTANT, MICOM_POWER_STATE_SUSPEND,
		MICOM_POWEROFF_BY_CPU_CMD, MICOM_INSTANT_REAL,
	};
	struct lg1314_micom_priv *priv = dev_get_drvdata(dev);
	struct lg1314_micom *micom = &priv->micom;
	int ret;

	cancel_delayed_work_sync(&priv->poll_work);
	if (pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;

	/* set first: a partial arm must be undone too */
	priv->armed = true;

	ret = lg1314_micom_cmd(micom, timeout, sizeof(timeout));
	if (!ret)
		ret = lg1314_micom_cmd(micom, reason, sizeof(reason));
	if (!ret)
		ret = lg1314_micom_cmd(micom, instant, sizeof(instant));
	if (ret) {
		/* a failed suspend gets no resume call */
		dev_err(dev, "failed to arm suspend-to-RAM: %d\n", ret);
		lg1314_micom_activate(priv);
		schedule_delayed_work(&priv->poll_work, 0);
		return ret;
	}
	return 0;
}

/*
 * At cold boot too: until the host reports ready, the MICOM handles the power
 * key itself and queues only its release. The power-on reason replaces the
 * "last suspend" one; left set, a later power-off doesn't cut power.
 */
static void lg1314_micom_activate(struct lg1314_micom_priv *priv)
{
	static const u8 cancel_poweroff = LG1314_MICOM_CMD_CANCEL_POWEROFF;
	static const u8 host_ready[] = {
		MICOM_CMD_HOST_READY, MICOM_HOST_READY_NORMAL,
	};
	struct lg1314_micom *micom = &priv->micom;
	struct device *dev = micom->dev;
	u8 active[] = { MICOM_CMD_POWER_STATE, MICOM_POWER_STATE_ACTIVE, 0 };
	u8 poweron[] = { MICOM_CMD_POWERON_REASON, 0 };
	u8 reason;
	int ret;

	priv->armed = false;

	ret = lg1314_micom_cmd(micom, &cancel_poweroff, 1);
	if (ret)
		dev_warn(dev, "failed to cancel forced power-off: %d\n", ret);

	ret = lg1314_micom_query(micom, MICOM_QRY_POWERON_REASON, &reason, 1);
	if (ret) {
		dev_warn(dev, "failed to read power-on reason: %d\n", ret);
		reason = MICOM_POWERON_BY_REMOTE_KEY;
	}
	active[2] = reason;
	poweron[1] = reason;

	ret = lg1314_micom_cmd(micom, active, sizeof(active));
	if (ret)
		dev_err(dev, "failed to report active power state: %d\n", ret);

	ret = lg1314_micom_cmd(micom, poweron, sizeof(poweron));
	if (ret)
		dev_warn(dev, "failed to set power-on reason: %d\n", ret);

	ret = lg1314_micom_cmd(micom, host_ready, sizeof(host_ready));
	if (ret)
		dev_warn(dev, "failed to send host-ready: %d\n", ret);

	dev_dbg(dev, "active, power-on reason %#04x\n", reason);
}

static int lg1314_micom_resume(struct device *dev)
{
	struct lg1314_micom_priv *priv = dev_get_drvdata(dev);

	if (priv->armed)
		lg1314_micom_activate(priv);
	schedule_delayed_work(&priv->poll_work, 0);
	return 0;
}

static int lg1314_micom_suspend_late(struct device *dev)
{
	struct lg1314_micom_priv *priv = dev_get_drvdata(dev);
	int ret;

	if (!priv->armed)
		return 0;
	cancel_work_sync(&priv->combo_work);
	ret = micom_combo_set(&priv->micom, false);
	if (ret)
		dev_warn(dev, "Wi-Fi/BT combo power-off failed: %d\n", ret);
	priv->combo_off = true;
	return 0;
}

/* The MICOM powers the combo back on with the SoC. */
static int lg1314_micom_resume_early(struct device *dev)
{
	struct lg1314_micom_priv *priv = dev_get_drvdata(dev);
	int ret;

	if (!priv->combo_off)
		return 0;
	ret = micom_combo_set(&priv->micom, false);
	if (ret)
		dev_warn(dev, "Wi-Fi/BT combo power-off failed: %d\n", ret);
	return 0;
}

static const struct dev_pm_ops lg1314_micom_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(lg1314_micom_suspend, lg1314_micom_resume)
	LATE_SYSTEM_SLEEP_PM_OPS(lg1314_micom_suspend_late, lg1314_micom_resume_early)
};

static const struct of_device_id lg1314_micom_of_match[] = {
	{ .compatible = "lge,lg1314-micom" },
	{ }
};
MODULE_DEVICE_TABLE(of, lg1314_micom_of_match);

static struct i2c_driver lg1314_micom_driver = {
	.driver = {
		.name		= "lg1314-micom",
		.of_match_table	= lg1314_micom_of_match,
		.pm		= pm_sleep_ptr(&lg1314_micom_pm_ops),
	},
	.probe		= lg1314_micom_probe,
	.remove		= lg1314_micom_remove,
	.shutdown	= lg1314_micom_shutdown,
};
module_i2c_driver(lg1314_micom_driver);

MODULE_DESCRIPTION("LG1314 standby MICOM");
MODULE_LICENSE("GPL");
