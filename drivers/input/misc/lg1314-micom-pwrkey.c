// SPDX-License-Identifier: GPL-2.0
/*
 * Power key of the IR remote, as seen by the LG1314 standby MICOM (MFD child
 * of lg1314-micom).
 *
 * The MICOM owns the IR receiver and queues decoded key events, which the MFD
 * core polls (query 0xc0) and passes on as {type, code, ~code}. Types: 0x02
 * remote press, 0x03 remote repeat, 0x0a remote release, 0x11 a release that
 * carries its press; codes are the command byte of LG's NEC IR frames.
 *
 * Only the power key (code 0x08) is reported, as KEY_POWER: the remote also
 * sends keys over Bluetooth LE when paired, which reach the system through
 * their own driver. Every other event is ignored. A lone release
 * doesn't count: the press that woke the TV from suspend leaves one queued.
 *
 * On a power key press the MICOM also arms a timer (~8 s) after which it cuts
 * power to the SoC regardless of what the host is doing. Command 0x52 cancels
 * it; it is sent before KEY_POWER is reported, so that userspace decides
 * whether and when to power off.
 */

#include <linux/input.h>
#include <linux/mfd/lg1314-micom.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define LG_IR_CODE_POWER	0x08

struct micom_pwrkey {
	struct lg1314_micom *micom;
	struct input_dev *input;
	struct notifier_block nb;
};

static void micom_pwrkey_report(struct micom_pwrkey *pk)
{
	struct input_dev *input = pk->input;
	static const u8 cancel = LG1314_MICOM_CMD_CANCEL_POWEROFF;

	if (lg1314_micom_cmd(pk->micom, &cancel, 1))
		dev_warn(input->dev.parent,
			 "failed to cancel MICOM forced power-off\n");

	input_report_key(input, KEY_POWER, 1);
	input_sync(input);
	input_report_key(input, KEY_POWER, 0);
	input_sync(input);
}

static int micom_pwrkey_event(struct notifier_block *nb, unsigned long type,
			      void *data)
{
	struct micom_pwrkey *pk = container_of(nb, struct micom_pwrkey, nb);
	const u8 *ev = data;

	if (type != LG1314_MICOM_EV_REMOTE_PRESS && type != LG1314_MICOM_EV_REMOTE_TAP)
		return NOTIFY_DONE;
	if ((ev[1] ^ ev[2]) != 0xff || ev[1] != LG_IR_CODE_POWER)
		return NOTIFY_DONE;
	micom_pwrkey_report(pk);
	return NOTIFY_OK;
}

static void micom_pwrkey_unregister(void *data)
{
	struct micom_pwrkey *pk = data;

	lg1314_micom_unregister_event_notifier(pk->micom, &pk->nb);
}

static int lg1314_micom_pwrkey_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct micom_pwrkey *pk;
	struct input_dev *input;
	int ret;

	pk = devm_kzalloc(dev, sizeof(*pk), GFP_KERNEL);
	if (!pk)
		return -ENOMEM;
	pk->micom = dev_get_drvdata(dev->parent);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "LG1314 MICOM IR power key";
	input->phys = "lg1314-micom/input0";
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_KEY, KEY_POWER);
	pk->input = input;

	ret = input_register_device(input);
	if (ret)
		return ret;

	pk->nb.notifier_call = micom_pwrkey_event;
	ret = lg1314_micom_register_event_notifier(pk->micom, &pk->nb);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, micom_pwrkey_unregister, pk);
}

static struct platform_driver lg1314_micom_pwrkey_driver = {
	.driver = {
		.name	= "lg1314-micom-pwrkey",
	},
	.probe	= lg1314_micom_pwrkey_probe,
};
module_platform_driver(lg1314_micom_pwrkey_driver);

MODULE_DESCRIPTION("LG1314 standby MICOM IR power key");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:lg1314-micom-pwrkey");
