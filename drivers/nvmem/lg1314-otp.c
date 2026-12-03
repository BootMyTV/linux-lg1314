// SPDX-License-Identifier: GPL-2.0
/*
 * LG1314 fuses, read through the EL3 firmware: the normal world has no access
 * to the fuse mirror.
 */

#include <linux/arm-smccc.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>

#define LG1314_SIP_OTP_READ	0x82000001
#define LG1314_OTP_SIZE		0x100

static int lg1314_otp_read(void *priv, unsigned int offset, void *val, size_t bytes)
{
	struct arm_smccc_res res;
	u32 *buf = val;

	for (; bytes >= 4; bytes -= 4, offset += 4) {
		arm_smccc_1_1_invoke(LG1314_SIP_OTP_READ, offset, &res);
		if (res.a0)
			return -EIO;
		*buf++ = res.a1;
	}
	return 0;
}

static int lg1314_otp_probe(struct platform_device *pdev)
{
	struct nvmem_config config = {
		.dev = &pdev->dev,
		.name = "lg1314-otp",
		.id = NVMEM_DEVID_NONE,
		.owner = THIS_MODULE,
		.size = LG1314_OTP_SIZE,
		.word_size = 4,
		.stride = 4,
		.read_only = true,
		.root_only = true,
		.reg_read = lg1314_otp_read,
	};

	if (arm_smccc_1_1_get_conduit() == SMCCC_CONDUIT_NONE)
		return -ENODEV;
	return PTR_ERR_OR_ZERO(devm_nvmem_register(&pdev->dev, &config));
}

static const struct of_device_id lg1314_otp_of_match[] = {
	{ .compatible = "lge,lg1314-otp" },
	{ }
};
MODULE_DEVICE_TABLE(of, lg1314_otp_of_match);

static struct platform_driver lg1314_otp_driver = {
	.probe = lg1314_otp_probe,
	.driver = {
		.name = "lg1314-otp",
		.of_match_table = lg1314_otp_of_match,
	},
};
module_platform_driver(lg1314_otp_driver);

MODULE_DESCRIPTION("LG1314 fuse (OTP) reader");
MODULE_LICENSE("GPL");
