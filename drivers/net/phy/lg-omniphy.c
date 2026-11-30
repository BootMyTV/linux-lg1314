// SPDX-License-Identifier: GPL-2.0
/*
 * Internal 10/100 PHY ("OmniPHY") of the LG LG1314 DTV SoC.
 *
 * Its reset and interrupt routing live in SoC glue registers, and two GPIOs
 * isolate it or switch it off (for wake-on-LAN by the standby MICOM). The boot
 * firmware brings it up at cold boot, but suspend-to-RAM resets all of it, so
 * it is redone on every PHY reset.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/phy.h>
#include <linux/regmap.h>

#define OMNIPHY_ID		0x01814570
#define OMNIPHY_ID_MASK		0xfffffff0

#define OMNIPHY_MCSR		0x11
#define  MCSR_AUTO_MDIX		BIT(7)
#define OMNIPHY_TST_CNTL	0x14
#define OMNIPHY_TST_READ1	0x15
#define OMNIPHY_TST_WRITE	0x17

#define ZQ_CAL_TRIES		8

/* "lge,ctrl" */
#define CTRL_RESET		0x0c
#define  CTRL_RESET_PHY		(BIT(12) | BIT(1))
/* "lge,irq-route" */
#define IRQ_ROUTE		0x60
#define  IRQ_ROUTE_MICOM	BIT(0)

#define OMNIPHY_NUM_ISOL	2	/* wake-on-LAN isolation, power off */

struct omniphy {
	struct regmap *ctrl;
	struct regmap *irq_route;
	struct gpio_desc *isol[OMNIPHY_NUM_ISOL];
};

static void omniphy_tst_write(struct phy_device *phydev, u16 cntl, u16 val)
{
	phy_write(phydev, OMNIPHY_TST_WRITE, val);
	phy_write(phydev, OMNIPHY_TST_CNTL, cntl);
}

static int omniphy_probe(struct phy_device *phydev)
{
	struct device *dev = &phydev->mdio.dev;
	struct device_node *np = dev->of_node;
	struct omniphy *p;
	int i;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->ctrl = syscon_regmap_lookup_by_phandle(np, "lge,ctrl");
	if (IS_ERR(p->ctrl))
		return dev_err_probe(dev, PTR_ERR(p->ctrl), "lge,ctrl\n");
	p->irq_route = syscon_regmap_lookup_by_phandle(np, "lge,irq-route");
	if (IS_ERR(p->irq_route))
		return dev_err_probe(dev, PTR_ERR(p->irq_route), "lge,irq-route\n");
	for (i = 0; i < OMNIPHY_NUM_ISOL; i++) {
		p->isol[i] = devm_gpiod_get_index_optional(dev, "isol", i, GPIOD_ASIS);
		if (IS_ERR(p->isol[i]))
			return dev_err_probe(dev, PTR_ERR(p->isol[i]), "isol gpio %d\n", i);
	}

	phydev->priv = p;
	return 0;
}

static int omniphy_soft_reset(struct phy_device *phydev)
{
	struct omniphy *p = phydev->priv;
	int i, ret;

	ret = regmap_set_bits(p->ctrl, CTRL_RESET, CTRL_RESET_PHY);
	if (ret)
		return ret;
	/* not isolated when it leaves reset */
	for (i = 0; i < OMNIPHY_NUM_ISOL; i++)
		if (p->isol[i])
			gpiod_direction_output(p->isol[i], 0);
	ret = regmap_clear_bits(p->irq_route, IRQ_ROUTE, IRQ_ROUTE_MICOM);
	if (ret)
		return ret;
	return regmap_clear_bits(p->ctrl, CTRL_RESET, CTRL_RESET_PHY);
}

/* Vendor TX tuning: ZQ calibration, then the 100BASE-TX and 10BASE-T amplitudes. */
static int omniphy_config_init(struct phy_device *phydev)
{
	int i;

	/* open the analog/DSP test banks */
	phy_write(phydev, OMNIPHY_TST_CNTL, 0x0400);
	phy_write(phydev, OMNIPHY_TST_CNTL, 0x0000);
	phy_write(phydev, OMNIPHY_TST_CNTL, 0x0400);

	omniphy_tst_write(phydev, 0x7800, 0x0001);
	for (i = 0; i < ZQ_CAL_TRIES; i++) {
		phy_write(phydev, OMNIPHY_TST_CNTL, 0xb820);
		if (phy_read(phydev, OMNIPHY_TST_READ1) & BIT(0))
			break;
	}
	if (i == ZQ_CAL_TRIES)
		phydev_warn(phydev, "ZQ calibration not done\n");

	omniphy_tst_write(phydev, 0x441c, 0xe000);
	omniphy_tst_write(phydev, 0x4418, 0x002f);
	return 0;
}

static int omniphy_config_aneg(struct phy_device *phydev)
{
	int ret = phy_set_bits(phydev, OMNIPHY_MCSR, MCSR_AUTO_MDIX);

	return ret ? ret : genphy_config_aneg(phydev);
}

/* The MAC manages PHY PM, so the MDIO core's phy_init_hw() on resume is skipped. */
static int omniphy_resume(struct phy_device *phydev)
{
	int ret = phy_init_hw(phydev);

	return ret ? ret : genphy_resume(phydev);
}

static struct phy_driver omniphy_driver[] = {
	{
		PHY_ID_MATCH_MODEL(OMNIPHY_ID),
		.name		= "LG OmniPHY",
		.probe		= omniphy_probe,
		.soft_reset	= omniphy_soft_reset,
		.config_init	= omniphy_config_init,
		.config_aneg	= omniphy_config_aneg,
		.suspend	= genphy_suspend,
		.resume		= omniphy_resume,
	},
};
module_phy_driver(omniphy_driver);

static const struct mdio_device_id __maybe_unused omniphy_tbl[] = {
	{ OMNIPHY_ID, OMNIPHY_ID_MASK },
	{ }
};
MODULE_DEVICE_TABLE(mdio, omniphy_tbl);

MODULE_DESCRIPTION("LG LG1314 internal Ethernet PHY");
MODULE_LICENSE("GPL");
