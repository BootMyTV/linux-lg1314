// SPDX-License-Identifier: GPL-2.0
/*
 * USB 2.0 host PHY driver for the LG LG1314 (M19A1) DTV SoC.
 *
 * Per host port this manages VBUS (the "ctrl" GPIO; none on the internal port),
 * PHY reset deassert (the "phyrst" register region + "phy-rst-msk") and, where
 * present, the GPIO pinmux (the "pinmux" region + "gpio-pinmux").
 *
 * It also does lxboot's port bring-up (PHY tuning, resets), which
 * suspend-to-RAM undoes.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/spinlock.h>

#define HOST_RESET		0x00
#define  HOST_UTMI_RESET	BIT(0)	/* 1: out of reset */
#define  HOST_CORE_RESET	BIT(1)
#define  HOST_BUS_RESET		BIT(2)
#define PHY_PARAM0		0x00
#define  PHY_TXVREFTUNE		GENMASK(12, 9)
#define  PHY_TXPREEMPAMPTUNE	GENMASK(17, 16)

struct lg1314_usb_phy {
	struct gpio_desc *vbus;
	void __iomem *phyrst;
	void __iomem *pinmux;
	void __iomem *phy;
	void __iomem *host;
	u32 phyrst_msk[2];	/* <mask, invert> */
	u32 pinmux_msk[2];	/* <mask, invert> */
	u32 param0_msk[2];	/* <mask, value> */
};

/* "phyrst" and "pinmux" are shared between ports */
static DEFINE_SPINLOCK(lg1314_usb_phy_lock);

/* enable=1 asserts the field (or clears it, when the "invert" cell is set) */
static void lg1314_field_set(void __iomem *addr, u32 mask, u32 inv, bool enable)
{
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&lg1314_usb_phy_lock, flags);
	v = readl(addr);
	if (inv)
		v = enable ? (v & ~mask) : (v | mask);
	else
		v = enable ? (v | mask) : (v & ~mask);
	writel(v, addr);
	spin_unlock_irqrestore(&lg1314_usb_phy_lock, flags);
}

static int lg1314_usb_phy_power_on(struct phy *phy)
{
	struct lg1314_usb_phy *p = phy_get_drvdata(phy);

	if (p->pinmux)
		lg1314_field_set(p->pinmux, p->pinmux_msk[0], p->pinmux_msk[1],
				 true);
	if (p->phyrst)
		lg1314_field_set(p->phyrst, p->phyrst_msk[0], p->phyrst_msk[1],
				 true);

	if (p->vbus)
		gpiod_set_value_cansleep(p->vbus, 1);

	return 0;
}

static int lg1314_usb_phy_power_off(struct phy *phy)
{
	struct lg1314_usb_phy *p = phy_get_drvdata(phy);

	if (p->vbus)
		gpiod_set_value_cansleep(p->vbus, 0);

	return 0;
}

static const struct phy_ops lg1314_usb_phy_ops = {
	.power_on = lg1314_usb_phy_power_on,
	.power_off = lg1314_usb_phy_power_off,
	.owner = THIS_MODULE,
};

/*
 * Map a named reg region. Uses devm_ioremap() rather than an exclusive
 * request, because the "phyrst" region is shared between the host ports.
 */
static void __iomem *lg1314_usb_phy_iomap(struct device *dev,
					  struct device_node *np, int idx)
{
	struct resource res;

	if (of_address_to_resource(np, idx, &res))
		return NULL;

	return devm_ioremap(dev, res.start, resource_size(&res));
}

static void __iomem *lg1314_usb_phy_iomap_byname(struct device *dev,
						 struct device_node *np,
						 const char *name)
{
	int idx = of_property_match_string(np, "reg-names", name);

	return idx < 0 ? NULL : lg1314_usb_phy_iomap(dev, np, idx);
}

/* Idempotent: also runs at probe, on ports lxboot already brought up. */
static void lg1314_usb_phy_hw_init(struct lg1314_usb_phy *p)
{
	u32 v;

	if (p->phy) {
		v = readl(p->phy + PHY_PARAM0);
		v &= ~(PHY_TXVREFTUNE | PHY_TXPREEMPAMPTUNE | p->param0_msk[0]);
		v |= FIELD_PREP(PHY_TXVREFTUNE, 5) | FIELD_PREP(PHY_TXPREEMPAMPTUNE, 3) |
		     (p->param0_msk[1] & p->param0_msk[0]);
		writel(v, p->phy + PHY_PARAM0);
	}
	if (p->phyrst)
		lg1314_field_set(p->phyrst, p->phyrst_msk[0], p->phyrst_msk[1], true);
	usleep_range(1000, 1100);
	if (p->host) {
		v = readl(p->host + HOST_RESET) | HOST_UTMI_RESET;
		writel(v, p->host + HOST_RESET);
		writel(v | HOST_CORE_RESET | HOST_BUS_RESET, p->host + HOST_RESET);
	}
}

static int lg1314_usb_phy_resume_early(struct device *dev)
{
	lg1314_usb_phy_hw_init(dev_get_drvdata(dev));
	return 0;
}

static const struct dev_pm_ops lg1314_usb_phy_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(NULL, lg1314_usb_phy_resume_early)
};

static int lg1314_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct lg1314_usb_phy *p;
	struct phy_provider *provider;
	struct phy *phy;
	int idx;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->vbus = devm_gpiod_get_optional(dev, "ctrl", GPIOD_OUT_LOW);
	if (IS_ERR(p->vbus))
		return dev_err_probe(dev, PTR_ERR(p->vbus), "bad ctrl (vbus) gpio\n");
	p->phy = lg1314_usb_phy_iomap_byname(dev, np, "phy");
	p->host = lg1314_usb_phy_iomap_byname(dev, np, "host");
	of_property_read_u32_array(np, "lge,phy-param0", p->param0_msk, 2);

	idx = of_property_match_string(np, "reg-names", "phyrst");
	if (idx >= 0 &&
	    !of_property_read_u32_array(np, "phy-rst-msk", p->phyrst_msk, 2)) {
		p->phyrst = lg1314_usb_phy_iomap(dev, np, idx);
		if (!p->phyrst)
			return -ENOMEM;
	}

	idx = of_property_match_string(np, "reg-names", "pinmux");
	if (idx >= 0 &&
	    !of_property_read_u32_array(np, "gpio-pinmux", p->pinmux_msk, 2)) {
		p->pinmux = lg1314_usb_phy_iomap(dev, np, idx);
		if (!p->pinmux)
			return -ENOMEM;
	}

	phy = devm_phy_create(dev, np, &lg1314_usb_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "failed to create phy\n");

	phy_set_drvdata(phy, p);
	platform_set_drvdata(pdev, p);
	lg1314_usb_phy_hw_init(p);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);

	dev_info(dev, "registered USB host PHY\n");

	return 0;
}

static const struct of_device_id lg1314_usb_phy_of_match[] = {
	{ .compatible = "lge,lg1k-usb2phy" },
	{ .compatible = "lge,lg1k-usb1phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, lg1314_usb_phy_of_match);

static struct platform_driver lg1314_usb_phy_driver = {
	.probe = lg1314_usb_phy_probe,
	.driver = {
		.name = "lg1314-usb-phy",
		.of_match_table = lg1314_usb_phy_of_match,
		.pm = pm_sleep_ptr(&lg1314_usb_phy_pm_ops),
	},
};
module_platform_driver(lg1314_usb_phy_driver);

MODULE_DESCRIPTION("LG LG1314 USB host PHY driver");
MODULE_LICENSE("GPL");
