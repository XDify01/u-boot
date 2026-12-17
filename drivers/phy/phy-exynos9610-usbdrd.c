// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 9610/9611 USB DRD PHY driver (USB 2.0 UTMI+ part only).
 *
 * The 9610 pairs a DWC3 controller with a "usb3p1" PHY controller block
 * (USBCON) that drives the HS UTMI+ PHY and, separately, a USB 3.0 PIPE3
 * PHY. Phones built on it (Galaxy A51 and friends) route only the USB 2.0
 * lines to the connector, and Samsung's own kernel keeps the PIPE3 side
 * isolated ("usb3phy-isolation"), so this driver only brings up the UTMI+
 * PHY and holds the PIPE3 interface in a forced idle state.
 *
 * The register sequence follows Samsung's phy-exynos-usb3p1 CAL as used for
 * PHY version 0x300 on this SoC. There is no clock driver for the 9610 in
 * U-Boot yet, so the few USB clock requests the PHY and the DWC3 link need
 * are made here directly in CMU_USB / CMU_TOP, and the PMU isolation bit is
 * written directly instead of through a syscon.
 */

#include <dm.h>
#include <generic-phy.h>
#include <asm/io.h>
#include <dm/device_compat.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>

/* USBCON (PHY controller) registers */
#define USBCON_LINK_CTRL			0x04
#define LINK_CTRL_PIPE3_FORCE_RX_ELEC_IDLE	BIT(18)
#define LINK_CTRL_PIPE3_FORCE_PHY_STATUS	BIT(17)
#define LINK_CTRL_PIPE3_FORCE_EN		BIT(16)
#define LINK_CTRL_DIS_QACT_LINKGATE		BIT(12)
#define LINK_CTRL_DIS_QACT_ID0			BIT(11)
#define LINK_CTRL_DIS_QACT_VBUS_VALID		BIT(10)
#define LINK_CTRL_DIS_QACT_BVALID		BIT(9)
#define LINK_CTRL_FORCE_QACT			BIT(8)
#define LINK_CTRL_BUS_FILTER_BYPASS		GENMASK(7, 4)

#define USBCON_LINK_PORT			0x08
#define LINK_PORT_SEL_OCD_U3			BIT(3)
#define LINK_PORT_SEL_OCD_U2			BIT(2)

#define USBCON_CLKRST				0x20
#define CLKRST_LINK_PCLK_SEL			BIT(7)
#define CLKRST_PHY_SW_RST			BIT(3)
#define CLKRST_PHY_RST_SEL			BIT(2)
#define CLKRST_PORT_RST				BIT(1)
#define CLKRST_LINK_SW_RST			BIT(0)

#define USBCON_PWR				0x24

#define USBCON_COMBO_PMA_CTRL			0x48
#define COMBO_PMA_CTRL_LOW_PWRN			BIT(4)

#define USBCON_UTMI				0x50
#define UTMI_FORCE_VBUSVALID			BIT(5)
#define UTMI_FORCE_BVALID			BIT(4)
#define UTMI_DP_PULLDOWN			BIT(3)
#define UTMI_DM_PULLDOWN			BIT(2)
#define UTMI_FORCE_SUSPEND			BIT(1)
#define UTMI_FORCE_SLEEP			BIT(0)

#define USBCON_HSP				0x54
#define HSP_VBUSVLDEXTSEL			BIT(13)
#define HSP_VBUSVLDEXT				BIT(12)
#define HSP_EN_UTMISUSPEND			BIT(9)
#define HSP_COMMONONN				BIT(8)

#define USBCON_HSP_TUNE				0x58
#define HSP_TUNE_TXVREF				GENMASK(31, 28)
#define HSP_TUNE_TXRISE				GENMASK(25, 24)
#define HSP_TUNE_TXRES				GENMASK(22, 21)
#define HSP_TUNE_TXPREEMPA_PLUS			BIT(20)
#define HSP_TUNE_TXPREEMPA			GENMASK(19, 18)
#define HSP_TUNE_HSXV				GENMASK(17, 16)
#define HSP_TUNE_TXFSLS				GENMASK(15, 12)
#define HSP_TUNE_SQRX				GENMASK(10, 8)
#define HSP_TUNE_OTG				GENMASK(6, 4)
#define HSP_TUNE_COMPDIS			GENMASK(2, 0)

#define USBCON_HSP_TEST				0x5c
#define HSP_TEST_SIDDQ				BIT(24)
#define HSP_TEST_LINESTATE			GENMASK(21, 20)

/* PMU: USB PHY power / output isolation */
#define PMU_USBDRD_PHY_CONTROL			0x704
#define PMU_USBDRD_PHY_ENABLE			GENMASK(1, 0)
#define PMU_USBDRD_TCXO_BUF_EN			BIT(16)

/* CMU_USB clock gates and Q-channel controls */
#define CMU_USB_GATE_FIRST			0x2000
#define CMU_USB_GATE_LAST			0x2048
#define CMU_USB_QCH_USB30			0x3028
#define CMU_USB_QCH_USBPHY_20CTRL		0x302c
#define CMU_USB_QCH_USBPHY_30CTRL_0		0x3030
#define CMU_USB_QCH_USBPHY_30CTRL_1		0x3034
#define QCH_CON_ENABLE				BIT(0)
#define QCH_CON_CLOCK_REQ			BIT(1)

/* CMU_TOP gates feeding CMU_USB */
#define CMU_TOP_GATE_CLKCMU_USB_BUS		0x2090
#define CMU_TOP_GATE_CLKCMU_USB_USB30DRD	0x2098

#define GATE_CG_VAL				BIT(21)
#define GATE_MANUAL				BIT(20)

struct exynos9610_usbdrd_phy {
	void __iomem *reg_phy;
	void __iomem *reg_pmu;
	void __iomem *reg_cmu_usb;
	void __iomem *reg_cmu_top;
};

static void exynos9610_gate_on(void __iomem *reg)
{
	u32 val = readl(reg);

	/* Only touch gates that are under manual control and switched off */
	if ((val & GATE_MANUAL) && !(val & GATE_CG_VAL))
		writel(val | GATE_CG_VAL, reg);
}

static void exynos9610_qch_req(void __iomem *reg)
{
	u32 val = readl(reg);

	/*
	 * With ENABLE set, the Q-channel gates the clock by itself (HW auto
	 * clock gating). With it clear, the clock follows CLOCK_REQ.
	 */
	if (!(val & QCH_CON_ENABLE))
		writel(val | QCH_CON_CLOCK_REQ, reg);
}

static void exynos9610_usbdrd_clocks_on(struct exynos9610_usbdrd_phy *drd)
{
	unsigned int off;

	if (drd->reg_cmu_top) {
		exynos9610_gate_on(drd->reg_cmu_top + CMU_TOP_GATE_CLKCMU_USB_BUS);
		exynos9610_gate_on(drd->reg_cmu_top +
				   CMU_TOP_GATE_CLKCMU_USB_USB30DRD);
	}

	if (!drd->reg_cmu_usb)
		return;

	for (off = CMU_USB_GATE_FIRST; off <= CMU_USB_GATE_LAST; off += 4)
		exynos9610_gate_on(drd->reg_cmu_usb + off);

	exynos9610_qch_req(drd->reg_cmu_usb + CMU_USB_QCH_USB30);
	exynos9610_qch_req(drd->reg_cmu_usb + CMU_USB_QCH_USBPHY_20CTRL);
	exynos9610_qch_req(drd->reg_cmu_usb + CMU_USB_QCH_USBPHY_30CTRL_0);
	exynos9610_qch_req(drd->reg_cmu_usb + CMU_USB_QCH_USBPHY_30CTRL_1);
}

static void exynos9610_usbdrd_isol(struct exynos9610_usbdrd_phy *drd,
				   bool isolate)
{
	void __iomem *reg;
	u32 val;

	if (!drd->reg_pmu)
		return;

	reg = drd->reg_pmu + PMU_USBDRD_PHY_CONTROL;
	val = readl(reg);
	if (isolate)
		val &= ~(PMU_USBDRD_PHY_ENABLE | PMU_USBDRD_TCXO_BUF_EN);
	else
		val |= PMU_USBDRD_PHY_ENABLE | PMU_USBDRD_TCXO_BUF_EN;
	writel(val, reg);
}

static void exynos9610_usbdrd_utmi_init(struct exynos9610_usbdrd_phy *drd)
{
	void __iomem *base = drd->reg_phy;
	u32 reg;

	/*
	 * Keep the link's Q-channel active: the PHY clocks must not be gated
	 * by the hardware while U-Boot polls the controller.
	 */
	reg = readl(base + USBCON_LINK_CTRL);
	reg |= LINK_CTRL_DIS_QACT_ID0 | LINK_CTRL_DIS_QACT_VBUS_VALID |
	       LINK_CTRL_DIS_QACT_BVALID | LINK_CTRL_DIS_QACT_LINKGATE;
	reg &= ~LINK_CTRL_FORCE_QACT;
	udelay(500);
	writel(reg, base + USBCON_LINK_CTRL);
	udelay(500);
	reg |= LINK_CTRL_FORCE_QACT;
	udelay(500);
	writel(reg, base + USBCON_LINK_CTRL);

	/* Link software reset */
	reg = readl(base + USBCON_CLKRST);
	reg |= CLKRST_LINK_SW_RST;
	writel(reg, base + USBCON_CLKRST);
	udelay(10);
	reg &= ~CLKRST_LINK_SW_RST;
	writel(reg, base + USBCON_CLKRST);

	/* Start PHY reset (POR high) */
	reg = readl(base + USBCON_CLKRST);
	reg |= CLKRST_PHY_SW_RST | CLKRST_PHY_RST_SEL | CLKRST_PORT_RST;
	writel(reg, base + USBCON_CLKRST);

	/* Enable UTMI+ */
	reg = readl(base + USBCON_UTMI);
	reg &= ~(UTMI_FORCE_SUSPEND | UTMI_FORCE_SLEEP | UTMI_DP_PULLDOWN |
		 UTMI_DM_PULLDOWN);
	writel(reg, base + USBCON_UTMI);

	/* PHY clock and HS PHY control */
	reg = readl(base + USBCON_HSP);
	reg |= HSP_EN_UTMISUSPEND | HSP_COMMONONN;
	writel(reg, base + USBCON_HSP);
	udelay(100);

	/*
	 * The VBUS pad is not used on this SoC: force VBUS valid and B-session
	 * valid so the controller can connect its D+ pull-up.
	 */
	reg = readl(base + USBCON_LINK_CTRL);
	reg |= FIELD_PREP(LINK_CTRL_BUS_FILTER_BYPASS, 0xf);
	writel(reg, base + USBCON_LINK_CTRL);

	reg = readl(base + USBCON_UTMI);
	reg |= UTMI_FORCE_BVALID | UTMI_FORCE_VBUSVALID;
	writel(reg, base + USBCON_UTMI);

	reg = readl(base + USBCON_HSP);
	reg |= HSP_VBUSVLDEXTSEL | HSP_VBUSVLDEXT;
	writel(reg, base + USBCON_HSP);

	/* Device-mode eye tuning, as Samsung's kernel sets it for this phone */
	reg = readl(base + USBCON_HSP_TUNE);
	reg &= ~(HSP_TUNE_TXVREF | HSP_TUNE_TXRISE | HSP_TUNE_TXRES |
		 HSP_TUNE_TXPREEMPA_PLUS | HSP_TUNE_TXPREEMPA | HSP_TUNE_HSXV |
		 HSP_TUNE_TXFSLS | HSP_TUNE_SQRX | HSP_TUNE_OTG |
		 HSP_TUNE_COMPDIS);
	reg |= FIELD_PREP(HSP_TUNE_TXVREF, 0xf) |
	       FIELD_PREP(HSP_TUNE_TXRISE, 3) |
	       FIELD_PREP(HSP_TUNE_TXRES, 3) |
	       FIELD_PREP(HSP_TUNE_TXPREEMPA, 3) |
	       FIELD_PREP(HSP_TUNE_HSXV, 3) |
	       FIELD_PREP(HSP_TUNE_TXFSLS, 3) |
	       FIELD_PREP(HSP_TUNE_SQRX, 7) |
	       FIELD_PREP(HSP_TUNE_OTG, 2) |
	       FIELD_PREP(HSP_TUNE_COMPDIS, 7);
	writel(reg, base + USBCON_HSP_TUNE);

	/* Power up the PHY analog blocks */
	reg = readl(base + USBCON_HSP_TEST);
	reg &= ~HSP_TEST_SIDDQ;
	writel(reg, base + USBCON_HSP_TEST);
	udelay(10);

	/* Finish PHY reset (POR low) */
	reg = readl(base + USBCON_CLKRST);
	reg |= CLKRST_PHY_RST_SEL;
	reg &= ~(CLKRST_PHY_SW_RST | CLKRST_PORT_RST);
	writel(reg, base + USBCON_CLKRST);
	udelay(75);

	/* Over-current detection is not wired: ignore it on both ports */
	reg = readl(base + USBCON_LINK_PORT);
	reg |= LINK_PORT_SEL_OCD_U3 | LINK_PORT_SEL_OCD_U2;
	writel(reg, base + USBCON_LINK_PORT);

	/*
	 * The PIPE3 PHY stays isolated. Tell the link its receiver is idle
	 * and keep the PMA in low power, so it settles on USB 2.0.
	 */
	reg = readl(base + USBCON_LINK_CTRL);
	reg |= LINK_CTRL_PIPE3_FORCE_EN | LINK_CTRL_PIPE3_FORCE_RX_ELEC_IDLE;
	reg &= ~LINK_CTRL_PIPE3_FORCE_PHY_STATUS;
	writel(reg, base + USBCON_LINK_CTRL);

	reg = readl(base + USBCON_COMBO_PMA_CTRL);
	reg |= COMBO_PMA_CTRL_LOW_PWRN;
	writel(reg, base + USBCON_COMBO_PMA_CTRL);
}

static void exynos9610_usbdrd_utmi_exit(struct exynos9610_usbdrd_phy *drd)
{
	void __iomem *base = drd->reg_phy;
	u32 reg;

	reg = readl(base + USBCON_UTMI);
	reg &= ~(UTMI_DP_PULLDOWN | UTMI_DM_PULLDOWN | UTMI_FORCE_BVALID |
		 UTMI_FORCE_VBUSVALID);
	reg |= UTMI_FORCE_SUSPEND | UTMI_FORCE_SLEEP;
	writel(reg, base + USBCON_UTMI);

	reg = readl(base + USBCON_HSP);
	reg &= ~(HSP_VBUSVLDEXTSEL | HSP_VBUSVLDEXT);
	writel(reg, base + USBCON_HSP);

	reg = readl(base + USBCON_HSP_TEST);
	reg |= HSP_TEST_SIDDQ;
	writel(reg, base + USBCON_HSP_TEST);

	reg = readl(base + USBCON_CLKRST);
	reg |= CLKRST_LINK_SW_RST;
	writel(reg, base + USBCON_CLKRST);
	udelay(10);
	reg &= ~CLKRST_LINK_SW_RST;
	writel(reg, base + USBCON_CLKRST);
}

static int exynos9610_usbdrd_phy_init(struct phy *phy)
{
	struct exynos9610_usbdrd_phy *drd = dev_get_priv(phy->dev);

	if (phy->id != 0)
		return 0;

	/* Same order as the vendor kernel: PHY power and TCXO, clocks, PHY */
	exynos9610_usbdrd_isol(drd, false);
	exynos9610_usbdrd_clocks_on(drd);
	exynos9610_usbdrd_utmi_init(drd);

	return 0;
}

static int exynos9610_usbdrd_phy_exit(struct phy *phy)
{
	struct exynos9610_usbdrd_phy *drd = dev_get_priv(phy->dev);

	if (phy->id == 0)
		exynos9610_usbdrd_utmi_exit(drd);

	return 0;
}

static int exynos9610_usbdrd_phy_power_on(struct phy *phy)
{
	struct exynos9610_usbdrd_phy *drd = dev_get_priv(phy->dev);

	if (phy->id == 0)
		exynos9610_usbdrd_isol(drd, false);

	return 0;
}

static int exynos9610_usbdrd_phy_power_off(struct phy *phy)
{
	struct exynos9610_usbdrd_phy *drd = dev_get_priv(phy->dev);

	if (phy->id == 0)
		exynos9610_usbdrd_isol(drd, true);

	return 0;
}

static void __iomem *exynos9610_read_reg(struct udevice *dev, const char *name)
{
	fdt_addr_t addr = dev_read_addr_name(dev, name);

	if (addr == FDT_ADDR_T_NONE)
		return NULL;

	return (void __iomem *)addr;
}

static int exynos9610_usbdrd_phy_probe(struct udevice *dev)
{
	struct exynos9610_usbdrd_phy *drd = dev_get_priv(dev);

	drd->reg_phy = exynos9610_read_reg(dev, "phy");
	if (!drd->reg_phy)
		return -EINVAL;

	/* Optional until there is a 9610 clock / syscon driver */
	drd->reg_pmu = exynos9610_read_reg(dev, "pmu");
	drd->reg_cmu_usb = exynos9610_read_reg(dev, "cmu_usb");
	drd->reg_cmu_top = exynos9610_read_reg(dev, "cmu_top");

	return 0;
}

static const struct phy_ops exynos9610_usbdrd_phy_ops = {
	.init		= exynos9610_usbdrd_phy_init,
	.exit		= exynos9610_usbdrd_phy_exit,
	.power_on	= exynos9610_usbdrd_phy_power_on,
	.power_off	= exynos9610_usbdrd_phy_power_off,
};

static const struct udevice_id exynos9610_usbdrd_phy_of_match[] = {
	{ .compatible = "samsung,exynos9610-usbdrd-phy" },
	{ }
};

U_BOOT_DRIVER(exynos9610_usbdrd_phy) = {
	.name		= "exynos9610-usbdrd-phy",
	.id		= UCLASS_PHY,
	.of_match	= exynos9610_usbdrd_phy_of_match,
	.probe		= exynos9610_usbdrd_phy_probe,
	.ops		= &exynos9610_usbdrd_phy_ops,
	.priv_auto	= sizeof(struct exynos9610_usbdrd_phy),
};
