// SPDX-License-Identifier: GPL-2.0
/*
 * Watchdog timer of the Samsung Exynos 9610/9611 SoC (and other Exynos 7/8
 * style SoCs where the PMU decides whether a watchdog expiry resets the
 * chip).
 *
 * The timer itself is the old S3C2410 one: WTCON, WTDAT, WTCNT. On these
 * SoCs the PMU also has to be told to let the watchdog through, by clearing
 * this watchdog's bit in DISABLE_WDT and MASK_WDT_RESET (the stock kernel's
 * s3c2410_wdt.c does the same). Probing touches no register, because the
 * watchdog's bus clock may be gated until the watchdog is started.
 */

#include <dm.h>
#include <errno.h>
#include <log.h>
#include <wdt.h>
#include <div64.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>

#define WTCON			0x00
#define WTDAT			0x04
#define WTCNT			0x08
#define WTCLRINT		0x0c

#define WTCON_RSTEN		BIT(0)
#define WTCON_INTEN		BIT(2)
#define WTCON_DIV128		(3 << 3)
#define WTCON_ENABLE		BIT(5)
#define WTCON_PRESCALE(x)	(((x) & 0xff) << 8)

#define WTCNT_MAX		0xffff
#define WT_DIVIDER		128
#define WT_PRESCALE_MAX		0x100

/* PMU registers */
#define PMU_DISABLE_WDT		0x0408
#define PMU_MASK_WDT_RESET	0x040c

/* CMU gate register bits */
#define CMU_GATE_MANUAL		BIT(20)
#define CMU_GATE_CG_VALUE	BIT(21)

struct exynos9610_wdt_priv {
	void __iomem *base;
	void __iomem *pmu;
	void __iomem *cmu_gate;
	u32 pmu_bit;
	ulong rate;
	/* PMU settings as found, put back by stop() */
	u32 saved_disable;
	u32 saved_mask;
	bool armed;
};

static void exynos9610_wdt_clk_on(struct exynos9610_wdt_priv *priv)
{
	if (priv->cmu_gate)
		setbits_le32(priv->cmu_gate, CMU_GATE_MANUAL |
			     CMU_GATE_CG_VALUE);
}

static void exynos9610_wdt_pmu_arm(struct exynos9610_wdt_priv *priv)
{
	u32 bit = BIT(priv->pmu_bit);

	if (!priv->armed) {
		priv->saved_disable = readl(priv->pmu + PMU_DISABLE_WDT);
		priv->saved_mask = readl(priv->pmu + PMU_MASK_WDT_RESET);
		priv->armed = true;
	}

	clrbits_le32(priv->pmu + PMU_DISABLE_WDT, bit);
	clrbits_le32(priv->pmu + PMU_MASK_WDT_RESET, bit);
}

static void exynos9610_wdt_pmu_restore(struct exynos9610_wdt_priv *priv)
{
	u32 bit = BIT(priv->pmu_bit);

	if (!priv->armed)
		return;

	clrsetbits_le32(priv->pmu + PMU_DISABLE_WDT, bit,
			priv->saved_disable & bit);
	clrsetbits_le32(priv->pmu + PMU_MASK_WDT_RESET, bit,
			priv->saved_mask & bit);
	priv->armed = false;
}

static void exynos9610_wdt_program(struct exynos9610_wdt_priv *priv,
				   u64 timeout_ms)
{
	ulong freq = DIV_ROUND_UP(priv->rate, WT_DIVIDER);
	u64 count = DIV_ROUND_UP_ULL(timeout_ms * freq, 1000);
	u32 divisor = 1;
	u32 wtcon;

	if (!count)
		count = 1;
	if (count > WTCNT_MAX) {
		divisor = DIV_ROUND_UP_ULL(count, WTCNT_MAX);
		if (divisor > WT_PRESCALE_MAX)
			divisor = WT_PRESCALE_MAX;
		count = DIV_ROUND_UP_ULL(count, divisor);
		if (count > WTCNT_MAX)
			count = WTCNT_MAX;
	}

	/* Stop the counter while it is reprogrammed */
	wtcon = readl(priv->base + WTCON);
	wtcon &= ~(WTCON_ENABLE | WTCON_RSTEN | WTCON_INTEN);
	writel(wtcon, priv->base + WTCON);

	writel(count, priv->base + WTDAT);
	writel(count, priv->base + WTCNT);
	writel(1, priv->base + WTCLRINT);

	wtcon = WTCON_DIV128 | WTCON_PRESCALE(divisor - 1) | WTCON_RSTEN;
	writel(wtcon, priv->base + WTCON);
	writel(wtcon | WTCON_ENABLE, priv->base + WTCON);
}

static int exynos9610_wdt_start(struct udevice *dev, u64 timeout_ms,
				ulong flags)
{
	struct exynos9610_wdt_priv *priv = dev_get_priv(dev);

	exynos9610_wdt_clk_on(priv);
	exynos9610_wdt_program(priv, timeout_ms);
	exynos9610_wdt_pmu_arm(priv);

	return 0;
}

static int exynos9610_wdt_stop(struct udevice *dev)
{
	struct exynos9610_wdt_priv *priv = dev_get_priv(dev);

	if (!priv->armed)
		return 0;

	clrbits_le32(priv->base + WTCON, WTCON_ENABLE | WTCON_RSTEN |
		     WTCON_INTEN);
	exynos9610_wdt_pmu_restore(priv);

	return 0;
}

static int exynos9610_wdt_reset(struct udevice *dev)
{
	struct exynos9610_wdt_priv *priv = dev_get_priv(dev);

	if (!priv->armed)
		return 0;

	writel(readl(priv->base + WTDAT), priv->base + WTCNT);

	return 0;
}

static int exynos9610_wdt_expire_now(struct udevice *dev, ulong flags)
{
	struct exynos9610_wdt_priv *priv = dev_get_priv(dev);

	exynos9610_wdt_clk_on(priv);
	exynos9610_wdt_program(priv, 1);
	exynos9610_wdt_pmu_arm(priv);

	/* The counter runs out after about 1 ms */
	mdelay(100);

	return -ETIMEDOUT;
}

static int exynos9610_wdt_of_to_plat(struct udevice *dev)
{
	struct exynos9610_wdt_priv *priv = dev_get_priv(dev);
	struct wdt_uc_plat *plat;
	fdt_addr_t addr;
	u32 gate;

	addr = dev_read_addr_name(dev, "wdt");
	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;
	priv->base = (void __iomem *)addr;

	addr = dev_read_addr_name(dev, "pmu");
	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;
	priv->pmu = (void __iomem *)addr;

	addr = dev_read_addr_name(dev, "cmu");
	if (addr != FDT_ADDR_T_NONE &&
	    !dev_read_u32(dev, "samsung,cmu-gate-offset", &gate))
		priv->cmu_gate = (void __iomem *)(addr + gate);

	if (dev_read_u32(dev, "samsung,pmu-bit", &priv->pmu_bit) ||
	    priv->pmu_bit > 31)
		return -EINVAL;

	priv->rate = dev_read_u32_default(dev, "clock-frequency", 26000000);
	if (!priv->rate)
		return -EINVAL;

	plat = dev_get_uclass_plat(dev);
	plat->max_timeout_ms = (u64)WTCNT_MAX * WT_PRESCALE_MAX * 1000 /
			       DIV_ROUND_UP(priv->rate, WT_DIVIDER);

	return 0;
}

static const struct wdt_ops exynos9610_wdt_ops = {
	.start		= exynos9610_wdt_start,
	.stop		= exynos9610_wdt_stop,
	.reset		= exynos9610_wdt_reset,
	.expire_now	= exynos9610_wdt_expire_now,
};

static const struct udevice_id exynos9610_wdt_ids[] = {
	{ .compatible = "samsung,exynos9610-wdt" },
	{ }
};

U_BOOT_DRIVER(exynos9610_wdt) = {
	.name		= "exynos9610_wdt",
	.id		= UCLASS_WDT,
	.of_match	= exynos9610_wdt_ids,
	.of_to_plat	= exynos9610_wdt_of_to_plat,
	.priv_auto	= sizeof(struct exynos9610_wdt_priv),
	.ops		= &exynos9610_wdt_ops,
};
