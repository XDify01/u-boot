// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 9610 (Exynos 9611) UFS host controller glue
 *
 * The init order, the HCI vendor register setup and the M-PHY/UniPro
 * calibration tables follow Samsung's ufs-exynos.c and ufs-cal-9610.c
 * from the Galaxy A51 (SM-A515F) kernel source drop, Copyright (C) Samsung
 * Electronics Co., Ltd., released under GPL-2.0.
 *
 * S-Boot already used the controller to load us, so most of the system
 * side (clocks, VCC, pins, PHY isolation) is expected to be set up; this
 * driver only fixes what it finds missing, and says so on the console.
 *
 * Environment knobs, for bring-up:
 *   ufs_gear = 1..3  HS gear to switch to (default 3, HS-G3 rate B);
 *              0 keeps the link in PWM-G1 as link startup left it.
 *   ufs_fmp  = 0     don't ask the secure monitor to set up FMP/SMU and use
 *              plain 16 byte PRDT entries (default 1: like Linux, extended
 *              128 byte entries with crypto fields left zero = no crypto).
 */

#include <asm/io.h>
#include <dm.h>
#include <dm/device_compat.h>
#include <env.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <time.h>
#include <video.h>

#include "ufs.h"
#include "unipro.h"

/* Exynos vendor HCI registers (vs_hci) */
#define HCI_TXPRDT_ENTRY_SIZE		0x00
#define HCI_RXPRDT_ENTRY_SIZE		0x04
#define  PRDT_PREFECT_EN		BIT(31)
#define  PRDT_SET_SIZE(x)		((x) & 0x1F)
#define HCI_1US_TO_CNT_VAL		0x0C
#define  CNT_VAL_1US_MASK		0x3ff
#define HCI_UTRL_NEXUS_TYPE		0x40
#define HCI_UTMRL_NEXUS_TYPE		0x44
#define HCI_SW_RST			0x50
#define  UFS_LINK_SW_RST		BIT(0)
#define  UFS_UNIPRO_SW_RST		BIT(1)
#define  UFS_SW_RST_MASK		(UFS_UNIPRO_SW_RST | UFS_LINK_SW_RST)
#define HCI_DATA_REORDER		0x60
#define HCI_AXIDMA_RWDATA_BURST_LEN	0x6C
#define  BURST_LEN(x)			((x) << 27 | (x))
#define  WLU_EN				BIT(31)
#define HCI_GPIO_OUT			0x70
#define HCI_ERROR_EN_DL_LAYER		0x7C
#define HCI_ERROR_EN_N_LAYER		0x80
#define HCI_ERROR_EN_T_LAYER		0x84
#define HCI_UFSHCI_V2P1_CTRL		0x8C
#define  IA_TICK_SEL			BIT(16)
#define HCI_CLKSTOP_CTRL		0xB0
#define  REFCLKOUT_STOP			BIT(4)
#define  MPHY_APBCLK_STOP		BIT(3)
#define  REFCLK_STOP			BIT(2)
#define  UNIPRO_MCLK_STOP		BIT(1)
#define  UNIPRO_PCLK_STOP		BIT(0)
#define  CLK_STOP_ALL			(REFCLKOUT_STOP | REFCLK_STOP | \
					 UNIPRO_MCLK_STOP | UNIPRO_PCLK_STOP)
#define HCI_FORCE_HCS			0xB4
#define  REFCLKOUT_STOP_EN		BIT(11)
#define  MPHY_APBCLK_STOP_EN		BIT(10)
#define  UFSP_DRCG_EN			BIT(8)
#define  REFCLK_STOP_EN			BIT(7)
#define  UNIPRO_PCLK_STOP_EN		BIT(6)
#define  UNIPRO_MCLK_STOP_EN		BIT(5)
#define  HCI_CORECLK_STOP_EN		BIT(4)
#define  CLK_STOP_CTRL_EN_ALL		(UFSP_DRCG_EN | MPHY_APBCLK_STOP_EN | \
					 REFCLKOUT_STOP_EN | REFCLK_STOP_EN | \
					 UNIPRO_PCLK_STOP_EN | \
					 UNIPRO_MCLK_STOP_EN)
#define HCI_UFS_ACG_DISABLE		0xFC
#define  HCI_UFS_ACG_DISABLE_EN		BIT(0)
#define HCI_IOP_ACG_DISABLE		0x100
#define  HCI_IOP_ACG_DISABLE_EN		BIT(0)

/* Device fatal error reporting, per UniPro layer */
#define DFES_ERR_EN			BIT(31)
#define DFES_DEF_DL_ERRS		(BIT(5) | BIT(13))	/* RX_BUF_OF, PA_INIT */
#define DFES_DEF_N_ERRS			(BIT(0) | BIT(1) | BIT(2))
#define DFES_DEF_T_ERRS			(BIT(0) | BIT(1) | BIT(2) | BIT(4))

/* UniPro direct registers */
#define UNIP_DME_LINKSTARTUP_CNF_RESULT	0x7854

/* System registers outside the controller */
#define PMU_UFS_PHY_ISO			0x0724	/* PHY isolation bypass */
#define  PMU_UFS_PHY_ISO_EN		BIT(0)
#define SYSREG_FSYS_COHERENCY		0x1010
#define  SYSREG_FSYS_COHERENCY_MASK	0x300

#define CMU_TOP_PLL_CON0_SHARED0	0x0120
#define CMU_TOP_PLL_CON0_SHARED1	0x0140
#define CMU_TOP_MUX_UFS_EMBD		0x1048
#define CMU_TOP_DIV_UFS_EMBD		0x1850
#define CMU_TOP_GATE_UFS_EMBD		0x2050
#define CMU_FSYS_MUX_UFS_EMBD_USER	0x0160
#define  CMU_USER_MUX_SEL		BIT(4)
#define CMU_FSYS_GATE_UFS_ACLK		0x2054
#define CMU_FSYS_GATE_UFS_UNIPRO	0x2058
#define CMU_FSYS_GATE_UFS_FMP		0x205c
#define CMU_FSYS_QCH_UFS_FMP		0x303c
#define CMU_FSYS_QCH_UFS		0x3040
#define OSCCLK_HZ			26000000UL
#define DEFAULT_MCLK_HZ			133250000UL

/* Samsung bank_type_6 GPIO banks: 4 bit fields */
#define GPF0_OFFSET			0x000	/* in pinctrl_fsys */
#define GPG4_OFFSET			0x140	/* in pinctrl_top */
#define GPIO_CON			0x0
#define GPIO_DAT			0x4
#define GPF0_REFCLK_PIN			0	/* ufs-refclk-out, func 3 */
#define GPF0_RSTN_PIN			1	/* ufs-rst-n, func 3 */
#define GPF0_UFS_FUNC			3
#define GPG4_VCC_PIN			0	/* UFS VCC enable, active high */

/* Samsung secure monitor calls used by the Linux FMP driver */
#define SMC_CMD_FMP_SECURITY		0xC2001810
#define SMC_CMD_SMU			0xC2001850
#define SMU_INIT			0
#define FMP_CFG_DESCTYPE_3		3
#define FMP_PRDT_ENTRY_SIZE		128

/* M-PHY PMA transceiver registers are 0x140 apart per lane */
#define PHY_PMA_TRSV_ADDR(reg, lane)	((reg) + 0x140 * (lane))

#define TX_LANE_0			0
#define RX_LANE_0			4

struct exynos9610_ufs {
	struct ufs_hba *hba;
	void __iomem *vs_hci;
	void __iomem *unipro;
	void __iomem *ufsp;
	void __iomem *phy;
	void __iomem *pmu;
	void __iomem *sysreg;
	void __iomem *cmu_top;
	void __iomem *cmu_fsys;
	void __iomem *pinctrl_fsys;
	void __iomem *pinctrl_top;

	unsigned long mclk_rate;
	u32 avail_lanes;	/* host lanes, used by the CAL loops */
	u32 sboot_1us_cnt;
	bool use_fmp;

	/* Power mode the CAL is configured for */
	u8 pmd_mode;
	u8 pmd_gear;
	u8 pmd_lane;
	u8 pmd_hs_series;
};

/*
 * Push what was printed so far to the screen: on a phone without a serial
 * port, the last line before a hang is the clue.
 */
static void exynos9610_ufs_show(void)
{
	if (IS_ENABLED(CONFIG_VIDEO))
		video_sync_all();
}

static inline u32 hci_readl(struct exynos9610_ufs *ufs, u32 reg)
{
	return readl(ufs->vs_hci + reg);
}

static inline void hci_writel(struct exynos9610_ufs *ufs, u32 val, u32 reg)
{
	writel(val, ufs->vs_hci + reg);
}

/* The PMA's APB clock is only ungated around accesses, as in Linux */
static void phy_pma_writel(struct exynos9610_ufs *ufs, u32 val, u32 reg)
{
	u32 clkstop = hci_readl(ufs, HCI_CLKSTOP_CTRL);

	hci_writel(ufs, clkstop & ~MPHY_APBCLK_STOP, HCI_CLKSTOP_CTRL);
	writel(val, ufs->phy + reg);
	hci_writel(ufs, clkstop | MPHY_APBCLK_STOP, HCI_CLKSTOP_CTRL);
}

static u32 phy_pma_readl(struct exynos9610_ufs *ufs, u32 reg)
{
	u32 clkstop = hci_readl(ufs, HCI_CLKSTOP_CTRL);
	u32 val;

	hci_writel(ufs, clkstop & ~MPHY_APBCLK_STOP, HCI_CLKSTOP_CTRL);
	val = readl(ufs->phy + reg);
	hci_writel(ufs, clkstop | MPHY_APBCLK_STOP, HCI_CLKSTOP_CTRL);

	return val;
}

/* ------------------------------------------------------------------ */
/* 9610 calibration (UFS CAL)                                          */
/* ------------------------------------------------------------------ */

enum cal_layer {
	CAL_END = 0,
	PHY_PCS_COMN,		/* DME attribute, once */
	PHY_PCS_RX,		/* DME attribute, per RX lane */
	PHY_PCS_TX,		/* DME attribute, per TX lane */
	PHY_PCS_RX_PRD,		/* per RX lane, value = mclk period (ns) */
	PHY_PCS_TX_PRD,		/* per TX lane, value = mclk period (ns) */
	UNIPRO_STD_MIB,		/* DME attribute, once */
	UNIPRO_DBG_MIB,		/* DME attribute, once */
	UNIPRO_DBG_PRD,		/* DME attribute, once, mclk period */
	UNIPRO_DBG_APB,		/* UniPro register, written on lane 1 only */
	PHY_PMA_COMN,		/* PMA register, once */
	PHY_PMA_TRSV,		/* PMA register, per lane */
	PHY_CDR_AFC_WAIT,	/* wait for CDR AFC lock, per lane */
	COMMON_WAIT,		/* udelay(val), once */
};

/* Which power modes an entry applies to */
#define PMD_ALL		0
#define PMD_PWM		1
#define PMD_HS		2
#define PMD_HS_G1	3
#define PMD_HS_G2	4
#define PMD_HS_G3	5
#define PMD_HS_G1_G3	6

struct cal_cfg {
	u16 addr;
	u32 val;
	u8 lyr;
	u8 pmd;
};

static const struct cal_cfg init_cfg[] = {
	{ 0x9514, 0x00, UNIPRO_DBG_PRD, PMD_ALL },
	{ 0x200, 0x40, PHY_PCS_COMN, PMD_ALL },
	{ 0x12, 0x00, PHY_PCS_RX_PRD, PMD_ALL },
	{ 0xAA, 0x00, PHY_PCS_TX_PRD, PMD_ALL },
	{ 0x5C, 0x38, PHY_PCS_RX, PMD_ALL },
	{ 0x0F, 0x00, PHY_PCS_RX, PMD_ALL },
	{ 0x65, 0x01, PHY_PCS_RX, PMD_ALL },
	{ 0x69, 0x01, PHY_PCS_RX, PMD_ALL },
	{ 0x21, 0x00, PHY_PCS_RX, PMD_ALL },
	{ 0x22, 0x00, PHY_PCS_RX, PMD_ALL },
	{ 0x84, 0x01, PHY_PCS_RX, PMD_ALL },
	{ 0x04, 0x01, PHY_PCS_TX, PMD_ALL },
	{ 0x8F, 0x3E, PHY_PCS_TX, PMD_ALL },
	{ 0x200, 0x00, PHY_PCS_COMN, PMD_ALL },
	{ 0x9536, 0x4E20, UNIPRO_DBG_MIB, PMD_ALL },
	{ 0x9564, 0x2e820183, UNIPRO_DBG_MIB, PMD_ALL },
	{ 0x155E, 0x00, UNIPRO_STD_MIB, PMD_ALL },
	{ 0x3000, 0x00, UNIPRO_STD_MIB, PMD_ALL },
	{ 0x3001, 0x01, UNIPRO_STD_MIB, PMD_ALL },
	{ 0x4021, 0x01, UNIPRO_STD_MIB, PMD_ALL },
	{ 0x4020, 0x01, UNIPRO_STD_MIB, PMD_ALL },
	{ 0x8C, 0x80, PHY_PMA_COMN, PMD_ALL },
	{ 0x74, 0x10, PHY_PMA_COMN, PMD_ALL },
	{ 0x110, 0xB5, PHY_PMA_TRSV, PMD_ALL },
	{ 0x134, 0x43, PHY_PMA_TRSV, PMD_ALL },
	{ 0x16C, 0x20, PHY_PMA_TRSV, PMD_ALL },
	{ 0x178, 0xC0, PHY_PMA_TRSV, PMD_ALL },
	{ 0x1B0, 0x94, PHY_PMA_TRSV, PMD_ALL },
	{ 0xE0, 0x12, PHY_PMA_TRSV, PMD_ALL },
	{ 0x164, 0x58, PHY_PMA_TRSV, PMD_ALL },
	{ 0x8C, 0xC0, PHY_PMA_COMN, PMD_ALL },
	{ 0x8C, 0x00, PHY_PMA_COMN, PMD_ALL },
	{ 0x00, 0xC8, COMMON_WAIT, PMD_ALL },
	{ }
};

static const struct cal_cfg post_init_cfg[] = {
	{ 0x9529, 0x01, UNIPRO_DBG_MIB, PMD_ALL },
	{ 0x15A4, 0xFA, UNIPRO_STD_MIB, PMD_ALL },
	{ 0x9529, 0x00, UNIPRO_DBG_MIB, PMD_ALL },
	{ 0x200, 0x40, PHY_PCS_COMN, PMD_ALL },
	{ 0x35, 0x05, PHY_PCS_RX, PMD_ALL },
	{ 0x73, 0x01, PHY_PCS_RX, PMD_ALL },
	{ 0x41, 0x02, PHY_PCS_RX, PMD_ALL },
	{ 0x42, 0xAC, PHY_PCS_RX, PMD_ALL },
	{ 0x200, 0x00, PHY_PCS_COMN, PMD_ALL },
	{ }
};

static const struct cal_cfg calib_of_pwm[] = {
	{ 0x2041, 8064, UNIPRO_STD_MIB, PMD_PWM },
	{ 0x2042, 28224, UNIPRO_STD_MIB, PMD_PWM },
	{ 0x2043, 20160, UNIPRO_STD_MIB, PMD_PWM },
	{ 0x15B0, 12000, UNIPRO_STD_MIB, PMD_PWM },
	{ 0x15B1, 32000, UNIPRO_STD_MIB, PMD_PWM },
	{ 0x15B2, 16000, UNIPRO_STD_MIB, PMD_PWM },
	{ 0x7888, 8064, UNIPRO_DBG_APB, PMD_PWM },
	{ 0x788C, 28224, UNIPRO_DBG_APB, PMD_PWM },
	{ 0x7890, 20160, UNIPRO_DBG_APB, PMD_PWM },
	{ 0x78B8, 12000, UNIPRO_DBG_APB, PMD_PWM },
	{ 0x78BC, 32000, UNIPRO_DBG_APB, PMD_PWM },
	{ 0x78C0, 16000, UNIPRO_DBG_APB, PMD_PWM },
	{ 0xC8, 0x40, PHY_PMA_TRSV, PMD_PWM },
	{ 0xF0, 0x77, PHY_PMA_TRSV, PMD_PWM },
	{ 0x120, 0x80, PHY_PMA_TRSV, PMD_PWM },
	{ 0x128, 0x00, PHY_PMA_TRSV, PMD_PWM },
	{ 0x12C, 0x00, PHY_PMA_TRSV, PMD_PWM },
	{ 0x134, 0x43, PHY_PMA_TRSV, PMD_PWM },
	{ }
};

/* The 9610 tables for HS rate A and rate B are identical */
static const struct cal_cfg calib_of_hs[] = {
	{ 0x2041, 8064, UNIPRO_STD_MIB, PMD_HS },
	{ 0x2042, 28224, UNIPRO_STD_MIB, PMD_HS },
	{ 0x2043, 20160, UNIPRO_STD_MIB, PMD_HS },
	{ 0x15B0, 12000, UNIPRO_STD_MIB, PMD_HS },
	{ 0x15B1, 32000, UNIPRO_STD_MIB, PMD_HS },
	{ 0x15B2, 16000, UNIPRO_STD_MIB, PMD_HS },
	{ 0x7888, 8064, UNIPRO_DBG_APB, PMD_HS },
	{ 0x788C, 28224, UNIPRO_DBG_APB, PMD_HS },
	{ 0x7890, 20160, UNIPRO_DBG_APB, PMD_HS },
	{ 0x78B8, 12000, UNIPRO_DBG_APB, PMD_HS },
	{ 0x78BC, 32000, UNIPRO_DBG_APB, PMD_HS },
	{ 0x78C0, 16000, UNIPRO_DBG_APB, PMD_HS },
	{ 0xC8, 0xBC, PHY_PMA_TRSV, PMD_HS },
	{ 0xF0, 0x7F, PHY_PMA_TRSV, PMD_HS },
	{ 0x120, 0xC0, PHY_PMA_TRSV, PMD_HS },
	{ 0x128, 0x08, PHY_PMA_TRSV, PMD_HS_G1 },
	{ 0x128, 0x02, PHY_PMA_TRSV, PMD_HS_G2 },
	{ 0x128, 0x00, PHY_PMA_TRSV, PMD_HS_G3 },
	{ 0x12C, 0x10, PHY_PMA_TRSV, PMD_HS_G1_G3 },
	{ 0x12C, 0x00, PHY_PMA_TRSV, PMD_HS_G2 },
	{ 0x134, 0xd3, PHY_PMA_TRSV, PMD_HS_G1 },
	{ 0x134, 0x73, PHY_PMA_TRSV, PMD_HS_G2 },
	{ 0x134, 0x63, PHY_PMA_TRSV, PMD_HS_G3 },
	{ }
};

static const struct cal_cfg post_calib_of_hs[] = {
	{ 0x1fc, 0x40, PHY_CDR_AFC_WAIT, PMD_HS },
	{ }
};

static bool is_hs_mode(u8 mode)
{
	return mode == FAST_MODE || mode == FASTAUTO_MODE;
}

static bool cal_pmd_match(struct exynos9610_ufs *ufs, u8 pmd, bool use_pmd)
{
	bool hs = is_hs_mode(ufs->pmd_mode);
	u8 g = ufs->pmd_gear;

	if (!use_pmd || pmd == PMD_ALL)
		return true;

	switch (pmd) {
	case PMD_PWM:
		return !hs;
	case PMD_HS:
		return hs;
	case PMD_HS_G1:
		return hs && g == 1;
	case PMD_HS_G2:
		return hs && g == 2;
	case PMD_HS_G3:
		return hs && g == 3;
	case PMD_HS_G1_G3:
		return hs && (g == 1 || g == 3);
	}

	return false;
}

static u32 cal_mclk_period(struct exynos9610_ufs *ufs)
{
	return 1000000000UL / ufs->mclk_rate;
}

static int cal_wait_cdr_afc(struct exynos9610_ufs *ufs, u32 addr, u32 mask,
			    int lane)
{
	u32 val = 0;
	int i;

	for (i = 0; i < 100; i++) {
		udelay(40);
		val = phy_pma_readl(ufs, PHY_PMA_TRSV_ADDR(addr, lane));
		if ((val & mask) == mask)
			return 0;
		udelay(1);
		phy_pma_writel(ufs, 0x7F, PHY_PMA_TRSV_ADDR(0xF0, lane));
		phy_pma_writel(ufs, 0xFF, PHY_PMA_TRSV_ADDR(0xF0, lane));
	}

	printf("UFS: lane %d CDR AFC did not lock (0x%x = 0x%02x)\n", lane,
	       addr, val);

	return -ETIMEDOUT;
}

static int cal_config(struct exynos9610_ufs *ufs, const struct cal_cfg *cfg,
		      bool use_pmd)
{
	struct ufs_hba *hba = ufs->hba;
	int ret = 0;
	u32 i;

	for (; cfg->lyr != CAL_END; cfg++) {
		if (!cal_pmd_match(ufs, cfg->pmd, use_pmd))
			continue;

		for (i = 0; i < ufs->avail_lanes; i++) {
			switch (cfg->lyr) {
			case PHY_PCS_COMN:
			case UNIPRO_STD_MIB:
			case UNIPRO_DBG_MIB:
				if (i == 0)
					ufshcd_dme_set(hba,
						       UIC_ARG_MIB(cfg->addr),
						       cfg->val);
				break;
			case UNIPRO_DBG_PRD:
				if (i == 0)
					ufshcd_dme_set(hba,
						       UIC_ARG_MIB(cfg->addr),
						       cal_mclk_period(ufs));
				break;
			case PHY_PCS_RX:
				ufshcd_dme_set(hba, UIC_ARG_MIB_SEL(cfg->addr,
					       RX_LANE_0 + i), cfg->val);
				break;
			case PHY_PCS_TX:
				ufshcd_dme_set(hba, UIC_ARG_MIB_SEL(cfg->addr,
					       TX_LANE_0 + i), cfg->val);
				break;
			case PHY_PCS_RX_PRD:
				ufshcd_dme_set(hba, UIC_ARG_MIB_SEL(cfg->addr,
					       RX_LANE_0 + i),
					       cal_mclk_period(ufs));
				break;
			case PHY_PCS_TX_PRD:
				ufshcd_dme_set(hba, UIC_ARG_MIB_SEL(cfg->addr,
					       TX_LANE_0 + i),
					       cal_mclk_period(ufs));
				break;
			case PHY_PMA_COMN:
				if (i == 0)
					phy_pma_writel(ufs, cfg->val, cfg->addr);
				break;
			case PHY_PMA_TRSV:
				phy_pma_writel(ufs, cfg->val,
					       PHY_PMA_TRSV_ADDR(cfg->addr, i));
				break;
			case UNIPRO_DBG_APB:
				/* As in Samsung's CAL: only with a 2nd lane */
				if (i == 1)
					writel(cfg->val, ufs->unipro + cfg->addr);
				break;
			case PHY_CDR_AFC_WAIT:
				if (cal_wait_cdr_afc(ufs, cfg->addr, cfg->val, i))
					ret = -ETIMEDOUT;
				break;
			case COMMON_WAIT:
				if (i == 0)
					udelay(cfg->val);
				break;
			}
		}
	}

	return ret;
}

/*
 * Samsung's recommendation for its own UFS devices:
 * host activate time < device's, host hibern8 time > device's.
 */
static void cal_hibern8_values(struct exynos9610_ufs *ufs)
{
	struct ufs_hba *hba = ufs->hba;
	u32 hw_cap_min_tactivate = 0;
	u32 peer_rx_min_actv_time_cap = 0;
	u32 max_rx_hibern8_time_cap = 0;

	ufshcd_dme_get(hba, UIC_ARG_MIB_SEL(0x8F, RX_LANE_0),
		       &hw_cap_min_tactivate);
	ufshcd_dme_get(hba, UIC_ARG_MIB(PA_TACTIVATE),
		       &peer_rx_min_actv_time_cap);
	ufshcd_dme_get(hba, UIC_ARG_MIB(PA_HIBERN8TIME),
		       &max_rx_hibern8_time_cap);

	if (peer_rx_min_actv_time_cap >= hw_cap_min_tactivate)
		ufshcd_dme_peer_set(hba, UIC_ARG_MIB(PA_TACTIVATE),
				    peer_rx_min_actv_time_cap + 1);
	ufshcd_dme_set(hba, UIC_ARG_MIB(PA_HIBERN8TIME),
		       max_rx_hibern8_time_cap + 1);
}

/* ------------------------------------------------------------------ */
/* System side: PMU, coherency, pins, VCC, clocks, secure monitor      */
/* ------------------------------------------------------------------ */

static unsigned long exynos_smc(unsigned long cmd, unsigned long arg1,
				unsigned long arg2, unsigned long arg3)
{
	register unsigned long x0 asm("x0") = cmd;
	register unsigned long x1 asm("x1") = arg1;
	register unsigned long x2 asm("x2") = arg2;
	register unsigned long x3 asm("x3") = arg3;

	asm volatile("dsb sy\n"
		     "smc #0\n"
		     : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
		     :
		     : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
		       "x12", "x13", "x14", "x15", "x16", "x17", "memory");

	return x0;
}

static unsigned long exynos9610_pll_rate(u32 con0)
{
	u32 m = (con0 >> 16) & 0x3ff;
	u32 p = (con0 >> 8) & 0x3f;
	u32 s = con0 & 0x7;

	if (!p)
		return 0;

	return (unsigned long)((u64)OSCCLK_HZ * m / (p << s));
}

/* UniPro main clock = CMU_TOP UFS_EMBD through the CMU_FSYS user mux */
static unsigned long exynos9610_ufs_calc_mclk(struct exynos9610_ufs *ufs)
{
	u32 user = readl(ufs->cmu_fsys + CMU_FSYS_MUX_UFS_EMBD_USER);
	u32 mux = readl(ufs->cmu_top + CMU_TOP_MUX_UFS_EMBD) & 0x3;
	u32 div = (readl(ufs->cmu_top + CMU_TOP_DIV_UFS_EMBD) & 0xf) + 1;
	unsigned long parent;

	if (!(user & CMU_USER_MUX_SEL))
		return OSCCLK_HZ;

	switch (mux) {
	case 1:
		parent = exynos9610_pll_rate(readl(ufs->cmu_top +
						   CMU_TOP_PLL_CON0_SHARED0)) / 4;
		break;
	case 2:
		parent = exynos9610_pll_rate(readl(ufs->cmu_top +
						   CMU_TOP_PLL_CON0_SHARED1)) / 4;
		break;
	default:
		parent = OSCCLK_HZ;
		break;
	}

	return parent / div;
}

static void exynos9610_ufs_clocks(struct exynos9610_ufs *ufs)
{
	unsigned long cmu_rate = exynos9610_ufs_calc_mclk(ufs);
	unsigned long sboot_rate = ufs->sboot_1us_cnt * 1000000UL;

	printf("UFS: CMU mux=%u div=%u user=%u gates top=%08x aclk=%08x unipro=%08x fmp=%08x qch=%08x/%08x\n",
	       readl(ufs->cmu_top + CMU_TOP_MUX_UFS_EMBD) & 0x3,
	       (readl(ufs->cmu_top + CMU_TOP_DIV_UFS_EMBD) & 0xf) + 1,
	       !!(readl(ufs->cmu_fsys + CMU_FSYS_MUX_UFS_EMBD_USER) &
		  CMU_USER_MUX_SEL),
	       readl(ufs->cmu_top + CMU_TOP_GATE_UFS_EMBD),
	       readl(ufs->cmu_fsys + CMU_FSYS_GATE_UFS_ACLK),
	       readl(ufs->cmu_fsys + CMU_FSYS_GATE_UFS_UNIPRO),
	       readl(ufs->cmu_fsys + CMU_FSYS_GATE_UFS_FMP),
	       readl(ufs->cmu_fsys + CMU_FSYS_QCH_UFS),
	       readl(ufs->cmu_fsys + CMU_FSYS_QCH_UFS_FMP));

	/*
	 * Trust the CMU when it gives a sane rate. S-Boot's 1 us tick count
	 * (MHz, rounded down) is the cross-check and the fallback.
	 */
	if (cmu_rate >= 20000000UL && cmu_rate <= 300000000UL)
		ufs->mclk_rate = cmu_rate;
	else if (sboot_rate >= 20000000UL && sboot_rate <= 300000000UL)
		ufs->mclk_rate = sboot_rate;
	else
		ufs->mclk_rate = DEFAULT_MCLK_HZ;

	printf("UFS: UniPro mclk %lu Hz (CMU %lu Hz, S-Boot tick %u MHz)\n",
	       ufs->mclk_rate, cmu_rate, ufs->sboot_1us_cnt);
	if (sboot_rate && cmu_rate / 1000000UL != ufs->sboot_1us_cnt)
		printf("UFS: warning: CMU and S-Boot disagree on mclk\n");
}

static void exynos9610_set_field(void __iomem *reg, u32 shift, u32 width,
				 u32 val, const char *what)
{
	u32 mask = GENMASK(shift + width - 1, shift);
	u32 old = readl(reg);

	if ((old & mask) == (val << shift))
		return;

	printf("UFS: setting %s (0x%08x -> 0x%08x)\n", what, old,
	       (old & ~mask) | (val << shift));
	writel((old & ~mask) | (val << shift), reg);
}

static void exynos9610_ufs_system_init(struct exynos9610_ufs *ufs)
{
	void __iomem *gpf0 = ufs->pinctrl_fsys + GPF0_OFFSET;
	void __iomem *gpg4 = ufs->pinctrl_top + GPG4_OFFSET;
	u32 coh;

	/* UFS VCC: fixed regulator on gpg4-0, output high */
	printf("UFS: VCC gpg4-0 con=%08x dat=%08x\n",
	       readl(gpg4 + GPIO_CON), readl(gpg4 + GPIO_DAT));
	exynos9610_set_field(gpg4 + GPIO_DAT, GPG4_VCC_PIN, 1, 1,
			     "VCC enable level");
	exynos9610_set_field(gpg4 + GPIO_CON, GPG4_VCC_PIN * 4, 4, 1,
			     "VCC pin to output");

	/* Reference clock out and device reset pins belong to the UFS block */
	printf("UFS: pins gpf0 con=%08x\n", readl(gpf0 + GPIO_CON));
	exynos9610_set_field(gpf0 + GPIO_CON, GPF0_REFCLK_PIN * 4, 4,
			     GPF0_UFS_FUNC, "gpf0-0 to ufs-refclk-out");
	exynos9610_set_field(gpf0 + GPIO_CON, GPF0_RSTN_PIN * 4, 4,
			     GPF0_UFS_FUNC, "gpf0-1 to ufs-rst-n");

	/* PHY isolation bypass */
	printf("UFS: PMU PHY iso 0x%08x\n", readl(ufs->pmu + PMU_UFS_PHY_ISO));
	exynos9610_set_field(ufs->pmu + PMU_UFS_PHY_ISO, 0, 1, 1,
			     "PHY isolation bypass");

	/*
	 * IO coherency: Linux turns it on. We do our own cache maintenance,
	 * so either setting works; leave S-Boot's choice alone.
	 */
	coh = readl(ufs->sysreg + SYSREG_FSYS_COHERENCY);
	printf("UFS: FSYS coherency 0x%08x (%s)\n", coh,
	       (coh & SYSREG_FSYS_COHERENCY_MASK) ==
	       SYSREG_FSYS_COHERENCY_MASK ? "on" : "off");

	exynos9610_ufs_clocks(ufs);
}

static void exynos9610_ufs_secure_init(struct exynos9610_ufs *ufs)
{
	unsigned long ret;

	if (!ufs->use_fmp) {
		printf("UFS: ufs_fmp=0: no FMP/SMU setup, 16 byte PRDT\n");
		return;
	}

	/*
	 * What Linux does at probe: FMP descriptor type 3 (128 byte PRDT
	 * entries with inline crypto fields) and SMU init, all LUs open.
	 */
	printf("UFS: FMP/SMU setup by secure monitor call (if this hangs:\n"
	       "     setenv ufs_fmp 0)\n");
	exynos9610_ufs_show();
	ret = exynos_smc(SMC_CMD_FMP_SECURITY, 0, 0, FMP_CFG_DESCTYPE_3);
	printf("UFS: FMP security config -> %ld\n", (long)ret);
	ret = exynos_smc(SMC_CMD_SMU, SMU_INIT, 0, 0);
	printf("UFS: SMU init -> %ld\n", (long)ret);
}

/* ------------------------------------------------------------------ */
/* Host controller                                                    */
/* ------------------------------------------------------------------ */

static void exynos9610_ufs_auto_hci_clk(struct exynos9610_ufs *ufs, bool en)
{
	u32 reg = hci_readl(ufs, HCI_FORCE_HCS);

	if (en)
		hci_writel(ufs, reg | HCI_CORECLK_STOP_EN, HCI_FORCE_HCS);
	else
		hci_writel(ufs, reg & ~HCI_CORECLK_STOP_EN, HCI_FORCE_HCS);
}

static void exynos9610_ufs_init_host(struct exynos9610_ufs *ufs)
{
	u32 reg;

	exynos9610_ufs_auto_hci_clk(ufs, false);

	/* Interrupt aggregation tick: 1 us */
	reg = hci_readl(ufs, HCI_UFSHCI_V2P1_CTRL);
	hci_writel(ufs, reg | IA_TICK_SEL, HCI_UFSHCI_V2P1_CTRL);
	hci_writel(ufs, (ufs->mclk_rate / 1000000) & CNT_VAL_1US_MASK,
		   HCI_1US_TO_CNT_VAL);

	hci_writel(ufs, 0xA, HCI_DATA_REORDER);
	hci_writel(ufs, PRDT_PREFECT_EN | PRDT_SET_SIZE(12),
		   HCI_TXPRDT_ENTRY_SIZE);
	hci_writel(ufs, PRDT_SET_SIZE(12), HCI_RXPRDT_ENTRY_SIZE);
	hci_writel(ufs, 0xFFFFFFFF, HCI_UTRL_NEXUS_TYPE);
	hci_writel(ufs, 0xFFFFFFFF, HCI_UTMRL_NEXUS_TYPE);
	hci_writel(ufs, WLU_EN | BURST_LEN(3), HCI_AXIDMA_RWDATA_BURST_LEN);

	/* Hardware clock gating is controlled by UFS_ACG_DISABLE */
	reg = hci_readl(ufs, HCI_IOP_ACG_DISABLE);
	hci_writel(ufs, reg & ~HCI_IOP_ACG_DISABLE_EN, HCI_IOP_ACG_DISABLE);
}

/* Host software reset, host setup and device reset (Linux: host_reset) */
static int exynos9610_ufs_host_reset(struct exynos9610_ufs *ufs)
{
	ulong start;

	exynos9610_ufs_auto_hci_clk(ufs, false);

	hci_writel(ufs, UFS_SW_RST_MASK, HCI_SW_RST);
	start = get_timer(0);
	while (hci_readl(ufs, HCI_SW_RST) & UFS_SW_RST_MASK) {
		if (get_timer(start) > 10) {
			printf("UFS: host sw reset timed out (0x%x)\n",
			       hci_readl(ufs, HCI_SW_RST));
			return -ETIMEDOUT;
		}
		udelay(10);
	}

	exynos9610_ufs_init_host(ufs);

	/* Device reset through the controller's reset pin */
	hci_writel(ufs, 0, HCI_GPIO_OUT);
	udelay(5);
	hci_writel(ufs, 1, HCI_GPIO_OUT);

	return 0;
}

static int exynos9610_ufs_init(struct ufs_hba *hba)
{
	struct exynos9610_ufs *ufs = dev_get_priv(hba->dev);

	ufs->hba = hba;
	ufs->use_fmp = env_get_ulong("ufs_fmp", 10, 1) != 0;

	printf("UFS: Exynos 9610 UFS host, UFSHCI %08x\n",
	       ufshcd_readl(hba, REG_UFS_VERSION));

	/* S-Boot left the controller running; note what it used */
	ufs->sboot_1us_cnt = hci_readl(ufs, HCI_1US_TO_CNT_VAL) &
			     CNT_VAL_1US_MASK;
	printf("UFS: S-Boot state: HCE=%x HCS=%08x txprdt=%08x\n",
	       ufshcd_readl(hba, REG_CONTROLLER_ENABLE),
	       ufshcd_readl(hba, REG_CONTROLLER_STATUS),
	       hci_readl(ufs, HCI_TXPRDT_ENTRY_SIZE));

	exynos9610_ufs_system_init(ufs);
	exynos9610_ufs_secure_init(ufs);

	hba->quirks |= UFSHCD_QUIRK_PRDT_BYTE_GRAN |
		       UFSHCD_QUIRK_BROKEN_INTR_AGGR |
		       UFSHCD_QUIRK_4KB_DMA_ALIGNMENT;
	hba->sg_entry_size = ufs->use_fmp ? FMP_PRDT_ENTRY_SIZE : 0;
	exynos9610_ufs_show();

	return 0;
}

static int exynos9610_ufs_hce_enable_notify(struct ufs_hba *hba,
					    enum ufs_notify_change_status status)
{
	struct exynos9610_ufs *ufs = dev_get_priv(hba->dev);
	u32 rx = 0, tx = 0;
	u32 reg;

	switch (status) {
	case PRE_CHANGE:
		return exynos9610_ufs_host_reset(ufs);
	case POST_CHANGE:
		/* Let the HCI stop idle clocks itself, ungate them now */
		reg = hci_readl(ufs, HCI_FORCE_HCS);
		hci_writel(ufs, reg | CLK_STOP_CTRL_EN_ALL, HCI_FORCE_HCS);
		reg = hci_readl(ufs, HCI_CLKSTOP_CTRL);
		hci_writel(ufs, reg & ~CLK_STOP_ALL, HCI_CLKSTOP_CTRL);
		reg = hci_readl(ufs, HCI_UFS_ACG_DISABLE);
		hci_writel(ufs, reg | HCI_UFS_ACG_DISABLE_EN,
			   HCI_UFS_ACG_DISABLE);

		ufshcd_dme_get(hba, UIC_ARG_MIB(PA_AVAILRXDATALANES), &rx);
		ufshcd_dme_get(hba, UIC_ARG_MIB(PA_AVAILTXDATALANES), &tx);
		if (!rx || !tx) {
			printf("UFS: host reports no data lanes (rx %u tx %u)\n",
			       rx, tx);
			return -EINVAL;
		}
		ufs->avail_lanes = rx;
		printf("UFS: host controller enabled, %u RX / %u TX lanes\n",
		       rx, tx);
		exynos9610_ufs_show();
		return 0;
	}

	return 0;
}

static int exynos9610_ufs_link_startup_notify(struct ufs_hba *hba,
					      enum ufs_notify_change_status status)
{
	struct exynos9610_ufs *ufs = dev_get_priv(hba->dev);
	u32 rx = 0, tx = 0;

	switch (status) {
	case PRE_CHANGE:
		hci_writel(ufs, DFES_ERR_EN | DFES_DEF_DL_ERRS,
			   HCI_ERROR_EN_DL_LAYER);
		hci_writel(ufs, DFES_ERR_EN | DFES_DEF_N_ERRS,
			   HCI_ERROR_EN_N_LAYER);
		hci_writel(ufs, DFES_ERR_EN | DFES_DEF_T_ERRS,
			   HCI_ERROR_EN_T_LAYER);

		printf("UFS: M-PHY/UniPro calibration, link startup...\n");
		exynos9610_ufs_show();
		return cal_config(ufs, init_cfg, false);
	case POST_CHANGE:
		ufshcd_dme_get(hba, UIC_ARG_MIB(PA_ACTIVETXDATALANES), &tx);
		ufshcd_dme_get(hba, UIC_ARG_MIB(PA_ACTIVERXDATALANES), &rx);
		printf("UFS: link up (PWM-G1), active lanes rx %u tx %u, linkstartup cnf 0x%x\n",
		       rx, tx,
		       readl(ufs->unipro + UNIP_DME_LINKSTARTUP_CNF_RESULT));

		exynos9610_ufs_show();
		cal_hibern8_values(ufs);
		return cal_config(ufs, post_init_cfg, false);
	}

	return 0;
}

static int exynos9610_ufs_get_max_pwr_mode(struct ufs_hba *hba,
					   struct ufs_pwr_mode_info *max)
{
	struct ufs_pa_layer_attr *info = &max->info;
	ulong gear = env_get_ulong("ufs_gear", 10, 3);

	printf("UFS: device max: rx G%u x%u, tx G%u x%u\n", info->gear_rx,
	       info->lane_rx, info->gear_tx, info->lane_tx);

	if (!gear) {
		/* Stay in the mode link startup left us in */
		memcpy(info, &hba->pwr_info, sizeof(*info));
		printf("UFS: ufs_gear=0: staying in PWM-G1\n");
		return 0;
	}

	/* Samsung's DT for the A51: HS gear 3, one lane, rate B */
	if (gear > 3)
		gear = 3;
	info->gear_rx = min_t(u32, info->gear_rx, gear);
	info->gear_tx = min_t(u32, info->gear_tx, gear);
	info->lane_rx = min_t(u32, info->lane_rx, 1);
	info->lane_tx = min_t(u32, info->lane_tx, 1);
	info->pwr_rx = FAST_MODE;
	info->pwr_tx = FAST_MODE;
	info->hs_rate = PA_HS_MODE_B;

	return 0;
}

static int exynos9610_ufs_pwr_change_notify(struct ufs_hba *hba,
					    enum ufs_notify_change_status status,
					    struct ufs_pa_layer_attr *pwr)
{
	struct exynos9610_ufs *ufs = dev_get_priv(hba->dev);
	int ret;

	switch (status) {
	case PRE_CHANGE:
		ufs->pmd_mode = pwr->pwr_rx;
		ufs->pmd_gear = pwr->gear_rx;
		ufs->pmd_lane = pwr->lane_rx;
		ufs->pmd_hs_series = pwr->hs_rate;
		printf("UFS: switching to %s-G%u x%u%s...\n",
		       is_hs_mode(pwr->pwr_rx) ? "HS" : "PWM", pwr->gear_rx,
		       pwr->lane_rx,
		       is_hs_mode(pwr->pwr_rx) ?
		       (pwr->hs_rate == PA_HS_MODE_B ? " rate B" : " rate A") :
		       "");
		exynos9610_ufs_show();
		return cal_config(ufs, is_hs_mode(pwr->pwr_rx) ?
				  calib_of_hs : calib_of_pwm, true);
	case POST_CHANGE:
		if (is_hs_mode(ufs->pmd_mode)) {
			ret = cal_config(ufs, post_calib_of_hs, true);
			if (ret)
				/* Linux carries on too; reads will tell */
				printf("UFS: warning: CDR AFC lock not confirmed\n");
		}
		printf("UFS: link now %s-G%u x%u\n",
		       is_hs_mode(ufs->pmd_mode) ? "HS" : "PWM", ufs->pmd_gear,
		       ufs->pmd_lane);
		exynos9610_ufs_show();
		return 0;
	}

	return 0;
}

static void exynos9610_ufs_setup_xfer_req(struct ufs_hba *hba, int tag,
					  bool scsi)
{
	struct exynos9610_ufs *ufs = dev_get_priv(hba->dev);
	u32 type = hci_readl(ufs, HCI_UTRL_NEXUS_TYPE);

	/* Nexus type: set for SCSI commands, clear for query/NOP */
	if (scsi)
		type |= BIT(tag);
	else
		type &= ~BIT(tag);
	hci_writel(ufs, type, HCI_UTRL_NEXUS_TYPE);
}

static struct ufs_hba_ops exynos9610_ufs_ops = {
	.init			= exynos9610_ufs_init,
	.get_max_pwr_mode	= exynos9610_ufs_get_max_pwr_mode,
	.hce_enable_notify	= exynos9610_ufs_hce_enable_notify,
	.link_startup_notify	= exynos9610_ufs_link_startup_notify,
	.pwr_change_notify	= exynos9610_ufs_pwr_change_notify,
	.setup_xfer_req		= exynos9610_ufs_setup_xfer_req,
};

static int exynos9610_ufs_map(struct udevice *dev, const char *name,
			      void __iomem **reg)
{
	*reg = dev_read_addr_name_ptr(dev, name);
	if (!*reg) {
		dev_err(dev, "missing \"%s\" registers\n", name);
		return -EINVAL;
	}

	return 0;
}

static int exynos9610_ufs_probe(struct udevice *dev)
{
	struct exynos9610_ufs *ufs = dev_get_priv(dev);
	int ret;

	ret = exynos9610_ufs_map(dev, "vs_hci", &ufs->vs_hci) ?:
	      exynos9610_ufs_map(dev, "unipro", &ufs->unipro) ?:
	      exynos9610_ufs_map(dev, "ufsp", &ufs->ufsp) ?:
	      exynos9610_ufs_map(dev, "phy", &ufs->phy) ?:
	      exynos9610_ufs_map(dev, "pmu", &ufs->pmu) ?:
	      exynos9610_ufs_map(dev, "sysreg", &ufs->sysreg) ?:
	      exynos9610_ufs_map(dev, "cmu_top", &ufs->cmu_top) ?:
	      exynos9610_ufs_map(dev, "cmu_fsys", &ufs->cmu_fsys) ?:
	      exynos9610_ufs_map(dev, "pinctrl_fsys", &ufs->pinctrl_fsys) ?:
	      exynos9610_ufs_map(dev, "pinctrl_top", &ufs->pinctrl_top);
	if (ret)
		return ret;

	ret = ufshcd_probe(dev, &exynos9610_ufs_ops);
	if (ret)
		printf("UFS: bring-up failed (%d)\n", ret);
	else
		printf("UFS: ready\n");
	exynos9610_ufs_show();

	return ret;
}

static const struct udevice_id exynos9610_ufs_ids[] = {
	{ .compatible = "samsung,exynos9610-ufs" },
	{ }
};

U_BOOT_DRIVER(exynos9610_ufs) = {
	.name		= "exynos9610-ufs",
	.id		= UCLASS_UFS,
	.of_match	= exynos9610_ufs_ids,
	.probe		= exynos9610_ufs_probe,
	.priv_auto	= sizeof(struct exynos9610_ufs),
};
