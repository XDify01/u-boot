// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos9610/9611 pinctrl driver.
 *
 * Bank layout from Samsung's exynos9610 kernel tables: every bank uses
 * 4-bit CON, 1-bit DAT, 4-bit PUD and 4-bit DRV fields at 0x0/0x4/0x8/0xc,
 * like Exynos850. Based on pinctrl-exynos850.c.
 */

#include <dm.h>
#include <dm/pinctrl.h>
#include "pinctrl-exynos.h"

#define EXYNOS9610_PIN_BANK(pins, reg, id)		\
	{						\
		.type		= &exynos9610_bank_type,	\
		.offset		= reg,			\
		.nr_pins	= pins,			\
		.name		= id			\
	}

/* CON, DAT, PUD, DRV */
static const struct samsung_pin_bank_type exynos9610_bank_type = {
	.fld_width = { 4, 1, 4, 4, },
	.reg_offset = { 0x00, 0x04, 0x08, 0x0c, },
};

static const struct pinctrl_ops exynos9610_pinctrl_ops = {
	.set_state = exynos_pinctrl_set_state
};

/* pin banks of exynos9610 pin-controller 0 (ALIVE, 0x11850000) */
static const struct samsung_pin_bank_data exynos9610_pin_banks0[] = {
	EXYNOS9610_PIN_BANK(6, 0x000, "etc0"),
	EXYNOS9610_PIN_BANK(8, 0x020, "gpa0"),
	EXYNOS9610_PIN_BANK(8, 0x040, "gpa1"),
	EXYNOS9610_PIN_BANK(8, 0x060, "gpa2"),
	EXYNOS9610_PIN_BANK(5, 0x080, "gpq0"),
};

/* pin banks of exynos9610 pin-controller 1 (CMGP, 0x11c20000) */
static const struct samsung_pin_bank_data exynos9610_pin_banks1[] = {
	EXYNOS9610_PIN_BANK(1, 0x000, "gpm0"),
	EXYNOS9610_PIN_BANK(1, 0x020, "gpm1"),
	EXYNOS9610_PIN_BANK(1, 0x040, "gpm2"),
	EXYNOS9610_PIN_BANK(1, 0x060, "gpm3"),
	EXYNOS9610_PIN_BANK(1, 0x080, "gpm4"),
	EXYNOS9610_PIN_BANK(1, 0x0a0, "gpm5"),
	EXYNOS9610_PIN_BANK(1, 0x0c0, "gpm6"),
	EXYNOS9610_PIN_BANK(1, 0x0e0, "gpm7"),
	EXYNOS9610_PIN_BANK(1, 0x100, "gpm8"),
	EXYNOS9610_PIN_BANK(1, 0x120, "gpm9"),
	EXYNOS9610_PIN_BANK(1, 0x140, "gpm10"),
	EXYNOS9610_PIN_BANK(1, 0x160, "gpm11"),
	EXYNOS9610_PIN_BANK(1, 0x180, "gpm12"),
	EXYNOS9610_PIN_BANK(1, 0x1a0, "gpm13"),
	EXYNOS9610_PIN_BANK(1, 0x1c0, "gpm14"),
	EXYNOS9610_PIN_BANK(1, 0x1e0, "gpm15"),
	EXYNOS9610_PIN_BANK(1, 0x200, "gpm16"),
	EXYNOS9610_PIN_BANK(1, 0x220, "gpm17"),
	EXYNOS9610_PIN_BANK(1, 0x240, "gpm18"),
	EXYNOS9610_PIN_BANK(1, 0x260, "gpm19"),
	EXYNOS9610_PIN_BANK(1, 0x280, "gpm20"),
	EXYNOS9610_PIN_BANK(1, 0x2a0, "gpm21"),
	EXYNOS9610_PIN_BANK(1, 0x2c0, "gpm22"),
	EXYNOS9610_PIN_BANK(1, 0x2e0, "gpm23"),
	EXYNOS9610_PIN_BANK(1, 0x300, "gpm24"),
	EXYNOS9610_PIN_BANK(1, 0x320, "gpm25"),
};

/* pin banks of exynos9610 pin-controller 2 (DISPAUD, 0x14a60000) */
static const struct samsung_pin_bank_data exynos9610_pin_banks2[] = {
	EXYNOS9610_PIN_BANK(5, 0x000, "gpb0"),
	EXYNOS9610_PIN_BANK(4, 0x020, "gpb1"),
	EXYNOS9610_PIN_BANK(5, 0x040, "gpb2"),
};

/* pin banks of exynos9610 pin-controller 3 (FSYS, 0x13490000) */
static const struct samsung_pin_bank_data exynos9610_pin_banks3[] = {
	EXYNOS9610_PIN_BANK(4, 0x000, "gpf0"),
	EXYNOS9610_PIN_BANK(8, 0x020, "gpf1"),
	EXYNOS9610_PIN_BANK(6, 0x040, "gpf2"),
};

/* pin banks of exynos9610 pin-controller 4 (TOP, 0x139b0000) */
static const struct samsung_pin_bank_data exynos9610_pin_banks4[] = {
	EXYNOS9610_PIN_BANK(8, 0x000, "gpp0"),
	EXYNOS9610_PIN_BANK(6, 0x020, "gpp1"),
	EXYNOS9610_PIN_BANK(8, 0x040, "gpp2"),
	EXYNOS9610_PIN_BANK(8, 0x060, "gpc0"),
	EXYNOS9610_PIN_BANK(8, 0x080, "gpc1"),
	EXYNOS9610_PIN_BANK(5, 0x0a0, "gpc2"),
	EXYNOS9610_PIN_BANK(8, 0x0c0, "gpg0"),
	EXYNOS9610_PIN_BANK(8, 0x0e0, "gpg1"),
	EXYNOS9610_PIN_BANK(8, 0x100, "gpg2"),
	EXYNOS9610_PIN_BANK(6, 0x120, "gpg3"),
	EXYNOS9610_PIN_BANK(3, 0x140, "gpg4"),
};

/* pin banks of exynos9610 pin-controller 5 (SHUB, 0x11080000) */
static const struct samsung_pin_bank_data exynos9610_pin_banks5[] = {
	EXYNOS9610_PIN_BANK(4, 0x000, "gph0"),
	EXYNOS9610_PIN_BANK(3, 0x020, "gph1"),
};

static const struct samsung_pin_ctrl exynos9610_pin_ctrl[] = {
	{
		/* pin-controller instance 0 ALIVE data */
		.pin_banks	= exynos9610_pin_banks0,
		.nr_banks	= ARRAY_SIZE(exynos9610_pin_banks0),
	}, {
		/* pin-controller instance 1 CMGP data */
		.pin_banks	= exynos9610_pin_banks1,
		.nr_banks	= ARRAY_SIZE(exynos9610_pin_banks1),
	}, {
		/* pin-controller instance 2 DISPAUD data */
		.pin_banks	= exynos9610_pin_banks2,
		.nr_banks	= ARRAY_SIZE(exynos9610_pin_banks2),
	}, {
		/* pin-controller instance 3 FSYS data */
		.pin_banks	= exynos9610_pin_banks3,
		.nr_banks	= ARRAY_SIZE(exynos9610_pin_banks3),
	}, {
		/* pin-controller instance 4 TOP data */
		.pin_banks	= exynos9610_pin_banks4,
		.nr_banks	= ARRAY_SIZE(exynos9610_pin_banks4),
	}, {
		/* pin-controller instance 5 SHUB data */
		.pin_banks	= exynos9610_pin_banks5,
		.nr_banks	= ARRAY_SIZE(exynos9610_pin_banks5),
	},
	{/* list terminator */}
};

static const struct udevice_id exynos9610_pinctrl_ids[] = {
	{ .compatible = "samsung,exynos9610-pinctrl",
		.data = (ulong)exynos9610_pin_ctrl },
	{ }
};

U_BOOT_DRIVER(pinctrl_exynos9610) = {
	.name		= "pinctrl_exynos9610",
	.id		= UCLASS_PINCTRL,
	.of_match	= exynos9610_pinctrl_ids,
	.priv_auto	= sizeof(struct exynos_pinctrl_priv),
	.ops		= &exynos9610_pinctrl_ops,
	.probe		= exynos_pinctrl_probe,
	.bind		= exynos_pinctrl_bind,
};
