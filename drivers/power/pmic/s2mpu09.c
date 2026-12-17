// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S2MPU09 PMIC (Exynos 9610/9611 phones such as the Galaxy A51)
 *
 * The PMIC sits on the SoC's SPEEDY bus, which the APM firmware owns, so
 * every register access is a command to the APM (see exynos_acpm.c), the
 * same way the stock kernel does it with CONFIG_EXYNOS_ACPM.
 *
 * Register addresses are 12 bits: block << 8 | register, with block 0 the
 * common block, 1 the PMIC, 2 the RTC (vendor s2mpu09.h, rtc-s2mp.h).
 */

#include <dm.h>
#include <errno.h>
#include <exynos_acpm.h>
#include <log.h>
#include <power/pmic.h>

#define S2MPU09_REG_COUNT	0x300

struct s2mpu09_priv {
	unsigned int chan;
};

static int s2mpu09_reg_count(struct udevice *dev)
{
	return S2MPU09_REG_COUNT;
}

static int s2mpu09_read(struct udevice *dev, uint reg, uint8_t *buf, int len)
{
	struct s2mpu09_priv *priv = dev_get_priv(dev);
	int i, ret;

	for (i = 0; i < len; i++) {
		ret = exynos_acpm_pmic_rw(dev_get_parent(dev), priv->chan,
					  ACPM_MFD_READ, reg + i, &buf[i], 0);
		if (ret)
			return ret;
	}

	return 0;
}

static int s2mpu09_write(struct udevice *dev, uint reg, const uint8_t *buf,
			 int len)
{
	struct s2mpu09_priv *priv = dev_get_priv(dev);
	int i, ret;
	u8 val;

	for (i = 0; i < len; i++) {
		val = buf[i];
		ret = exynos_acpm_pmic_rw(dev_get_parent(dev), priv->chan,
					  ACPM_MFD_WRITE, reg + i, &val, 0);
		if (ret)
			return ret;
	}

	return 0;
}

static int s2mpu09_probe(struct udevice *dev)
{
	struct s2mpu09_priv *priv = dev_get_priv(dev);
	struct udevice *acpm;
	int ret;

	ret = exynos_acpm_get(&acpm);
	if (ret)
		return ret;
	if (acpm != dev_get_parent(dev))
		return -EINVAL;

	priv->chan = dev_read_u32_default(dev, "samsung,acpm-ipc-channel", 2);

	return 0;
}

static struct dm_pmic_ops s2mpu09_ops = {
	.reg_count	= s2mpu09_reg_count,
	.read		= s2mpu09_read,
	.write		= s2mpu09_write,
};

static const struct udevice_id s2mpu09_ids[] = {
	{ .compatible = "samsung,s2mpu09-pmic" },
	{ }
};

U_BOOT_DRIVER(s2mpu09_pmic) = {
	.name		= "s2mpu09_pmic",
	.id		= UCLASS_PMIC,
	.of_match	= s2mpu09_ids,
	.probe		= s2mpu09_probe,
	.priv_auto	= sizeof(struct s2mpu09_priv),
	.ops		= &s2mpu09_ops,
};
