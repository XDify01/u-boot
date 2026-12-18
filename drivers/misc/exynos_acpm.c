// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos ACPM IPC (Exynos 9610/9611)
 *
 * The APM, a small core in the always-on block, runs Samsung's ACPM
 * firmware. It owns the PMIC bus (SPEEDY), so on these phones the PMIC
 * is reached by sending commands to the APM rather than by driving the
 * bus directly. Commands go through queues in the APM's SRAM and a
 * mailbox that rings the other side.
 *
 * The layout of the queues is published by the firmware itself in a
 * table ("initdata") at a fixed SRAM offset; this driver reads it the way
 * the stock kernel's acpm_ipc.c does. It only polls: it never touches the
 * mailbox interrupt masks, so whatever runs after U-Boot finds them as
 * the firmware left them.
 *
 * Everything the table says is checked against the SRAM size before it
 * is used, so a firmware that is not running (or a different layout)
 * makes the driver refuse to talk instead of writing to random SRAM.
 * The check is per channel: the 9610 firmware has single-entry channels
 * whose queues live in the mailbox's own registers (outside the SRAM),
 * and those must not stop the PMIC channel from working.
 */

#include <dm.h>
#include <dm/device_compat.h>
#include <errno.h>
#include <exynos_acpm.h>
#include <log.h>
#include <time.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>

/* Mailbox registers */
#define MBOX_INTGR0		0x08	/* AP -> APM: ring (1 << id) << 16 */
#define MBOX_INTCR1		0x20	/* APM -> AP: clear */
#define MBOX_INTGR1		0x1c	/* APM -> AP: raise */
#define MBOX_INTSR1		0x28	/* APM -> AP: status */

/* struct acpm_framework (initdata), all u32 */
#define INIT_IPC_CHANNELS	0x08
#define INIT_NUM_IPC_CHANNELS	0x0c
#define INIT_IPC_AP_MAX		0x18
#define INIT_SIZE		0x60

/* struct ipc_channel, 0x48 bytes */
#define IPC_CH_SIZE		0x48
#define IPC_CH_ID		0x00
#define IPC_CH_RX_REAR		0x10	/* AP -> APM queue (ch.rx_*) */
#define IPC_CH_RX_FRONT		0x14
#define IPC_CH_RX_BASE		0x18
#define IPC_CH_TX_REAR		0x28	/* APM -> AP queue (ch.tx_*) */
#define IPC_CH_TX_FRONT		0x2c
#define IPC_CH_TX_BASE		0x30
#define IPC_CH_Q_LEN		0x34
#define IPC_CH_Q_ELEM_SIZE	0x38
#define IPC_CH_AP_POLL		0x44

#define ACPM_MAX_CHANNELS	16
#define ACPM_SEQ_SHIFT		16
#define ACPM_SEQ_MASK		0x3f
#define ACPM_TIMEOUT_US		15000
#define ACPM_TRIES		5

/* MFD (PMIC) answer, word 1 */
#define MFD_DEST(x)		(((x) >> 8) & 0xff)
#define MFD_RETURN(x)		(((x) >> 24) & 0xff)

struct acpm_queue {
	ulong rear;		/* SRAM address of the rear index */
	ulong front;		/* SRAM address of the front index */
	ulong base;		/* SRAM address of entry 0 */
};

struct acpm_chan {
	u32 id;
	u32 len;
	u32 elem;
	struct acpm_queue to_apm;
	struct acpm_queue from_apm;
	int err;		/* 0 when this channel checked out */
	bool drained;
};

struct exynos_acpm_priv {
	void __iomem *mbox;
	ulong sram;
	ulong sram_size;
	ulong initdata;
	u32 nchan;
	u32 stop_chan;
	u8 seq;
	int state;		/* 0 when the table checked out */
	struct acpm_chan chan[ACPM_MAX_CHANNELS];
};

static u32 acpm_rd(struct exynos_acpm_priv *priv, ulong off)
{
	return readl(priv->sram + off);
}

static bool acpm_fits(struct exynos_acpm_priv *priv, ulong off, ulong len)
{
	return off < priv->sram_size && len <= priv->sram_size - off &&
	       !(off & 3);
}

static int acpm_parse_chan(struct exynos_acpm_priv *priv, u32 table,
			   unsigned int i)
{
	struct acpm_chan *ch = &priv->chan[i];
	ulong desc = table + i * IPC_CH_SIZE;
	ulong qsize;

	ch->id = acpm_rd(priv, desc + IPC_CH_ID);
	ch->len = acpm_rd(priv, desc + IPC_CH_Q_LEN);
	ch->elem = acpm_rd(priv, desc + IPC_CH_Q_ELEM_SIZE);
	ch->to_apm.rear = acpm_rd(priv, desc + IPC_CH_RX_REAR);
	ch->to_apm.front = acpm_rd(priv, desc + IPC_CH_RX_FRONT);
	ch->to_apm.base = acpm_rd(priv, desc + IPC_CH_RX_BASE);
	ch->from_apm.rear = acpm_rd(priv, desc + IPC_CH_TX_REAR);
	ch->from_apm.front = acpm_rd(priv, desc + IPC_CH_TX_FRONT);
	ch->from_apm.base = acpm_rd(priv, desc + IPC_CH_TX_BASE);

	if (ch->id >= ACPM_MAX_CHANNELS || ch->len < 2 || ch->len > 64 ||
	    ch->elem < 8 || ch->elem > 64 || (ch->elem & 3))
		return -EINVAL;

	qsize = ch->len * ch->elem;
	if (!acpm_fits(priv, ch->to_apm.rear, 4) ||
	    !acpm_fits(priv, ch->to_apm.front, 4) ||
	    !acpm_fits(priv, ch->to_apm.base, qsize) ||
	    !acpm_fits(priv, ch->from_apm.rear, 4) ||
	    !acpm_fits(priv, ch->from_apm.front, 4) ||
	    !acpm_fits(priv, ch->from_apm.base, qsize))
		return -EINVAL;

	return 0;
}

static int acpm_parse(struct exynos_acpm_priv *priv)
{
	u32 table, n, i;

	if (!acpm_fits(priv, priv->initdata, INIT_SIZE))
		return -EINVAL;

	table = acpm_rd(priv, priv->initdata + INIT_IPC_CHANNELS);
	n = acpm_rd(priv, priv->initdata + INIT_IPC_AP_MAX);
	if (!n || n > ACPM_MAX_CHANNELS ||
	    n > acpm_rd(priv, priv->initdata + INIT_NUM_IPC_CHANNELS) ||
	    !acpm_fits(priv, table, n * IPC_CH_SIZE))
		return -ENODEV;

	/* A channel that does not check out only disables that channel */
	for (i = 0; i < n; i++)
		priv->chan[i].err = acpm_parse_chan(priv, table, i);
	priv->nchan = n;

	return 0;
}

static ulong acpm_entry(struct exynos_acpm_priv *priv, struct acpm_chan *ch,
			struct acpm_queue *q, u32 idx)
{
	return priv->sram + q->base + idx * ch->elem;
}

/* Index read from SRAM, refused if out of range */
static int acpm_index(struct exynos_acpm_priv *priv, struct acpm_chan *ch,
		      ulong where, u32 *idx)
{
	*idx = acpm_rd(priv, where);

	return *idx < ch->len ? 0 : -EIO;
}

/* Throw away answers nobody waits for (left over from earlier stages) */
static void acpm_drain(struct exynos_acpm_priv *priv, struct acpm_chan *ch)
{
	u32 front;

	if (ch->drained)
		return;
	ch->drained = true;

	if (acpm_index(priv, ch, ch->from_apm.front, &front))
		return;
	if (acpm_rd(priv, ch->from_apm.rear) != front) {
		writel(front, priv->sram + ch->from_apm.rear);
		writel(BIT(ch->id), priv->mbox + MBOX_INTCR1);
	}
}

/*
 * Take answers off the queue until the one with sequence number @seq turns
 * up; 0 and @cmd filled if it did. U-Boot is the only user of the queue,
 * so any other answer (one that came after its request timed out) is
 * thrown away rather than left to fill the queue.
 */
static int acpm_take_answer(struct exynos_acpm_priv *priv,
			    struct acpm_chan *ch, u8 seq,
			    u32 cmd[ACPM_CMD_WORDS])
{
	u32 rear, front, k;
	bool found = false, consumed = false;
	ulong ent;

	if (acpm_index(priv, ch, ch->from_apm.rear, &rear) ||
	    acpm_index(priv, ch, ch->from_apm.front, &front))
		return -EIO;

	while (rear != front && !found) {
		ent = acpm_entry(priv, ch, &ch->from_apm, rear);
		if (((readl(ent) >> ACPM_SEQ_SHIFT) & ACPM_SEQ_MASK) == seq) {
			for (k = 0; k < ACPM_CMD_WORDS && k * 4 < ch->elem; k++)
				cmd[k] = readl(ent + k * 4);
			found = true;
		}
		rear = (rear + 1) % ch->len;
		writel(rear, priv->sram + ch->from_apm.rear);
		consumed = true;
	}

	if (consumed && rear == acpm_rd(priv, ch->from_apm.front)) {
		writel(BIT(ch->id), priv->mbox + MBOX_INTCR1);
		/* Raise it again if an answer slipped in meanwhile */
		if (rear != acpm_rd(priv, ch->from_apm.front))
			writel(BIT(ch->id), priv->mbox + MBOX_INTGR1);
	}

	return found ? 0 : -EAGAIN;
}

int exynos_acpm_xfer(struct udevice *dev, unsigned int chan,
		     u32 cmd[ACPM_CMD_WORDS], bool response)
{
	struct exynos_acpm_priv *priv = dev_get_priv(dev);
	struct acpm_chan *ch;
	u32 front, rear, next, k;
	ulong ent, start;
	unsigned int tries;
	u8 seq;

	if (priv->state)
		return priv->state;
	if (chan >= priv->nchan)
		return -EINVAL;
	ch = &priv->chan[chan];
	if (ch->err)
		return ch->err;

	acpm_drain(priv, ch);

	if (acpm_index(priv, ch, ch->to_apm.front, &front) ||
	    acpm_index(priv, ch, ch->to_apm.rear, &rear))
		return -EIO;

	/* Wait for a free slot */
	next = (front + 1) % ch->len;
	start = timer_get_us();
	while (next == acpm_rd(priv, ch->to_apm.rear)) {
		if (timer_get_us() - start > ACPM_TIMEOUT_US)
			return -EBUSY;
		udelay(10);
	}

	if (++priv->seq > ACPM_SEQ_MASK)
		priv->seq = 1;
	seq = priv->seq;
	cmd[0] &= ~(ACPM_SEQ_MASK << ACPM_SEQ_SHIFT);
	cmd[0] |= seq << ACPM_SEQ_SHIFT;

	ent = acpm_entry(priv, ch, &ch->to_apm, front);
	for (k = 0; k * 4 < ch->elem; k++)
		writel(k < ACPM_CMD_WORDS ? cmd[k] : 0, ent + k * 4);
	writel(next, priv->sram + ch->to_apm.front);

	/* Ring the APM */
	writel(BIT(ch->id) << 16, priv->mbox + MBOX_INTGR0);

	if (!response)
		return 0;

	for (tries = 0; tries < ACPM_TRIES; tries++) {
		start = timer_get_us();
		do {
			if (!acpm_take_answer(priv, ch, seq, cmd))
				return 0;
			udelay(5);
		} while (timer_get_us() - start < ACPM_TIMEOUT_US);
	}

	return -ETIMEDOUT;
}

int exynos_acpm_pmic_rw(struct udevice *dev, unsigned int chan,
			unsigned int func, uint addr, u8 *val, u8 mask)
{
	u32 cmd[ACPM_CMD_WORDS] = { 0 };
	int ret;

	cmd[0] = addr & 0xfff;
	cmd[1] = func & 0xff;
	if (func == ACPM_MFD_WRITE || func == ACPM_MFD_UPDATE)
		cmd[1] |= *val << 8;
	if (func == ACPM_MFD_UPDATE)
		cmd[1] |= mask << 16;

	ret = exynos_acpm_xfer(dev, chan, cmd, true);
	if (ret)
		return ret;
	if (MFD_RETURN(cmd[1]))
		return -EIO;
	if (func == ACPM_MFD_READ)
		*val = MFD_DEST(cmd[1]);

	return 0;
}

int exynos_acpm_stop(struct udevice *dev)
{
	struct exynos_acpm_priv *priv = dev_get_priv(dev);
	u32 cmd[ACPM_CMD_WORDS] = { ACPM_PROTOCOL_STOP };

	return exynos_acpm_xfer(dev, priv->stop_chan, cmd, true);
}

void exynos_acpm_print_info(struct udevice *dev)
{
	struct exynos_acpm_priv *priv = dev_get_priv(dev);
	unsigned int i;

	/* Lines kept short: the phone's console is about 66 columns wide */
	printf("  ACPM: SRAM 0x%lx+0x%lx table +0x%lx: %s (%d)\n",
	       priv->sram, priv->sram_size, priv->initdata,
	       priv->state ? "bad" : "ok", priv->state);
	printf("  mailbox APM->AP status 0x%08x\n",
	       readl(priv->mbox + MBOX_INTSR1));

	if (priv->state) {
		/* Raw table words, to see what the firmware put there */
		if (!acpm_fits(priv, priv->initdata, INIT_SIZE))
			return;
		for (i = 0; i < 0x20; i += 4)
			printf("  +%02x %08x %08x %08x %08x\n", i * 4,
			       acpm_rd(priv, priv->initdata + i * 4),
			       acpm_rd(priv, priv->initdata + i * 4 + 4),
			       acpm_rd(priv, priv->initdata + i * 4 + 8),
			       acpm_rd(priv, priv->initdata + i * 4 + 12));
		return;
	}

	for (i = 0; i < priv->nchan; i++) {
		struct acpm_chan *ch = &priv->chan[i];

		if (ch->err) {
			printf("  ch%u id %u len %u elem %u: unused (%d)\n",
			       i, ch->id, ch->len, ch->elem, ch->err);
			continue;
		}
		printf("  ch%u id %u len %u elem %u, to %u/%u, from %u/%u\n",
		       i, ch->id, ch->len, ch->elem,
		       acpm_rd(priv, ch->to_apm.rear),
		       acpm_rd(priv, ch->to_apm.front),
		       acpm_rd(priv, ch->from_apm.rear),
		       acpm_rd(priv, ch->from_apm.front));
	}
}

int exynos_acpm_get(struct udevice **devp)
{
	struct exynos_acpm_priv *priv;
	int ret;

	ret = uclass_get_device_by_driver(UCLASS_MISC,
					  DM_DRIVER_GET(exynos_acpm), devp);
	if (ret)
		return ret;

	priv = dev_get_priv(*devp);

	return priv->state;
}

static int exynos_acpm_probe(struct udevice *dev)
{
	struct exynos_acpm_priv *priv = dev_get_priv(dev);
	fdt_size_t size;
	fdt_addr_t addr;

	addr = dev_read_addr_name(dev, "mailbox");
	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;
	priv->mbox = (void __iomem *)addr;

	addr = dev_read_addr_size_name(dev, "sram", &size);
	if (addr == FDT_ADDR_T_NONE || !size)
		return -EINVAL;
	priv->sram = addr;
	priv->sram_size = size;

	priv->initdata = dev_read_u32_default(dev, "samsung,initdata-base", 0);
	priv->stop_chan = dev_read_u32_default(dev, "samsung,stop-channel", 4);

	/*
	 * The device stays usable for the info command even when the table
	 * is not sane; every transfer then fails with this error.
	 */
	priv->state = acpm_parse(priv);
	if (priv->state)
		dev_dbg(dev, "ACPM table not usable (%d)\n", priv->state);

	return 0;
}

static const struct udevice_id exynos_acpm_ids[] = {
	{ .compatible = "samsung,exynos9610-acpm-ipc" },
	{ }
};

U_BOOT_DRIVER(exynos_acpm) = {
	.name		= "exynos_acpm",
	.id		= UCLASS_MISC,
	.of_match	= exynos_acpm_ids,
	.bind		= dm_scan_fdt_dev,
	.probe		= exynos_acpm_probe,
	.priv_auto	= sizeof(struct exynos_acpm_priv),
};
