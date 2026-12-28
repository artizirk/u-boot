// SPDX-License-Identifier: GPL-2.0+
/*
 * Minimal PL330 channel driver for the RK3128 DW MMC external DMA interface.
 *
 * U-Boot's generic DMA uclass API is synchronous, while the DW MMC external
 * DMA handshake requires the DMA channel to be armed before the MMC command
 * is issued (the controller only raises its peripheral request after the
 * command starts).  This small driver therefore exposes a start/wait/stop
 * interface used directly by the Rockchip DW MMC glue.
 */

#include <cpu_func.h>
#include <errno.h>
#include <asm/cache.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/string.h>
#include <malloc.h>
#include <time.h>
#include "rockchip_pl330.h"

#define PL330_FSM		0x030
#define PL330_FSC		0x034
#define PL330_INTEN		0x020
#define PL330_ES		0x024
#define PL330_INTCLR		0x02c
#define PL330_CS(n)		(0x100 + (n) * 0x8)

#define PL330_CR0		0xe00
#define PL330_CR0_PERIPH_REQ_SET	BIT(0)
#define PL330_CR0_BOOT_MAN_NS	BIT(2)
#define PL330_CR0_CHANS_SHIFT	4
#define PL330_CR0_CHANS_MASK	0x7
#define PL330_CR0_PERI_SHIFT	12
#define PL330_CR0_PERI_MASK	0x1f
#define PL330_CR0_EVENTS_SHIFT	17
#define PL330_CR0_EVENTS_MASK	0x1f
#define PL330_DBGSTATUS		0xd00
#define PL330_DBGSTATUS_BUSY	BIT(0)
#define PL330_DBGCMD		0xd04
#define PL330_DBGINST0		0xd08
#define PL330_DBGINST1		0xd0c
#define PL330_PERIPH_ID		0xfe0
#define PL330_PERIPH_ID_VAL	0x41330
#define PL330_PERIPH_ID_MASK	0xfffff

#define PL330_MAX_BURST		16
#define PL330_MAX_MCODE		4096

/* PL330 microcode opcodes and their encoded sizes in bytes. */
#define CMD_DMAEND		0x00
#define CMD_DMAKILL		0x01
#define CMD_DMALD		0x04
#define CMD_DMAST		0x08
#define CMD_DMALP		0x20
#define CMD_DMALDP		0x25
#define CMD_DMALPEND		0x28
#define CMD_DMASTP		0x29
#define CMD_DMAWFP		0x30
#define CMD_DMASEV		0x34
#define CMD_DMAGO		0xa0
#define CMD_DMAMOV		0xbc

#define SZ_DMAEND		1
#define SZ_DMALD		1
#define SZ_DMAST		1
#define SZ_DMALP		2
#define SZ_DMALDP		2
#define SZ_DMALPEND		2
#define SZ_DMASTP		2
#define SZ_DMAWFP		2
#define SZ_DMASEV		2
#define SZ_DMAMOV		6

#define SAR			0
#define CCR			1
#define DAR			2

#define CC_SRCINC		BIT(0)
#define CC_DSTINC		BIT(14)
#define CC_SRCNS		BIT(9)
#define CC_DSTNS		BIT(23)
#define CC_SRCBRSTLEN_SHFT	4
#define CC_DSTBRSTLEN_SHFT	18
#define CC_SRCBRSTSIZE_SHFT	1
#define CC_DSTBRSTSIZE_SHFT	15
#define CC_SRCBRSTLEN_MASK	(0xf << CC_SRCBRSTLEN_SHFT)
#define CC_DSTBRSTLEN_MASK	(0xf << CC_DSTBRSTLEN_SHFT)

/* The G90/RK3128 PL330 has a 64-bit bus and 4-byte (32-bit) MMC bursts. */
#define PL330_BURST_SIZE_LOG2	2
#define PL330_BURST_BYTES	(1 << PL330_BURST_SIZE_LOG2)


struct pl330_emit {
	u8 *buf;
	int off;
	bool overflow;
	bool write;
	u8 periph;
};

static bool emit_room(struct pl330_emit *e, size_t len)
{
	if (e->overflow)
		return false;
	if (e->off < 0 || (size_t)e->off + len > PL330_MAX_MCODE) {
		e->overflow = true;
		return false;
	}
	return true;
}

static void emit_mov(struct pl330_emit *e, u8 dst, u32 val)
{
	u8 *p;

	if (!emit_room(e, SZ_DMAMOV))
		return;

	p = &e->buf[e->off];
	p[0] = CMD_DMAMOV;
	p[1] = dst;
	p[2] = val;
	p[3] = val >> 8;
	p[4] = val >> 16;
	p[5] = val >> 24;
	e->off += SZ_DMAMOV;
}

static void emit_sev(struct pl330_emit *e, u8 ev)
{
	u8 *p;

	if (!emit_room(e, SZ_DMASEV))
		return;

	p = &e->buf[e->off];
	p[0] = CMD_DMASEV;
	p[1] = (ev & 0x1f) << 3;
	e->off += SZ_DMASEV;
}

static void emit_end(struct pl330_emit *e)
{
	if (!emit_room(e, SZ_DMAEND))
		return;
	e->buf[e->off++] = CMD_DMAEND;
}

static void emit_lp(struct pl330_emit *e, unsigned int loop, unsigned int cnt)
{
	u8 *p;

	if (!emit_room(e, SZ_DMALP))
		return;

	p = &e->buf[e->off];
	p[0] = CMD_DMALP | (loop ? BIT(1) : 0);
	p[1] = (cnt - 1) & 0xff;
	e->off += SZ_DMALP;
}

static void emit_lpend(struct pl330_emit *e, unsigned int loop, u8 bjump)
{
	u8 *p;

	if (!emit_room(e, SZ_DMALPEND))
		return;

	p = &e->buf[e->off];
	p[0] = CMD_DMALPEND | (loop ? BIT(2) : 0) | BIT(4);
	p[1] = bjump;
	e->off += SZ_DMALPEND;
}

static void emit_burst(struct pl330_emit *e)
{
	u8 *p;

	if (!emit_room(e, SZ_DMAWFP + SZ_DMALD + SZ_DMALDP))
		return;

	p = &e->buf[e->off];
	/* DMAWFP BURST: quirk arm,pl330-periph-burst is present on RK3128. */
	p[0] = CMD_DMAWFP | BIT(1);
	p[1] = (e->periph & 0x1f) << 3;
	e->off += SZ_DMAWFP;

	p = &e->buf[e->off];
	if (e->write) {
		p[0] = CMD_DMALD | BIT(1) | BIT(0);
		e->off += SZ_DMALD;
		p = &e->buf[e->off];
		p[0] = CMD_DMASTP | BIT(1);
		p[1] = (e->periph & 0x1f) << 3;
		e->off += SZ_DMASTP;
	} else {
		p[0] = CMD_DMALDP | BIT(1);
		p[1] = (e->periph & 0x1f) << 3;
		e->off += SZ_DMALDP;
		e->buf[e->off++] = CMD_DMAST | BIT(1) | BIT(0);
	}
}

static u32 pl330_make_ccr(const struct rockchip_pl330 *p, bool write,
			  u32 burst_len)
{
	u32 ccr = 0;

	if (write)
		ccr |= CC_SRCINC;	/* memory -> FIFO */
	else
		ccr |= CC_DSTINC;	/* FIFO -> memory */

	ccr |= ((burst_len - 1) & 0xf) << CC_SRCBRSTLEN_SHFT;
	ccr |= ((burst_len - 1) & 0xf) << CC_DSTBRSTLEN_SHFT;
	ccr |= PL330_BURST_SIZE_LOG2 << CC_SRCBRSTSIZE_SHFT;
	ccr |= PL330_BURST_SIZE_LOG2 << CC_DSTBRSTSIZE_SHFT;
	if (p->nonsecure)
		ccr |= CC_SRCNS | CC_DSTNS;
	return ccr;
}

/* Emit one loop covering up to 256*256 bursts (matching Linux pl330 _loop). */
static void emit_loop(struct pl330_emit *e, unsigned long *bursts)
{
	unsigned long lcnt0 = 0, lcnt1, cyc;
	unsigned int cycmax;
	unsigned int ljmp0 = 0, ljmp1, i;
	unsigned int szbrst = SZ_DMAWFP + SZ_DMALD + SZ_DMASTP;

	if (*bursts == 1) {
		emit_burst(e);
		return;
	}

	if (*bursts >= 256 * 256) {
		lcnt1 = 256;
		lcnt0 = 256;
		cyc = *bursts / lcnt1 / lcnt0;
	} else if (*bursts > 256) {
		lcnt1 = 256;
		lcnt0 = *bursts / lcnt1;
		cyc = 1;
	} else {
		lcnt1 = *bursts;
		cyc = 1;
	}

	if (lcnt0)
		cycmax = (255 - 2 * (SZ_DMALP + SZ_DMALPEND)) / szbrst;
	else
		cycmax = (255 - (SZ_DMALP + SZ_DMALPEND)) / szbrst;
	if (cyc > cycmax)
		cyc = cycmax;
	if (!cyc)
		cyc = 1;

	if (lcnt0) {
		emit_lp(e, 0, lcnt0);
		ljmp0 = e->off;
	}
	emit_lp(e, 1, lcnt1);
	ljmp1 = e->off;
	for (i = 0; i < cyc; i++)
		emit_burst(e);
	emit_lpend(e, 1, e->off - ljmp1);
	if (lcnt0)
		emit_lpend(e, 0, e->off - ljmp0);

	*bursts = lcnt1 * cyc;
	if (lcnt0)
		*bursts *= lcnt0;
}

static int pl330_build_mcode(struct rockchip_pl330 *p, ulong mem_addr,
			     ulong fifo_addr, size_t len, bool write,
			     int *mcode_len)
{
	struct pl330_emit e = {
		.buf = p->mcode,
		.off = 0,
		.overflow = false,
		.write = write,
		.periph = p->periph,
	};
	unsigned long bursts;
	unsigned int dregs;
	u32 ccr, dregs_ccr;
	ulong src, dst;

	if (!len || (len & (PL330_BURST_BYTES - 1)))
		return -EINVAL;
	if (!p->mcode)
		return -ENOMEM;
	if (!p->burst_len || p->burst_len > PL330_MAX_BURST)
		return -EINVAL;

	src = write ? mem_addr : fifo_addr;
	dst = write ? fifo_addr : mem_addr;
	ccr = pl330_make_ccr(p, write, p->burst_len);

	emit_mov(&e, CCR, ccr);
	emit_mov(&e, SAR, (u32)src);
	emit_mov(&e, DAR, (u32)dst);

	bursts = len / (PL330_BURST_BYTES * p->burst_len);
	dregs = (len % (PL330_BURST_BYTES * p->burst_len)) /
		PL330_BURST_BYTES;
	while (bursts && !e.overflow) {
		unsigned long c = bursts;

		emit_loop(&e, &c);
		bursts -= c;
	}

	if (dregs && !e.overflow) {
		dregs_ccr = ccr &
			~(CC_SRCBRSTLEN_MASK | CC_DSTBRSTLEN_MASK);
		dregs_ccr |= ((dregs - 1) & 0xf) << CC_SRCBRSTLEN_SHFT;
		dregs_ccr |= ((dregs - 1) & 0xf) << CC_DSTBRSTLEN_SHFT;
		emit_mov(&e, CCR, dregs_ccr);
		emit_burst(&e);
	}

	emit_sev(&e, p->event);
	emit_end(&e);

	if (e.overflow || e.off > PL330_MAX_MCODE)
		return -ENOSPC;
	*mcode_len = e.off;
	return 0;
}

static int pl330_wait_dbg_idle(void __iomem *base)
{
	ulong start = get_timer(0);

	while (readl(base + PL330_DBGSTATUS) & PL330_DBGSTATUS_BUSY) {
		if (get_timer(start) > 10)
			return -ETIMEDOUT;
	}
	return 0;
}

static int pl330_exec_insn(struct rockchip_pl330 *p, const u8 *insn,
			   bool as_manager)
{
	void __iomem *base = p->base;
	u32 val;

	if (pl330_wait_dbg_idle(base))
		return -ETIMEDOUT;

	val = ((u32)insn[0] << 16) | ((u32)insn[1] << 24);
	if (!as_manager) {
		val |= BIT(0);
		val |= (p->channel & 0x7) << 8;
	}
	writel(val, base + PL330_DBGINST0);
	writel((u32)insn[2] | ((u32)insn[3] << 8) |
	       ((u32)insn[4] << 16) | ((u32)insn[5] << 24),
	       base + PL330_DBGINST1);
	writel(0, base + PL330_DBGCMD);
	return 0;
}

static void pl330_clear_event(struct rockchip_pl330 *p)
{
	void __iomem *base = p->base;
	u32 bit = BIT(p->event);
	u32 inten = readl(base + PL330_INTEN);

	/*
	 * INTCLR writes for an event are ignored while its INTEN bit is
	 * clear, so enable it briefly while acknowledging the event.
	 */
	writel(inten | bit, base + PL330_INTEN);
	writel(bit, base + PL330_INTCLR);
	writel(inten & ~bit, base + PL330_INTEN);
}

int rockchip_pl330_init(struct rockchip_pl330 *p, void *base, u32 periph,
			u32 burst_len)
{
	void __iomem *regs = (void __iomem *)base;
	u32 periph_id, cr0, num_chan, num_peri, num_events;
	int ret;

	memset(p, 0, sizeof(*p));
	if (!regs)
		return -ENODEV;

	/* ARM PrimeCell PeriphID is four byte registers at 4-byte spacing. */
	periph_id = readb(regs + PL330_PERIPH_ID) |
		    (readb(regs + PL330_PERIPH_ID + 4) << 8) |
		    (readb(regs + PL330_PERIPH_ID + 8) << 16) |
		    (readb(regs + PL330_PERIPH_ID + 12) << 24);
	if ((periph_id & PL330_PERIPH_ID_MASK) != PL330_PERIPH_ID_VAL)
		return -ENODEV;

	cr0 = readl(regs + PL330_CR0);
	if (!(cr0 & PL330_CR0_PERIPH_REQ_SET))
		return -ENODEV;

	num_chan = ((cr0 >> PL330_CR0_CHANS_SHIFT) &
		    PL330_CR0_CHANS_MASK) + 1;
	num_peri = ((cr0 >> PL330_CR0_PERI_SHIFT) &
		    PL330_CR0_PERI_MASK) + 1;
	num_events = ((cr0 >> PL330_CR0_EVENTS_SHIFT) &
		      PL330_CR0_EVENTS_MASK) + 1;
	if (periph >= num_peri)
		return -EINVAL;

	if (burst_len < 1)
		burst_len = 1;
	if (burst_len > PL330_MAX_BURST)
		burst_len = PL330_MAX_BURST;

	p->base = base;
	p->periph = periph;
	p->channel = periph % num_chan;
	p->event = p->channel % num_events;
	p->burst_len = burst_len;
	p->nonsecure = !!(cr0 & PL330_CR0_BOOT_MAN_NS);
	p->mcode = memalign(ARCH_DMA_MINALIGN, PL330_MAX_MCODE);
	if (!p->mcode) {
		p->base = NULL;
		return -ENOMEM;
	}

	pl330_clear_event(p);
	if (readl(regs + PL330_CS(p->channel)) & 0xf) {
		ret = rockchip_pl330_stop(p);
		if (ret) {
			free(p->mcode);
			p->mcode = NULL;
			return ret;
		}
	}

	return 0;
}

int rockchip_pl330_start(struct rockchip_pl330 *p, ulong mem_addr,
			 ulong fifo_addr, size_t len, bool write)
{
	void __iomem *base = p->base;
	phys_addr_t mcode_phys;
	u64 mem_end;
	u8 go[6] = { 0 };
	int mcode_len, ret;
	u32 off;

	if (!base || !p->mcode)
		return -ENODEV;
	if ((readl(base + PL330_CS(p->channel)) & 0xf) != 0)
		return -EBUSY;

	mcode_phys = virt_to_phys(p->mcode);
	mem_end = (u64)mem_addr + len;
	if (!len || mem_end - 1 > 0xffffffffULL ||
	    (u64)fifo_addr > 0xffffffffULL ||
	    (u64)mcode_phys > 0xffffffffULL)
		return -ERANGE;

	ret = pl330_build_mcode(p, mem_addr, fifo_addr, len, write, &mcode_len);
	if (ret)
		return ret;

	off = (mcode_len + ARCH_DMA_MINALIGN - 1) & ~(ARCH_DMA_MINALIGN - 1);
	flush_dcache_range((ulong)p->mcode, (ulong)p->mcode + off);

	/* Enable the event before clearing a possibly latched one. */
	writel(readl(base + PL330_INTEN) | BIT(p->event), base + PL330_INTEN);
	writel(BIT(p->event), base + PL330_INTCLR);

	go[0] = CMD_DMAGO | (p->nonsecure ? BIT(1) : 0);
	go[1] = p->channel & 0x7;
	go[2] = (u32)mcode_phys;
	go[3] = (u32)mcode_phys >> 8;
	go[4] = (u32)mcode_phys >> 16;
	go[5] = (u32)mcode_phys >> 24;

	ret = pl330_exec_insn(p, go, true);
	if (ret) {
		pl330_clear_event(p);
		return ret;
	}
	return 0;
}

int rockchip_pl330_wait(struct rockchip_pl330 *p, ulong timeout_ms)
{
	void __iomem *base = p->base;
	u32 bit = BIT(p->event);
	ulong start, done;
	u32 state;

	if (!base)
		return -ENODEV;
	if (timeout_ms < 100)
		timeout_ms = 100;

	start = get_timer(0);
	for (;;) {
		if (readl(base + PL330_ES) & bit)
			break;

		state = readl(base + PL330_CS(p->channel)) & 0xf;
		if (state == 0xe || state == 0xf ||
		    (readl(base + PL330_FSM) & 1) ||
		    (readl(base + PL330_FSC) & BIT(p->channel))) {
			rockchip_pl330_stop(p);
			return -EIO;
		}
		if (get_timer(start) > timeout_ms) {
			rockchip_pl330_stop(p);
			return -ETIMEDOUT;
		}
		udelay(1);
	}

	writel(bit, base + PL330_INTCLR);
	writel(readl(base + PL330_INTEN) & ~bit, base + PL330_INTEN);

	/* Wait for the channel to retire after DMAEND before mcode is reused. */
	done = get_timer(0);
	for (;;) {
		state = readl(base + PL330_CS(p->channel)) & 0xf;
		if (!state)
			break;
		if (state == 0xe || state == 0xf) {
			rockchip_pl330_stop(p);
			return -EIO;
		}
		if (get_timer(done) > 100) {
			rockchip_pl330_stop(p);
			return -ETIMEDOUT;
		}
		udelay(1);
	}
	return 0;
}

int rockchip_pl330_stop(struct rockchip_pl330 *p)
{
	void __iomem *base = p->base;
	const u8 kill[6] = { CMD_DMAKILL, 0, 0, 0, 0, 0 };
	u32 state;
	ulong start;
	int ret = 0;

	if (!base)
		return -ENODEV;

	if (readl(base + PL330_FSM) & 1) {
		if (pl330_exec_insn(p, kill, true))
			ret = -EIO;
		start = get_timer(0);
		while (readl(base + PL330_FSM) & 1) {
			if (get_timer(start) > 100) {
				ret = -EBUSY;
				break;
			}
			udelay(1);
		}
	}

	/* FAULT_COMPLETING must leave that state before DMAKILL is injected. */
	start = get_timer(0);
	while ((readl(base + PL330_CS(p->channel)) & 0xf) == 0xe) {
		if (get_timer(start) > 100) {
			ret = -EBUSY;
			break;
		}
		udelay(1);
	}

	state = readl(base + PL330_CS(p->channel)) & 0xf;
	/*
	 * States 8 (killing) and 9 (completing) finish on their own; do not
	 * inject another debug instruction into those states.
	 */
	if (state != 0 && state != 8 && state != 9) {
		if (pl330_exec_insn(p, kill, false) && !ret)
			ret = -EIO;
	}

	start = get_timer(0);
	while (readl(base + PL330_CS(p->channel)) & 0xf) {
		if (get_timer(start) > 100) {
			ret = -EBUSY;
			break;
		}
		udelay(1);
	}
	pl330_clear_event(p);
	if (ret) {
		/* Do not let a wedged channel touch the shared controller again. */
		p->base = NULL;
	}
	return ret;
}
