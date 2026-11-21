/*-
 * Copyright (c) 2017-2018 Ruslan Bukin <br@bsdpad.com>
 * All rights reserved.
 *
 * This software was developed by SRI International and the University of
 * Cambridge Computer Laboratory under DARPA/AFRL contract FA8750-10-C-0237
 * ("CTSRD"), as part of the DARPA CRASH research programme.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/* ARM PrimeCell DMA Controller (PL330) driver. */

#include <sys/cdefs.h>
#include "opt_platform.h"
#include <sys/param.h>
#include <sys/endian.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/kthread.h>
#include <sys/sglist.h>
#include <sys/module.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/resource.h>
#include <sys/rman.h>

#include <vm/vm.h>
#include <vm/vm_extern.h>
#include <vm/vm_kern.h>
#include <vm/pmap.h>

#include <machine/bus.h>

#ifdef FDT
#include <dev/fdt/fdt_common.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>
#endif

#include <dev/xdma/xdma.h>
#include <dev/xdma/controller/pl330.h>

#include "xdma_if.h"

#define PL330_DEBUG
#undef PL330_DEBUG

#ifdef PL330_DEBUG
#define dprintf(fmt, ...)  printf(fmt, ##__VA_ARGS__)
#else
#define dprintf(fmt, ...)
#endif

#define	READ4(_sc, _reg)	\
	bus_read_4(_sc->res[0], _reg)
#define	WRITE4(_sc, _reg, _val)	\
	bus_write_4(_sc->res[0], _reg, _val)

#define	PL330_DBG_TIMEOUT_US	100
#define	PL330_STOP_TIMEOUT_US	100
#define	PL330_FSC		0x34
#define	PL330_DBG_BUSY		(1u << 0)
#define	PL330_DSR_NS		(1u << 9)
#define	PL330_CCR_NS		((1u << 9) | (1u << 23))
#define	PL330_LPEND_ALWAYS	0
#define	PL330_LPEND_BURST	3
#define	PL330_NCHANNELS	32
#define	PL330_PROGRAM_SIZE	(PAGE_SIZE * 8)
#define	PL330_LOOP_CHUNK	128
#define	PL330_LOOP_MAX		256
/* Three MOVs and transfer loops; WMB, SEV and END add four bytes. */
#define	PL330_SEGMENT_BYTES	40
#define	PL330_MAXLOAD	((PL330_PROGRAM_SIZE - 4) / PL330_SEGMENT_BYTES)

struct pl330_channel {
	struct pl330_softc	*sc;
	xdma_channel_t		*xchan;
	int			used;
	int			index;
	uint8_t			*ibuf;
	bus_addr_t		ibuf_phys;
	uint32_t		enqueued;
	uint32_t		capacity;
};

struct pl330_fdt_data {
	uint32_t periph_id;
};

struct pl330_softc {
	device_t		dev;
	struct mtx		reg_lock;
	bool			periph_handshake;
	uint32_t		active;	/* Protected by reg_lock. */
	struct resource		*res[PL330_NCHANNELS + 1];
	void			*ih[PL330_NCHANNELS];
	struct pl330_channel	channels[PL330_NCHANNELS];
};

static struct resource_spec pl330_spec[] = {
	{ SYS_RES_MEMORY,	0,	RF_ACTIVE },
	{ SYS_RES_IRQ,		0,	RF_ACTIVE },
	{ SYS_RES_IRQ,		1,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		2,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		3,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		4,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		5,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		6,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		7,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		8,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		9,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		10,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		11,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		12,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		13,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		14,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		15,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		16,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		17,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		18,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		19,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		20,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		21,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		22,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		23,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		24,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		25,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		26,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		27,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		28,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		29,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		30,	RF_ACTIVE | RF_OPTIONAL },
	{ SYS_RES_IRQ,		31,	RF_ACTIVE | RF_OPTIONAL },
	{ -1, 0 }
};

#define	HWTYPE_NONE	0
#define	HWTYPE_STD	1

static struct ofw_compat_data compat_data[] = {
	{ "arm,pl330",		HWTYPE_STD },
	{ NULL,			HWTYPE_NONE },
};

static void
pl330_intr(void *arg)
{
	xdma_transfer_status_t status;
	struct xdma_transfer_status st;
	struct pl330_channel *chan;
	struct xdma_channel *xchan;
	struct pl330_softc *sc;
	uint32_t pending;
	int i;
	int c;

	sc = arg;

	mtx_lock(&sc->reg_lock);
	pending = READ4(sc, INTMIS);

	dprintf("%s: 0x%x, LC0 %x, SAR %x DAR %x\n",
	    __func__, pending, READ4(sc, LC0(0)),
	    READ4(sc, SAR(0)), READ4(sc, DAR(0)));

	WRITE4(sc, INTCLR, pending);
	pending &= sc->active;
	sc->active &= ~pending;
	mtx_unlock(&sc->reg_lock);

	for (c = 0; c < PL330_NCHANNELS; c++) {
		if ((pending & (1u << c)) == 0) {
			continue;
		}
		chan = &sc->channels[c];
		xchan = chan->xchan;
		if (xchan == NULL)
			continue;
		XCHAN_LOCK(xchan);
		if (chan->enqueued == 0) {
			XCHAN_UNLOCK(xchan);
			continue;
		}
		st.error = 0;
		st.transferred = 0;
		status.error = 0;
		status.transferred = 0;
		for (i = 0; i < chan->enqueued; i++) {
			st.transferred += xchan->sg[i].len;
			xchan_seg_done(xchan, &st);
			if (xchan->sg[i].last) {
				status.transferred += st.transferred;
				st.transferred = 0;
			}
		}
		chan->enqueued = 0;
		chan->capacity = PL330_MAXLOAD;
		XCHAN_UNLOCK(xchan);

		xdma_callback(xchan, &status);
	}
}

static uint32_t
emit_mov(uint8_t *buf, uint32_t reg, uint32_t val)
{

	buf[0] = DMAMOV;
	buf[1] = reg;
	buf[2] = val;
	buf[3] = val >> 8;
	buf[4] = val >> 16;
	buf[5] = val >> 24;

	return (6);
}

static uint32_t
emit_lp(uint8_t *buf, uint8_t idx, uint32_t iter)
{

	if (idx > 1)
		return (0); /* We have two loops only. */

	buf[0] = DMALP;
	buf[0] |= (idx << 1);
	buf[1] = (iter - 1) & 0xff;

	return (2);
}

static uint32_t
emit_lpend(uint8_t *buf, uint8_t idx,
    uint8_t condition, uint8_t jump_addr_relative)
{

	buf[0] = DMALPEND;
	buf[0] |= DMALPEND_NF;
	buf[0] |= (idx << 2);
	buf[0] |= condition;
	buf[1] = jump_addr_relative;

	return (2);
}

static uint32_t
emit_ld(uint8_t *buf, uint8_t burst)
{

	buf[0] = DMALD;
	if (burst)
		buf[0] |= (1 << 1) | (1 << 0);
	else
		buf[0] |= (0 << 1) | (1 << 0);

	return (1);
}

static uint32_t
emit_st(uint8_t *buf, uint8_t burst)
{

	buf[0] = DMAST;
	if (burst)
		buf[0] |= (1 << 1) | (1 << 0);
	else
		buf[0] |= (0 << 1) | (1 << 0);

	return (1);
}

static uint32_t
emit_end(uint8_t *buf)
{

	buf[0] = DMAEND;

	return (1);
}

static uint32_t
emit_sev(uint8_t *buf, uint32_t ev)
{

	buf[0] = DMASEV;
	buf[1] = (ev << 3);

	return (2);
}

static uint32_t
emit_wfp(uint8_t *buf, uint32_t p_id)
{

	buf[0] = DMAWFP;
	buf[0] |= (1 << 0);
	buf[1] = (p_id << 3);

	return (2);
}

static uint32_t
pl330_emit_peripheral_burst(uint8_t *buf, uint32_t request, bool rx)
{
	/* Wait for a burst and acknowledge it on the peripheral access. */
	buf[0] = DMAWFP | (1 << 1);
	buf[1] = request << 3;
	if (rx) {
		buf[2] = DMALDP | (1 << 1);
		buf[3] = request << 3;
		buf[4] = DMAST;
	} else {
		buf[2] = DMALD;
		buf[3] = DMASTP | (1 << 1);
		buf[4] = request << 3;
	}
	return (5);
}

static uint32_t
emit_go(uint8_t *buf, uint32_t chan_id,
    uint32_t addr, uint8_t non_secure)
{

	buf[0] = DMAGO;
	buf[0] |= (non_secure << 1);

	buf[1] = chan_id;
	buf[2] = addr;
	buf[3] = addr >> 8;
	buf[4] = addr >> 16;
	buf[5] = addr >> 24;

	return (6);
}

static int
pl330_probe(device_t dev)
{
	int hwtype;

	if (!ofw_bus_status_okay(dev))
		return (ENXIO);

	hwtype = ofw_bus_search_compatible(dev, compat_data)->ocd_data;
	if (hwtype == HWTYPE_NONE)
		return (ENXIO);

	device_set_desc(dev, "ARM PrimeCell DMA Controller (PL330)");

	return (BUS_PROBE_DEFAULT);
}

static int
pl330_attach(device_t dev)
{
	struct pl330_softc *sc;
	phandle_t xref, node;
	int err;
	int i;

	sc = device_get_softc(dev);
	sc->dev = dev;

	if (bus_alloc_resources(dev, pl330_spec, sc->res)) {
		device_printf(dev, "could not allocate resources for device\n");
		return (ENXIO);
	}

	mtx_init(&sc->reg_lock, "pl330 registers", NULL, MTX_DEF);
	/* Setup interrupt handler */
	for (i = 0; i < PL330_NCHANNELS; i++) {
		if (sc->res[i + 1] == NULL)
			break;
		err = bus_setup_intr(dev, sc->res[i + 1], INTR_TYPE_MISC | INTR_MPSAFE,
		    NULL, pl330_intr, sc, &sc->ih[i]);
		if (err) {
			device_printf(dev, "Cannot set up interrupt %d: %d\n",
			    i, err);
			while (i > 0) {
				i--;
				bus_teardown_intr(dev, sc->res[i + 1], sc->ih[i]);
			}
			mtx_destroy(&sc->reg_lock);
			bus_release_resources(dev, pl330_spec, sc->res);
			return (err);
		}
	}

	node = ofw_bus_get_node(dev);
	xref = OF_xref_from_node(node);
	sc->periph_handshake = OF_hasprop(node, "freebsd,periph-handshake");
	OF_device_register_xref(xref, dev);

	return (0);
}

static int
pl330_detach(device_t dev)
{
	/* Channel users and interrupt handlers remain registered. */
	return (EBUSY);
}

static int
pl330_channel_alloc(device_t dev, struct xdma_channel *xchan)
{
	struct pl330_channel *chan;
	struct pl330_softc *sc;
	int i;

	sc = device_get_softc(dev);

	for (i = 0; i < PL330_NCHANNELS; i++) {
		chan = &sc->channels[i];
		if (chan->used == 0) {
			if (chan->ibuf == NULL) {
				chan->ibuf = (void *)kmem_alloc_contig(
				    PL330_PROGRAM_SIZE, M_ZERO, 0, UINT32_MAX,
				    PAGE_SIZE, 0, VM_MEMATTR_UNCACHEABLE);
				if (chan->ibuf == NULL)
					return (ENOMEM);
				chan->ibuf_phys = vtophys(chan->ibuf);
			}
			chan->xchan = xchan;
			xchan->chan = (void *)chan;
			xchan->caps |= XCHAN_CAP_BUSDMA;
			chan->index = i;
			chan->sc = sc;
			chan->used = 1;

			return (0);
		}
	}

	return (-1);
}

static int
pl330_channel_free(device_t dev, struct xdma_channel *xchan)
{
	struct pl330_channel *chan;

	chan = (struct pl330_channel *)xchan->chan;
	chan->used = 0;

	return (0);
}

static int
pl330_channel_capacity(device_t dev, xdma_channel_t *xchan,
    uint32_t *capacity)
{
	struct pl330_channel *chan;

	chan = (struct pl330_channel *)xchan->chan;

	*capacity = chan->capacity;

	return (0);
}

static int
pl330_ccr_port_width(struct xdma_sglist *sg, uint32_t *addr)
{
	uint32_t reg;

	reg = 0;

	switch (sg->src_width) {
	case 1:
		reg |= CCR_SRC_BURST_SIZE_1;
		break;
	case 2:
		reg |= CCR_SRC_BURST_SIZE_2;
		break;
	case 4:
		reg |= CCR_SRC_BURST_SIZE_4;
		break;
	default:
		return (-1);
	}

	switch (sg->dst_width) {
	case 1:
		reg |= CCR_DST_BURST_SIZE_1;
		break;
	case 2:
		reg |= CCR_DST_BURST_SIZE_2;
		break;
	case 4:
		reg |= CCR_DST_BURST_SIZE_4;
		break;
	default:
		return (-1);
	}

	*addr |= reg;

	return (0);
}

static int
pl330_debug_wait(struct pl330_softc *sc)
{
	mtx_assert(&sc->reg_lock, MA_OWNED);
	for (u_int i = 0; i < PL330_DBG_TIMEOUT_US; i++) {
		if ((READ4(sc, DBGSTATUS) & PL330_DBG_BUSY) == 0)
			return (0);
		DELAY(1);
	}
	return (ETIMEDOUT);
}

static int
pl330_check_segment(const struct xdma_sglist *sg)
{
	bus_addr_t memory;
	size_t count;
	u_int width;

	width = sg->src_width;
	if ((width != 1 && width != 2 && width != 4) ||
	    width != sg->dst_width || sg->len == 0 || sg->len % width != 0 ||
	    sg->src_addr % width != 0 || sg->dst_addr % width != 0)
		return (EINVAL);
	if (sg->direction != XDMA_MEM_TO_DEV && sg->direction != XDMA_DEV_TO_MEM)
		return (EOPNOTSUPP);
	if (sg->src_addr > UINT32_MAX || sg->dst_addr > UINT32_MAX)
		return (EFBIG);
	memory = sg->direction == XDMA_MEM_TO_DEV ? sg->src_addr : sg->dst_addr;
	if (sg->len - 1 > UINT32_MAX - memory)
		return (EFBIG);

	count = sg->len / width;
	if (count > PL330_LOOP_CHUNK * PL330_LOOP_MAX)
		return (EFBIG);
	return (0);
}

static uint32_t
pl330_emit_transfers(uint8_t *buf, uint32_t count, uint32_t request,
    bool handshake, bool rx)
{
	uint32_t chunk_start, loop_start, off, remainder;

	off = 0;
	remainder = count;
	if (count > PL330_LOOP_CHUNK) {
		off += emit_lp(buf + off, 0, count / PL330_LOOP_CHUNK);
		chunk_start = off;
		off += emit_lp(buf + off, 1, PL330_LOOP_CHUNK);
		loop_start = off;
		if (handshake)
			off += pl330_emit_peripheral_burst(buf + off, request, rx);
		else {
			off += emit_wfp(buf + off, request);
			off += emit_ld(buf + off, 1);
			off += emit_st(buf + off, 1);
		}
		off += emit_lpend(buf + off, 1,
		    handshake ? PL330_LPEND_ALWAYS : PL330_LPEND_BURST, off - loop_start);
		off += emit_lpend(buf + off, 0,
		    handshake ? PL330_LPEND_ALWAYS : PL330_LPEND_BURST, off - chunk_start);
		remainder = count % PL330_LOOP_CHUNK;
	}
	if (remainder != 0) {
		off += emit_lp(buf + off, 0, remainder);
		loop_start = off;
		if (handshake)
			off += pl330_emit_peripheral_burst(buf + off, request, rx);
		else {
			off += emit_wfp(buf + off, request);
			off += emit_ld(buf + off, 1);
			off += emit_st(buf + off, 1);
		}
		off += emit_lpend(buf + off, 0,
		    handshake ? PL330_LPEND_ALWAYS : PL330_LPEND_BURST, off - loop_start);
	}
	return (off);
}

static int
pl330_channel_submit_sg(device_t dev, struct xdma_channel *xchan,
    struct xdma_sglist *sg, uint32_t sg_n)
{
	struct xdma_transfer_status status;
	struct pl330_fdt_data *data;
	xdma_controller_t *xdma;
	struct pl330_channel *chan;
	struct pl330_softc *sc;
	uint32_t src_addr_lo;
	uint32_t dst_addr_lo;
	uint32_t len;
	uint32_t reg;
	uint32_t offs;
	uint8_t *ibuf;
	uint8_t dbuf[6];
	bool nonsecure;
	int err;
	uint32_t i;

	sc = device_get_softc(dev);

	xdma = xchan->xdma;
	data = (struct pl330_fdt_data *)xdma->data;

	chan = (struct pl330_channel *)xchan->chan;
	ibuf = chan->ibuf;

	dprintf("%s: chan->index %d\n", __func__, chan->index);

	if (sc->periph_handshake && data->periph_id > 31) {
		err = EINVAL;
		goto reject;
	}
	if (sg_n > PL330_MAXLOAD) {
		err = EFBIG;
		goto reject;
	}
	offs = 0;
	nonsecure = sc->periph_handshake && (READ4(sc, DSR) & PL330_DSR_NS) != 0;

	for (i = 0; i < sg_n; i++) {
		err = pl330_check_segment(&sg[i]);
		if (err != 0)
			goto reject;
		if (sg[i].direction == XDMA_DEV_TO_MEM)
			reg = CCR_DST_INC;
		else {
			reg = CCR_SRC_INC;
			reg |= (CCR_DST_PROT_PRIV);
		}

		if (nonsecure)
			reg |= PL330_CCR_NS;

		err = pl330_ccr_port_width(&sg[i], &reg);
		if (err != 0)
			goto reject;

		offs += emit_mov(&chan->ibuf[offs], R_CCR, reg);

		src_addr_lo = (uint32_t)sg[i].src_addr;
		dst_addr_lo = (uint32_t)sg[i].dst_addr;
		len = (uint32_t)sg[i].len;

		dprintf("%s: src %x dst %x len %d periph_id %d\n", __func__,
		    src_addr_lo, dst_addr_lo, len, data->periph_id);

		offs += emit_mov(&ibuf[offs], R_SAR, src_addr_lo);
		offs += emit_mov(&ibuf[offs], R_DAR, dst_addr_lo);

		offs += pl330_emit_transfers(ibuf + offs, len / sg[i].src_width,
		    data->periph_id, sc->periph_handshake,
		    sg[i].direction == XDMA_DEV_TO_MEM);
	}

	ibuf[offs++] = DMAWMB;
	offs += emit_sev(&ibuf[offs], chan->index);
	offs += emit_end(&ibuf[offs]);

	emit_go(dbuf, chan->index, chan->ibuf_phys, nonsecure);

	mtx_lock(&sc->reg_lock);
	err = pl330_debug_wait(sc);
	if (err != 0) {
		mtx_unlock(&sc->reg_lock);
		goto reject;
	}
	reg = ((uint32_t)dbuf[1] << 24) | ((uint32_t)dbuf[0] << 16);
	WRITE4(sc, DBGINST0, reg);
	reg = ((uint32_t)dbuf[5] << 24) | ((uint32_t)dbuf[4] << 16) |
	    ((uint32_t)dbuf[3] << 8) | dbuf[2];
	WRITE4(sc, DBGINST1, reg);

	reg = 1u << chan->index;
	WRITE4(sc, INTEN, READ4(sc, INTEN) | reg);
	WRITE4(sc, INTCLR, reg);

	chan->enqueued = sg_n;
	chan->capacity = 0;
	sc->active |= reg;

	/* Start operation */
	WRITE4(sc, DBGCMD, 0);
	mtx_unlock(&sc->reg_lock);

	return (0);

reject:
	/* xDMA has already moved the batch to the processing queue. */
	status.error = err;
	status.transferred = 0;
	for (i = 0; i < sg_n; i++)
		xchan_seg_done(xchan, &status);
	return (err);
}

static int
pl330_channel_prep_sg(device_t dev, struct xdma_channel *xchan)
{
	struct pl330_channel *chan;

	dprintf("%s(%d)\n", __func__, device_get_unit(dev));

	chan = (struct pl330_channel *)xchan->chan;
	chan->capacity = PL330_MAXLOAD;

	return (0);
}

static bool
pl330_stop_channel(struct pl330_softc *sc, u_int channel)
{
	uint32_t bit;

	mtx_assert(&sc->reg_lock, MA_OWNED);
	bit = 1u << channel;
	if ((READ4(sc, CSR(channel)) & 0xf) == 0 &&
	    (READ4(sc, PL330_FSC) & bit) == 0)
		return (true);
	if (pl330_debug_wait(sc) != 0)
		return (false);

	WRITE4(sc, DBGINST0, (DMAKILL << 16) | (channel << 8) | 1u);
	WRITE4(sc, DBGINST1, 0);
	WRITE4(sc, DBGCMD, 0);
	for (u_int i = 0; i < PL330_STOP_TIMEOUT_US; i++) {
		if ((READ4(sc, CSR(channel)) & 0xf) == 0 &&
		    (READ4(sc, PL330_FSC) & bit) == 0)
			return (true);
		DELAY(1);
	}
	return (false);
}

static int
pl330_terminate(struct pl330_softc *sc, xdma_channel_t *xchan)
{
	xdma_transfer_status_t status = { .error = ECANCELED };
	struct pl330_channel *chan;
	uint32_t bit;

	chan = xchan->chan;
	bit = 1u << chan->index;
	XCHAN_LOCK(xchan);
	if (chan->enqueued == 0) {
		XCHAN_UNLOCK(xchan);
		return (0);
	}

	mtx_lock(&sc->reg_lock);
	if ((sc->active & bit) == 0) {
		/* The interrupt handler already owns this completion. */
		mtx_unlock(&sc->reg_lock);
		XCHAN_UNLOCK(xchan);
		return (EBUSY);
	}
	if (!pl330_stop_channel(sc, chan->index)) {
		mtx_unlock(&sc->reg_lock);
		XCHAN_UNLOCK(xchan);
		return (ETIMEDOUT);
	}
	WRITE4(sc, INTCLR, bit);
	sc->active &= ~bit;
	mtx_unlock(&sc->reg_lock);

	for (u_int i = 0; i < chan->enqueued; i++)
		xchan_seg_done(xchan, &status);
	chan->enqueued = 0;
	chan->capacity = PL330_MAXLOAD;
	XCHAN_UNLOCK(xchan);
	xdma_callback(xchan, &status);
	return (0);
}

static int
pl330_channel_control(device_t dev, xdma_channel_t *xchan, int cmd)
{
	switch (cmd) {
	case XDMA_CMD_TERMINATE:
		return (pl330_terminate(device_get_softc(dev), xchan));
	case XDMA_CMD_BEGIN:
	case XDMA_CMD_PAUSE:
		/* TODO: implement me */
		return (-1);
	}

	return (0);
}

#ifdef FDT
static int
pl330_ofw_md_data(device_t dev, pcell_t *cells, int ncells, void **ptr)
{
	struct pl330_fdt_data *data;

	if (ncells != 1)
		return (-1);

	data = malloc(sizeof(struct pl330_fdt_data),
	    M_DEVBUF, (M_WAITOK | M_ZERO));
	data->periph_id = cells[0];

	*ptr = data;

	return (0);
}
#endif

static device_method_t pl330_methods[] = {
	/* Device interface */
	DEVMETHOD(device_probe,			pl330_probe),
	DEVMETHOD(device_attach,		pl330_attach),
	DEVMETHOD(device_detach,		pl330_detach),

	/* xDMA Interface */
	DEVMETHOD(xdma_channel_alloc,		pl330_channel_alloc),
	DEVMETHOD(xdma_channel_free,		pl330_channel_free),
	DEVMETHOD(xdma_channel_control,		pl330_channel_control),

	/* xDMA SG Interface */
	DEVMETHOD(xdma_channel_capacity,	pl330_channel_capacity),
	DEVMETHOD(xdma_channel_prep_sg,		pl330_channel_prep_sg),
	DEVMETHOD(xdma_channel_submit_sg,	pl330_channel_submit_sg),

#ifdef FDT
	DEVMETHOD(xdma_ofw_md_data,		pl330_ofw_md_data),
#endif

	DEVMETHOD_END
};

static driver_t pl330_driver = {
	"pl330",
	pl330_methods,
	sizeof(struct pl330_softc),
};

EARLY_DRIVER_MODULE(pl330, simplebus, pl330_driver, 0, 0,
    BUS_PASS_INTERRUPT + BUS_PASS_ORDER_LATE);
