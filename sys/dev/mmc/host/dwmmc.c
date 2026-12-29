/*-
 * Copyright (c) 2026 Hiroki Sato <hrs@FreeBSD.org>
 * Copyright (c) 2014-2019 Ruslan Bukin <br@bsdpad.com>
 * All rights reserved.
 *
 * This software was developed by SRI International and the University of
 * Cambridge Computer Laboratory under DARPA/AFRL contract (FA8750-10-C-0237)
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

/*
 * Synopsys DesignWare Mobile Storage Host Controller
 * Chapter 14, Altera Cyclone V Device Handbook (CV-5V2 2014.07.22)
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/malloc.h>
#include <sys/mutex.h>
#include <sys/proc.h>
#include <sys/rman.h>
#include <sys/queue.h>
#include <sys/taskqueue.h>
#include <sys/sysctl.h>

#include <dev/mmc/bridge.h>
#include <dev/mmc/mmcbrvar.h>
#include <dev/mmc/mmc_fdt_helpers.h>

#include <dev/fdt/fdt_common.h>
#include <dev/ofw/openfirm.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <machine/bus.h>
#include <machine/cpu.h>
#include <machine/intr.h>

#include <dev/clk/clk.h>

#include <dev/mmc/host/dwmmc_reg.h>
#include <dev/mmc/host/dwmmc_var.h>
#include <dev/mmc/host/dwmmc_pio_batch.h>
#include <dev/mmc/host/dwmmc_idmac.h>

#include "opt_mmccam.h"

#ifdef MMCCAM
#include <cam/cam.h>
#include <cam/cam_ccb.h>
#include <cam/cam_debug.h>
#include <cam/cam_sim.h>
#include <cam/cam_xpt_sim.h>

#include "mmc_sim_if.h"
#endif

#include "mmcbr_if.h"

#ifdef DEBUG
#define dprintf(fmt, args...) printf(fmt, ##args)
#else
#define dprintf(x, arg...)
#endif

#define	READ4(_sc, _reg) \
	bus_read_4((_sc)->res[0], _reg)
#define	WRITE4(_sc, _reg, _val) \
	bus_write_4((_sc)->res[0], _reg, _val)

#define	DIV_ROUND_UP(n, d)		howmany(n, d)

#define	DWMMC_LOCK(_sc)			mtx_lock(&(_sc)->sc_mtx)
#define	DWMMC_UNLOCK(_sc)		mtx_unlock(&(_sc)->sc_mtx)
#define	DWMMC_LOCK_INIT(_sc) \
	mtx_init(&_sc->sc_mtx, device_get_nameunit(_sc->dev), \
	    "dwmmc", MTX_DEF)
#define	DWMMC_LOCK_DESTROY(_sc)		mtx_destroy(&_sc->sc_mtx);
#define	DWMMC_ASSERT_LOCKED(_sc)	mtx_assert(&_sc->sc_mtx, MA_OWNED);
#define	DWMMC_ASSERT_UNLOCKED(_sc)	mtx_assert(&_sc->sc_mtx, MA_NOTOWNED);

#define	PENDING_CMD	0x01
#define	PENDING_STOP	0x02
#define	CARD_INIT_DONE	0x04
#define	RTO_PENDING	0x08

#define	DWMMC_DATA_ERR_FLAGS	(SDMMC_INTMASK_DRT | SDMMC_INTMASK_DCRC \
				|SDMMC_INTMASK_SBE | SDMMC_INTMASK_EBE)
#define	DWMMC_CMD_ERR_FLAGS	(SDMMC_INTMASK_RTO | SDMMC_INTMASK_RCRC \
				|SDMMC_INTMASK_RE)
#define	DWMMC_ERR_FLAGS		(DWMMC_DATA_ERR_FLAGS | DWMMC_CMD_ERR_FLAGS \
				|SDMMC_INTMASK_HLE)

#define	DES0_DIC	(1 << 1)	/* Disable Interrupt on Completion */
#define	DES0_LD		(1 << 2)	/* Last Descriptor */
#define	DES0_FS		(1 << 3)	/* First Descriptor */
#define	DES0_CH		(1 << 4)	/* second address CHained */
#define	DES0_ER		(1 << 5)	/* End of Ring */
#define	DES0_CES	(1 << 30)	/* Card Error Summary */
#define	DES0_OWN	(1U << 31)	/* OWN */

#define	DES1_BS1_MASK	0x1fff

struct idmac_desc {
	uint32_t	des0;	/* control */
	uint32_t	des1;	/* bufsize */
	uint32_t	des2;	/* buf1 phys addr */
	uint32_t	des3;	/* buf2 phys addr or next descr */
};

#define	IDMAC_DESC_SEGS	(PAGE_SIZE / (sizeof(struct idmac_desc)))
#define	IDMAC_DESC_SIZE	(sizeof(struct idmac_desc) * IDMAC_DESC_SEGS)
#define	DEF_MSIZE	0x2	/* Burst size of multiple transaction */
/*
 * Size field in DMA descriptor is 13 bits long (up to 4095 bytes),
 * but must be a multiple of the data bus size.Additionally, we must ensure
 * that bus_dmamap_load() doesn't additionally fragments buffer (because it
 * is processed with page size granularity). Thus limit fragment size to half
 * of page.
 * XXX switch descriptor format to array and use second buffer pointer for
 * second half of page
 */
#define	IDMAC_MAX_SIZE	2048
/*
 * Busdma may bounce buffers, so we must reserve 2 descriptors
 * (on start and on end) for bounced fragments.
 */
#define DWMMC_MAX_DATA	(IDMAC_MAX_SIZE * (IDMAC_DESC_SEGS - 2)) / MMC_SECTOR_SIZE

static void dwmmc_next_operation(struct dwmmc_softc *);
static int dwmmc_setup_bus(struct dwmmc_softc *, int);
static int dwmmc_sd_update_clock(struct dwmmc_softc *, uint32_t, uint32_t);
static int dma_done(struct dwmmc_softc *, struct mmc_command *);
static int dma_stop(struct dwmmc_softc *);
static void dwmmc_dma_timeout(void *);
static void pio_read(struct dwmmc_softc *, struct mmc_command *);
static void pio_write(struct dwmmc_softc *, struct mmc_command *);
static void dwmmc_handle_card_present(struct dwmmc_softc *sc, bool is_present);

static struct resource_spec dwmmc_spec[] = {
	{ SYS_RES_MEMORY,	0,	RF_ACTIVE },
	{ SYS_RES_IRQ,		0,	RF_ACTIVE },
	{ -1, 0 }
};

#define	HWTYPE_MASK		(0x0000ffff)
#define	HWFLAG_MASK		(0xffff << 16)

static void
dwmmc_get1paddr(void *arg, bus_dma_segment_t *segs, int nsegs, int error)
{
	struct dwmmc_softc *sc = arg;

	sc->dma_map_error = error;
	if (error != 0)
		return;
	sc->desc_map_loaded = true;
	if (nsegs != 1 || segs[0].ds_len != IDMAC_DESC_SIZE ||
	    (segs[0].ds_addr & (IDMAC_DESC_SIZE - 1)) != 0 ||
	    segs[0].ds_addr > 0xffffffffULL - (IDMAC_DESC_SIZE - 1)) {
		sc->dma_map_error = EINVAL;
		return;
	}
	sc->desc_ring_paddr = segs[0].ds_addr;
}

/* Release partial setup state or resources of an idle, stopped controller. */
static void
dma_release(struct dwmmc_softc *sc)
{
	KASSERT(!sc->dma_map_loaded, ("cannot release a loaded DMA mapping"));
	if (sc->buf_map != NULL)
		bus_dmamap_destroy(sc->buf_tag, sc->buf_map);
	if (sc->buf_tag != NULL)
		bus_dma_tag_destroy(sc->buf_tag);
	if (sc->desc_map_loaded)
		bus_dmamap_unload(sc->desc_tag, sc->desc_map);
	if (sc->desc_ring != NULL)
		bus_dmamem_free(sc->desc_tag, sc->desc_ring, sc->desc_map);
	if (sc->desc_tag != NULL)
		bus_dma_tag_destroy(sc->desc_tag);
	sc->buf_map = NULL;
	sc->buf_tag = NULL;
	sc->desc_map = NULL;
	sc->desc_ring = NULL;
	sc->desc_tag = NULL;
	sc->desc_map_loaded = false;
}

static void
dwmmc_ring_setup(void *arg, bus_dma_segment_t *segs, int nsegs, int error)
{
	struct dwmmc_softc *sc;
	size_t total;
	int idx;

	sc = arg;
	sc->dma_map_error = error;
	if (error != 0)
		return;
	sc->dma_map_loaded = true;
	if (nsegs < 1 || nsegs > IDMAC_DESC_SEGS) {
		sc->dma_map_error = EFBIG;
		return;
	}
	/* Validate the entire mapping before publishing any OWN bit. */
	total = 0;
	for (idx = 0; idx < nsegs; idx++) {
		if (!dwmmc_idmac_segment_valid(segs[idx].ds_addr,
		    segs[idx].ds_len)) {
			sc->dma_map_error = EINVAL;
			return;
		}
		total += segs[idx].ds_len;
	}
	if (total != sc->curcmd->data->len) {
		sc->dma_map_error = EINVAL;
		return;
	}

	sc->dma_segments = nsegs;
	for (idx = 0; idx < nsegs; idx++) {
		sc->desc_ring[idx].des0 = DES0_DIC | DES0_CH;
		sc->desc_ring[idx].des1 = segs[idx].ds_len & DES1_BS1_MASK;
		sc->desc_ring[idx].des2 = segs[idx].ds_addr;

		if (idx == 0)
			sc->desc_ring[idx].des0 |= DES0_FS;

		if (idx == (nsegs - 1)) {
			sc->desc_ring[idx].des0 &= ~(DES0_DIC | DES0_CH);
			sc->desc_ring[idx].des0 |= DES0_LD;
		}
		wmb();
		sc->desc_ring[idx].des0 |= DES0_OWN;
	}
}

static int
dwmmc_ctrl_reset(struct dwmmc_softc *sc, int reset_bits)
{
	int reg;
	int i;

	reg = READ4(sc, SDMMC_CTRL);
	reg |= (reset_bits);
	WRITE4(sc, SDMMC_CTRL, reg);

	/* Wait reset done */
	for (i = 0; i < 100; i++) {
		if (!(READ4(sc, SDMMC_CTRL) & reset_bits))
			return (0);
		DELAY(10);
	}

	device_printf(sc->dev, "Reset failed\n");

	return (1);
}

static int
dma_setup(struct dwmmc_softc *sc)
{
	int error;
	int nidx;
	int idx;

	/*
	 * Set up TX descriptor ring, descriptors, and dma maps.
	 */
	error = bus_dma_tag_create(
	    bus_get_dma_tag(sc->dev),	/* Parent tag. */
	    4096, 0,			/* alignment, boundary */
	    BUS_SPACE_MAXADDR_32BIT,	/* lowaddr */
	    BUS_SPACE_MAXADDR,		/* highaddr */
	    NULL, NULL,			/* filter, filterarg */
	    IDMAC_DESC_SIZE, 1,		/* maxsize, nsegments */
	    IDMAC_DESC_SIZE,		/* maxsegsize */
	    0,				/* flags */
	    NULL, NULL,			/* lockfunc, lockarg */
	    &sc->desc_tag);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not create ring DMA tag.\n");
		goto fail;
	}

	error = bus_dmamem_alloc(sc->desc_tag, (void**)&sc->desc_ring,
	    BUS_DMA_COHERENT | BUS_DMA_WAITOK | BUS_DMA_ZERO,
	    &sc->desc_map);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not allocate descriptor ring.\n");
		goto fail;
	}

	sc->dma_map_error = 0;
	error = bus_dmamap_load(sc->desc_tag, sc->desc_map,
	    sc->desc_ring, IDMAC_DESC_SIZE, dwmmc_get1paddr,
	    sc, BUS_DMA_NOWAIT);
	if (error == 0)
		error = sc->dma_map_error;
	if (error != 0) {
		device_printf(sc->dev,
		    "could not load descriptor ring map.\n");
		goto fail;
	}

	for (idx = 0; idx < IDMAC_DESC_SEGS; idx++) {
		sc->desc_ring[idx].des0 = DES0_CH;
		sc->desc_ring[idx].des1 = 0;
		nidx = (idx + 1) % IDMAC_DESC_SEGS;
		sc->desc_ring[idx].des3 = sc->desc_ring_paddr + \
		    (nidx * sizeof(struct idmac_desc));
	}
	sc->desc_ring[idx - 1].des3 = sc->desc_ring_paddr;
	sc->desc_ring[idx - 1].des0 |= DES0_ER;

	error = bus_dma_tag_create(
	    bus_get_dma_tag(sc->dev),	/* Parent tag. */
	    8, 0,			/* alignment, boundary */
	    BUS_SPACE_MAXADDR_32BIT,	/* lowaddr */
	    BUS_SPACE_MAXADDR,		/* highaddr */
	    NULL, NULL,			/* filter, filterarg */
	    IDMAC_MAX_SIZE * IDMAC_DESC_SEGS,	/* maxsize */
	    IDMAC_DESC_SEGS,		/* nsegments */
	    IDMAC_MAX_SIZE,		/* maxsegsize */
	    0,				/* flags */
	    NULL, NULL,			/* lockfunc, lockarg */
	    &sc->buf_tag);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not create ring DMA tag.\n");
		goto fail;
	}

	error = bus_dmamap_create(sc->buf_tag, 0,
	    &sc->buf_map);
	if (error != 0) {
		device_printf(sc->dev,
		    "could not create TX buffer DMA map.\n");
		goto fail;
	}

	return (0);

fail:
	dma_release(sc);
	return (error);
}

static void
dwmmc_cmd_done(struct dwmmc_softc *sc)
{
	struct mmc_command *cmd;

	DWMMC_ASSERT_LOCKED(sc);

	cmd = sc->curcmd;
	KASSERT(cmd != NULL, ("%s: sc %p curcmd %p == NULL", __func__, sc, cmd));

	if (cmd->flags & MMC_RSP_PRESENT) {
		if (cmd->flags & MMC_RSP_136) {
			cmd->resp[3] = READ4(sc, SDMMC_RESP0);
			cmd->resp[2] = READ4(sc, SDMMC_RESP1);
			cmd->resp[1] = READ4(sc, SDMMC_RESP2);
			cmd->resp[0] = READ4(sc, SDMMC_RESP3);
		} else {
			cmd->resp[3] = 0;
			cmd->resp[2] = 0;
			cmd->resp[1] = 0;
			cmd->resp[0] = READ4(sc, SDMMC_RESP0);
		}
	}
}

static void
dwmmc_tasklet(struct dwmmc_softc *sc)
{
	struct mmc_command *cmd;

	DWMMC_ASSERT_LOCKED(sc);

	cmd = sc->curcmd;
	KASSERT(cmd != NULL, ("%s: sc %p curcmd %p == NULL", __func__, sc, cmd));

	if (sc->idmac_guard && sc->dma_active) {
		if (cmd->error == MMC_ERR_NONE &&
		    !dwmmc_idmac_ready(sc->cmd_done, sc->dto_rcvd,
		    sc->dma_seen_done, sc->use_auto_stop &&
		    (cmd->opcode == MMC_READ_MULTIPLE_BLOCK ||
		    cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK), sc->acd_rcvd))
			return;
		if (dma_done(sc, cmd) != 0)
			return; /* Failed reset: retain request and DMA mapping. */
	}
	if (sc->flags & RTO_PENDING) {
		if (!sc->cmd_done && cmd->error == MMC_ERR_TIMEOUT)
			return;
		callout_stop(&sc->dma_deadline);
		sc->flags &= ~RTO_PENDING;
	}
	if (sc->idmac_guard && cmd->error != MMC_ERR_NONE)
		sc->cmd_done = 1;
	if (!sc->use_pio && cmd->data != NULL &&
	    sc->dma_map_loaded) {
		if (cmd->error == MMC_ERR_NONE &&
		    !dwmmc_idmac_ready(sc->cmd_done, sc->dto_rcvd,
		    sc->dma_seen_done, sc->use_auto_stop &&
		    (cmd->opcode == MMC_READ_MULTIPLE_BLOCK ||
		    cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK), sc->acd_rcvd))
			return;
		if (dma_done(sc, cmd) != 0)
			return;
		if (cmd->error != MMC_ERR_NONE)
			sc->cmd_done = 1;
	}

	if (!sc->cmd_done)
		return;

	if (cmd->error != MMC_ERR_NONE || !cmd->data) {
		dwmmc_next_operation(sc);

	} else if (cmd->data && sc->dto_rcvd &&
	    (sc->use_pio || !sc->dma_active)) {
		if ((cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK ||
		     cmd->opcode == MMC_READ_MULTIPLE_BLOCK) &&
		     sc->use_auto_stop) {
			if (sc->acd_rcvd)
				dwmmc_next_operation(sc);
		} else {
			dwmmc_next_operation(sc);
		}
	}
}

/*
 * A late CMD_DONE must never be consumed by the next command.  The
 * deadline callout is idle for commands without a DMA mapping.
 */
static void
dwmmc_rto_timeout(void *arg)
{
	struct dwmmc_softc *sc = arg;

	DWMMC_ASSERT_LOCKED(sc);
	if ((sc->flags & RTO_PENDING) == 0)
		return;
	sc->flags &= ~RTO_PENDING;
	if (READ4(sc, SDMMC_RINTSTS) & SDMMC_INTMASK_CMD_DONE)
		WRITE4(sc, SDMMC_RINTSTS, SDMMC_INTMASK_CMD_DONE);
	else {
		sc->dma_fault = true;
		device_printf(sc->dev, "CMD%u: no CMD_DONE after RTO; "
		    "controller disabled\n", sc->curcmd->opcode);
	}
	dwmmc_tasklet(sc);
}

static void
dwmmc_intr(void *arg)
{
	struct mmc_command *cmd;
	struct dwmmc_softc *sc;
	uint32_t reg;

	sc = arg;

	DWMMC_LOCK(sc);

	cmd = sc->curcmd;
	if (cmd == NULL) {
		/* An idle controller may still have a card-detect/summary IRQ. */
		reg = READ4(sc, SDMMC_MINTSTS);
		if (reg & SDMMC_INTMASK_CD)
			dwmmc_handle_card_present(sc,
			    READ4(sc, SDMMC_CDETECT) == 0);
		WRITE4(sc, SDMMC_RINTSTS, reg);
		if (!sc->use_pio)
			WRITE4(sc, SDMMC_IDSTS, READ4(sc, SDMMC_IDSTS));
		DWMMC_UNLOCK(sc);
		return;
	}

	/* First handle SDMMC controller interrupts */
	reg = READ4(sc, SDMMC_MINTSTS);
	if (reg) {
		dprintf("%s 0x%08x\n", __func__, reg);

		/* RTO and CMD_DONE can arrive in separate interrupts. */
		if (sc->idmac_guard && cmd->data == NULL &&
		    !sc->dma_map_loaded && !sc->cmd_done &&
		    cmd->error == MMC_ERR_NONE &&
		    (reg & (DWMMC_ERR_FLAGS | SDMMC_INTMASK_CMD_DONE)) ==
		    SDMMC_INTMASK_RTO) {
			sc->flags |= RTO_PENDING;
			callout_reset_sbt(&sc->dma_deadline, 10 * SBT_1MS, 0,
			    dwmmc_rto_timeout, sc, 0);
		} else if ((sc->flags & RTO_PENDING) != 0 &&
		    (reg & (DWMMC_ERR_FLAGS & ~SDMMC_INTMASK_RTO)) != 0) {
			callout_stop(&sc->dma_deadline);
			sc->flags &= ~RTO_PENDING;
		}

		if (reg & DWMMC_CMD_ERR_FLAGS) {
			dprintf("cmd err 0x%08x cmd 0x%08x\n",
				reg, cmd->opcode);
			cmd->error = MMC_ERR_TIMEOUT;
		}

		if (reg & (DWMMC_DATA_ERR_FLAGS | SDMMC_INTMASK_HLE)) {
			dprintf("data err 0x%08x cmd 0x%08x\n",
				reg, cmd->opcode);
			cmd->error = MMC_ERR_FAILED;
		}

		if (reg & SDMMC_INTMASK_CMD_DONE) {
			dwmmc_cmd_done(sc);
			sc->cmd_done = 1;
		}

		if (reg & SDMMC_INTMASK_ACD)
			sc->acd_rcvd = 1;

		if (reg & SDMMC_INTMASK_DTO)
			sc->dto_rcvd = 1;

		if (reg & SDMMC_INTMASK_CD) {
			dwmmc_handle_card_present(sc,
			    READ4(sc, SDMMC_CDETECT) == 0 ? true : false);
		}
	}

	/* Ack interrupts */
	WRITE4(sc, SDMMC_RINTSTS, reg);

	if (sc->use_pio) {
		if (reg & (SDMMC_INTMASK_RXDR|SDMMC_INTMASK_DTO)) {
			pio_read(sc, cmd);
		}
		if (reg & (SDMMC_INTMASK_TXDR|SDMMC_INTMASK_DTO)) {
			pio_write(sc, cmd);
		}
	} else {
		/* Now handle DMA interrupts */
		reg = READ4(sc, SDMMC_IDSTS);
		if (reg) {
			dprintf("dma intr 0x%08x\n", reg);
			WRITE4(sc, SDMMC_IDSTS, reg & SDMMC_IDINTEN_MASK);
			if (reg & (SDMMC_IDINTEN_FBE | SDMMC_IDINTEN_DU |
			    SDMMC_IDINTEN_CES | SDMMC_IDINTEN_AI)) {
				cmd->error = MMC_ERR_FAILED;
				if (sc->idmac_guard)
					sc->dma_fatal_errors++;
			}
			if (reg & (SDMMC_IDINTEN_TI | SDMMC_IDINTEN_RI))
				sc->dma_seen_done = true;
		}
	}

	dwmmc_tasklet(sc);

	DWMMC_UNLOCK(sc);
}

static void
dwmmc_handle_card_present(struct dwmmc_softc *sc, bool is_present)
{
	bool was_present;

	if (dumping || SCHEDULER_STOPPED())
		return;

	was_present = sc->child != NULL;

	if (!was_present && is_present) {
		taskqueue_enqueue_timeout(taskqueue_bus,
		  &sc->card_delayed_task, -(hz / 2));
	} else if (was_present && !is_present) {
		taskqueue_enqueue(taskqueue_bus, &sc->card_task);
	}
}

static void
dwmmc_card_task(void *arg, int pending __unused)
{
	struct dwmmc_softc *sc = arg;

#ifdef MMCCAM
	mmc_cam_sim_discover(&sc->mmc_sim);
#else
	bus_topo_lock();
	if (READ4(sc, SDMMC_CDETECT) == 0 ||
	    (sc->mmc_helper.props & MMC_PROP_BROKEN_CD)) {
		if (sc->child == NULL) {
			if (bootverbose)
				device_printf(sc->dev, "Card inserted\n");

			sc->child = device_add_child(sc->dev, "mmc", DEVICE_UNIT_ANY);
			if (sc->child) {
				device_set_ivars(sc->child, sc);
				(void)device_probe_and_attach(sc->child);
			}
		}
	} else {
		/* Card isn't present, detach if necessary */
		if (sc->child != NULL) {
			if (bootverbose)
				device_printf(sc->dev, "Card removed\n");

			device_delete_child(sc->dev, sc->child);
			sc->child = NULL;
		}
	}
	bus_topo_unlock();
#endif /* MMCCAM */
}

static int
parse_fdt(struct dwmmc_softc *sc)
{
	pcell_t dts_value[3];
	phandle_t node;
	uint32_t bus_hz = 0;
	int len;
	int error;

	if ((node = ofw_bus_get_node(sc->dev)) == -1)
		return (ENXIO);

	/* Set some defaults for freq and supported mode */
	sc->host.f_min = 400000;
	sc->host.f_max = 200000000;
	sc->host.host_ocr = MMC_OCR_320_330 | MMC_OCR_330_340;
	sc->host.caps = MMC_CAP_HSPEED | MMC_CAP_SIGNALING_330;
	mmc_fdt_parse(sc->dev, node, &sc->mmc_helper, &sc->host);
	if (sc->set_signal_voltage != NULL && sc->tune == NULL)
		sc->host.caps &= ~MMC_CAP_UHS_SDR104;

	/* fifo-depth */
	if ((len = OF_getproplen(node, "fifo-depth")) > 0) {
		OF_getencprop(node, "fifo-depth", dts_value, len);
		sc->fifo_depth = dts_value[0];
	}

	/* num-slots (Deprecated) */
	sc->num_slots = 1;
	if ((len = OF_getproplen(node, "num-slots")) > 0) {
		device_printf(sc->dev, "num-slots property is deprecated\n");
		OF_getencprop(node, "num-slots", dts_value, len);
		sc->num_slots = dts_value[0];
	}

	/* clock-frequency */
	if ((len = OF_getproplen(node, "clock-frequency")) > 0) {
		OF_getencprop(node, "clock-frequency", dts_value, len);
		bus_hz = dts_value[0];
	}

	/* IP block reset is optional */
	error = hwreset_get_by_ofw_name(sc->dev, 0, "reset", &sc->hwreset);
	if (error != 0 &&
	    error != ENOENT &&
	    error != ENODEV) {
		device_printf(sc->dev, "Cannot get reset\n");
		goto fail;
	}

	/* vmmc regulator is optional */
	error = regulator_get_by_ofw_property(sc->dev, 0, "vmmc-supply",
	     &sc->vmmc);
	if (error != 0 &&
	    error != ENOENT &&
	    error != ENODEV) {
		device_printf(sc->dev, "Cannot get regulator 'vmmc-supply'\n");
		goto fail;
	}

	/* vqmmc regulator is optional */
	error = regulator_get_by_ofw_property(sc->dev, 0, "vqmmc-supply",
	     &sc->vqmmc);
	if (error != 0 &&
	    error != ENOENT &&
	    error != ENODEV) {
		device_printf(sc->dev, "Cannot get regulator 'vqmmc-supply'\n");
		goto fail;
	}

	/* Assert reset first */
	if (sc->hwreset != NULL) {
		error = hwreset_assert(sc->hwreset);
		if (error != 0) {
			device_printf(sc->dev, "Cannot assert reset\n");
			goto fail;
		}
	}

	/* BIU (Bus Interface Unit clock) is optional */
	error = clk_get_by_ofw_name(sc->dev, 0, "biu", &sc->biu);
	if (error != 0 &&
	    error != ENOENT &&
	    error != ENODEV) {
		device_printf(sc->dev, "Cannot get 'biu' clock\n");
		goto fail;
	}

	if (sc->biu) {
		error = clk_enable(sc->biu);
		if (error != 0) {
			device_printf(sc->dev, "cannot enable biu clock\n");
			goto fail;
		}
	}

	/*
	 * CIU (Controller Interface Unit clock) is mandatory
	 * if no clock-frequency property is given
	 */
	error = clk_get_by_ofw_name(sc->dev, 0, "ciu", &sc->ciu);
	if (error != 0 &&
	    error != ENOENT &&
	    error != ENODEV) {
		device_printf(sc->dev, "Cannot get 'ciu' clock\n");
		goto fail;
	}

	if (sc->ciu) {
		if (bus_hz != 0) {
			error = clk_set_freq(sc->ciu, bus_hz, 0);
			if (error != 0)
				device_printf(sc->dev,
				    "cannot set ciu clock to %u\n", bus_hz);
		}
		error = clk_enable(sc->ciu);
		if (error != 0) {
			device_printf(sc->dev, "cannot enable ciu clock\n");
			goto fail;
		}
		clk_get_freq(sc->ciu, &sc->bus_hz);
	}

	/* Enable regulators */
	if (sc->vmmc != NULL && sc->set_signal_voltage == NULL) {
		error = regulator_enable(sc->vmmc);
		if (error != 0) {
			device_printf(sc->dev, "Cannot enable vmmc regulator\n");
			goto fail;
		}
	}
	if (sc->vqmmc != NULL) {
		error = regulator_enable(sc->vqmmc);
		if (error != 0) {
			device_printf(sc->dev, "Cannot enable vqmmc regulator\n");
			goto fail;
		}
	}

	if (sc->set_signal_voltage != NULL &&
	    sc->mmc_helper.vmmc_supply != NULL) {
#ifdef MMCCAM
		/* Own the supply so the first power-off can cycle the card. */
		error = regulator_enable(sc->mmc_helper.vmmc_supply);
		if (error != 0)
			goto fail;
		sc->host.caps |= MMC_CAP_SD_CMD11;
		if (sc->tune != NULL && (sc->host.caps & MMC_CAP_UHS_SDR104))
			sc->host.caps |= MMC_CAP_SD_TUNE;
#endif
		sc->host.caps |= MMC_CAP_SIGNALING_180;
	}

	/* Take dwmmc out of reset */
	if (sc->hwreset != NULL) {
		error = hwreset_deassert(sc->hwreset);
		if (error != 0) {
			device_printf(sc->dev, "Cannot deassert reset\n");
			goto fail;
		}
	}

	if (sc->bus_hz == 0) {
		device_printf(sc->dev, "No bus speed provided\n");
		goto fail;
	}

	return (0);

fail:
	return (ENXIO);
}

int
dwmmc_attach(device_t dev)
{
	struct dwmmc_softc *sc;
	int error;

	sc = device_get_softc(dev);

	sc->dev = dev;

	/* Why not to use Auto Stop? It save a hundred of irq per second */
	sc->use_auto_stop = 1;

	error = parse_fdt(sc);
	if (error != 0) {
		device_printf(dev, "Can't get FDT property.\n");
		return (ENXIO);
	}

	DWMMC_LOCK_INIT(sc);
	sc->idmac_guard = !sc->use_pio &&
	    OF_hasprop(ofw_bus_get_node(dev), "freebsd,idmac-guard");
	callout_init_mtx(&sc->dma_deadline, &sc->sc_mtx, 0);

	if (bus_alloc_resources(dev, dwmmc_spec, sc->res)) {
		device_printf(dev, "could not allocate resources\n");
		return (ENXIO);
	}

	/* Keep controller interrupts masked until card detection is ready. */
	WRITE4(sc, SDMMC_INTMASK, 0);

	if (!sc->use_pio && OF_hasprop(ofw_bus_get_node(dev),
	    "freebsd,use-idmac")) {
		uint32_t hcon;

		hcon = READ4(sc, SDMMC_HCON);
		/* HCON[17:16]=0: internal DMA; bit 27=0: 32-bit addresses. */
		if (((hcon >> 16) & 3) != 0 || (hcon & (1U << 27))) {
			device_printf(dev,
			    "Unsupported IDMAC hardware configuration %#x\n", hcon);
			bus_release_resources(dev, dwmmc_spec, sc->res);
			DWMMC_LOCK_DESTROY(sc);
			return (ENXIO);
		}
		device_printf(dev, "Using 32-bit IDMAC, HCON=%#x\n", hcon);
	}

	/* Setup interrupt handler. */
	error = bus_setup_intr(dev, sc->res[1], INTR_TYPE_NET | INTR_MPSAFE,
	    NULL, dwmmc_intr, sc, &sc->intr_cookie);
	if (error != 0) {
		device_printf(dev, "could not setup interrupt handler.\n");
		return (ENXIO);
	}

	device_printf(dev, "Hardware version ID is %04x\n",
		READ4(sc, SDMMC_VERID) & 0xffff);

	/* Reset all */
	if (dwmmc_ctrl_reset(sc, (SDMMC_CTRL_RESET |
				  SDMMC_CTRL_FIFO_RESET |
				  SDMMC_CTRL_DMA_RESET)))
		return (ENXIO);

	dwmmc_setup_bus(sc, sc->host.f_min);

	if (sc->fifo_depth == 0) {
		sc->fifo_depth = 1 +
		    ((READ4(sc, SDMMC_FIFOTH) >> SDMMC_FIFOTH_RXWMARK_S) & 0xfff);
		device_printf(dev, "No fifo-depth, using FIFOTH %x\n",
		    sc->fifo_depth);
	}

	if (!sc->use_pio) {
		if (dma_stop(sc) != 0)
			return (ENXIO);
		if (dma_setup(sc))
			return (ENXIO);

		/* Install desc base */
		WRITE4(sc, SDMMC_DBADDR, sc->desc_ring_paddr);

		/* Enable DMA interrupts */
		WRITE4(sc, SDMMC_IDSTS, SDMMC_IDINTEN_MASK);
		WRITE4(sc, SDMMC_IDINTEN, SDMMC_IDINTEN_MASK);
	}

	/* Clear and disable interrups for a while */
	WRITE4(sc, SDMMC_RINTSTS, 0xffffffff);
	WRITE4(sc, SDMMC_INTMASK, 0);

	/* Maximum timeout */
	WRITE4(sc, SDMMC_TMOUT, 0xffffffff);

	sc->pio_read_batch = OF_hasprop(ofw_bus_get_node(dev),
	    "freebsd,pio-read-batch");
#define DWMMC_PIO_COUNTER(name) \
	SYSCTL_ADD_U64(device_get_sysctl_ctx(dev), \
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO, \
	    #name, CTLFLAG_RD, &sc->name, 0, "Opt-in PIO read " #name)
	DWMMC_PIO_COUNTER(pio_read_status);
	DWMMC_PIO_COUNTER(pio_read_words);
	DWMMC_PIO_COUNTER(pio_read_bulk);
	DWMMC_PIO_COUNTER(pio_read_fallbacks);
#undef DWMMC_PIO_COUNTER
	SYSCTL_ADD_STRING(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "transfer_mode", CTLFLAG_RD, sc->use_pio ? "pio" : "idmac32", 0,
	    "Data transfer mode");
#define DWMMC_DMA_COUNTER(name) \
	SYSCTL_ADD_U64(device_get_sysctl_ctx(dev), \
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO, \
	    #name, CTLFLAG_RD, &sc->name, 0, "IDMAC " #name)
	DWMMC_DMA_COUNTER(dma_started);
	DWMMC_DMA_COUNTER(dma_completed);
	DWMMC_DMA_COUNTER(dma_failed);
	DWMMC_DMA_COUNTER(dma_read_bytes);
	DWMMC_DMA_COUNTER(dma_write_bytes);
	DWMMC_DMA_COUNTER(dma_map_failures);
	DWMMC_DMA_COUNTER(dma_timeouts);
	DWMMC_DMA_COUNTER(dma_fatal_errors);
	DWMMC_DMA_COUNTER(dma_quiesce_failures);
	DWMMC_DMA_COUNTER(dma_busy_timeouts);
	DWMMC_DMA_COUNTER(dma_ownership_errors);
#undef DWMMC_DMA_COUNTER
	SYSCTL_ADD_BOOL(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "idmac_guard", CTLFLAG_RD, &sc->idmac_guard, 0,
	    "Reset IDMAC after transfers and latch DMA faults");
	SYSCTL_ADD_BOOL(device_get_sysctl_ctx(dev),
	    SYSCTL_CHILDREN(device_get_sysctl_tree(dev)), OID_AUTO,
	    "dma_fault", CTLFLAG_RD, &sc->dma_fault, 0,
	    "Latched DMA fault; reboot required");

	TASK_INIT(&sc->card_task, 0, dwmmc_card_task, sc);
	TIMEOUT_TASK_INIT(taskqueue_bus, &sc->card_delayed_task, 0,
		dwmmc_card_task, sc);

#ifdef MMCCAM
	sc->ccb = NULL;
	if (mmc_cam_sim_alloc(dev, "dw_mmc", &sc->mmc_sim) != 0) {
		device_printf(dev, "cannot alloc cam sim\n");
		dwmmc_detach(dev);
		return (ENXIO);
	}
#endif
	/* Enable interrupts */
	WRITE4(sc, SDMMC_RINTSTS, 0xffffffff);
	WRITE4(sc, SDMMC_INTMASK, (SDMMC_INTMASK_CMD_DONE |
				   SDMMC_INTMASK_DTO |
				   SDMMC_INTMASK_ACD |
				   SDMMC_INTMASK_TXDR |
				   SDMMC_INTMASK_RXDR |
				   DWMMC_ERR_FLAGS |
				   SDMMC_INTMASK_CD));
	WRITE4(sc, SDMMC_CTRL, SDMMC_CTRL_INT_ENABLE);

#ifndef MMCCAM
	/*
	 * A card left initialized by firmware can reject S18R until its
	 * supply is cycled.  Establish a fresh power-on state before CMD0.
	 */
	if (sc->set_signal_voltage != NULL &&
	    sc->mmc_helper.vmmc_supply != NULL) {
		regulator_t supply = sc->mmc_helper.vmmc_supply;
		int status;

		error = regulator_enable(supply);
		if (error == 0)
			error = regulator_disable(supply);
		if (error == 0)
			error = regulator_status(supply, &status);
		if (error == 0 && status != REGULATOR_STATUS_ENABLED)
			DELAY(10000);
		else {
			device_printf(dev, "could not cycle SD card power; "
			    "disabling 1.8 V signaling\n");
			sc->host.caps &= ~MMC_CAP_SIGNALING_180;
		}
	}
#endif

	/*
	 * Schedule a card detection as we won't get an interrupt
	 * if the card is inserted when we attach
	 */
	dwmmc_card_task(sc, 0);
	return (0);
}

int
dwmmc_detach(device_t dev)
{
	struct dwmmc_softc *sc;
	int ret;

	sc = device_get_softc(dev);

	DWMMC_LOCK(sc);
	if (sc->dma_map_loaded || (sc->flags & RTO_PENDING) != 0) {
		DWMMC_UNLOCK(sc);
		return (EBUSY);
	}
	DWMMC_UNLOCK(sc);
	ret = bus_generic_detach(dev);
	if (ret != 0)
		return (ret);

	DWMMC_LOCK(sc);
	if (sc->dma_map_loaded || (sc->flags & RTO_PENDING) != 0 ||
	    (!sc->use_pio && dma_stop(sc) != 0)) {
		DWMMC_UNLOCK(sc);
		return (EBUSY);
	}
	WRITE4(sc, SDMMC_INTMASK, 0);
	if (!sc->use_pio)
		WRITE4(sc, SDMMC_IDINTEN, 0);
	WRITE4(sc, SDMMC_CTRL, READ4(sc, SDMMC_CTRL) & ~SDMMC_CTRL_INT_ENABLE);
	DWMMC_UNLOCK(sc);

	if (sc->intr_cookie != NULL) {
		ret = bus_teardown_intr(dev, sc->res[1], sc->intr_cookie);
		if (ret != 0)
			return (ret);
		sc->intr_cookie = NULL;
	}

	taskqueue_drain(taskqueue_bus, &sc->card_task);
	taskqueue_drain_timeout(taskqueue_bus, &sc->card_delayed_task);
	callout_drain(&sc->dma_deadline);

	if (!sc->use_pio)
		dma_release(sc);
	bus_release_resources(dev, dwmmc_spec, sc->res);

	DWMMC_LOCK_DESTROY(sc);

	if (sc->hwreset != NULL && hwreset_deassert(sc->hwreset) != 0)
		device_printf(sc->dev, "cannot deassert reset\n");
	if (sc->biu != NULL && clk_disable(sc->biu) != 0)
		device_printf(sc->dev, "cannot disable biu clock\n");
	if (sc->ciu != NULL && clk_disable(sc->ciu) != 0)
			device_printf(sc->dev, "cannot disable ciu clock\n");

	if (sc->set_signal_voltage != NULL)
		mmc_fdt_set_power(&sc->mmc_helper, power_off);
	else if (sc->vmmc && regulator_disable(sc->vmmc) != 0)
		device_printf(sc->dev, "Cannot disable vmmc regulator\n");
	if (sc->vqmmc && regulator_disable(sc->vqmmc) != 0)
		device_printf(sc->dev, "Cannot disable vqmmc regulator\n");

#ifdef MMCCAM
	mmc_cam_sim_free(&sc->mmc_sim);
#endif

	return (0);
}

static int
dwmmc_setup_bus(struct dwmmc_softc *sc, int freq)
{
	int tout;
	int div;

	if (freq == 0) {
		WRITE4(sc, SDMMC_CLKENA, 0);
		WRITE4(sc, SDMMC_CMD, (SDMMC_CMD_WAIT_PRVDATA |
			SDMMC_CMD_UPD_CLK_ONLY | SDMMC_CMD_START));

		tout = 1000;
		do {
			if (tout-- < 0) {
				device_printf(sc->dev, "Failed update clk\n");
				return (1);
			}
		} while (READ4(sc, SDMMC_CMD) & SDMMC_CMD_START);

		return (0);
	}

	WRITE4(sc, SDMMC_CLKENA, 0);
	WRITE4(sc, SDMMC_CLKSRC, 0);

	div = (sc->bus_hz != freq) ? DIV_ROUND_UP(sc->bus_hz, 2 * freq) : 0;

	WRITE4(sc, SDMMC_CLKDIV, div);
	WRITE4(sc, SDMMC_CMD, (SDMMC_CMD_WAIT_PRVDATA |
			SDMMC_CMD_UPD_CLK_ONLY | SDMMC_CMD_START));

	tout = 1000;
	do {
		if (tout-- < 0) {
			device_printf(sc->dev, "Failed to update clk\n");
			return (1);
		}
	} while (READ4(sc, SDMMC_CMD) & SDMMC_CMD_START);

	WRITE4(sc, SDMMC_CLKENA, (SDMMC_CLKENA_CCLK_EN | SDMMC_CLKENA_LP));
	WRITE4(sc, SDMMC_CMD, SDMMC_CMD_WAIT_PRVDATA |
			SDMMC_CMD_UPD_CLK_ONLY | SDMMC_CMD_START);

	tout = 1000;
	do {
		if (tout-- < 0) {
			device_printf(sc->dev, "Failed to enable clk\n");
			return (1);
		}
	} while (READ4(sc, SDMMC_CMD) & SDMMC_CMD_START);

	return (0);
}

static int
dwmmc_update_ios(device_t brdev, device_t reqdev)
{
	struct dwmmc_softc *sc;
	struct mmc_ios *ios;
	uint32_t reg;
	int ret = 0, supply_status;

	sc = device_get_softc(brdev);
	ios = &sc->host.ios;

	dprintf("Setting up clk %u bus_width %d, timing: %d\n",
		ios->clock, ios->bus_width, ios->timing);

	switch (ios->power_mode) {
	case power_on:
		break;
	case power_off:
		WRITE4(sc, SDMMC_PWREN, 0);
		break;
	case power_up:
		WRITE4(sc, SDMMC_PWREN, 1);
		break;
	}

	if (ios->power_mode == power_off && sc->set_signal_voltage != NULL) {
		/* DAT0 can remain low after an incomplete CMD11. */
#ifdef MMCCAM
		ret = dwmmc_sd_update_clock(sc, 0, 0);
		if (ret != 0)
			return (ret);
#else
		(void)dwmmc_sd_update_clock(sc, 0, 0);
#endif
	}
	mmc_fdt_set_power(&sc->mmc_helper, ios->power_mode);
	if (ios->power_mode == power_off && sc->set_signal_voltage != NULL &&
	    sc->mmc_helper.vmmc_supply != NULL) {
		ret = regulator_status(sc->mmc_helper.vmmc_supply, &supply_status);
		if (ret != 0)
			return (ret);
#ifdef MMCCAM
		if (supply_status != 0)
			return (EIO);
		DELAY(10000);
#else
		if (supply_status == REGULATOR_STATUS_ENABLED)
			return (EIO);
		DELAY(1000);
#endif
		WRITE4(sc, SDMMC_UHS_REG,
		    READ4(sc, SDMMC_UHS_REG) & ~SDMMC_UHS_REG_18V);
		ret = sc->set_signal_voltage(sc, false);
		if (ret != 0)
			return (ret);
#ifdef MMCCAM
		ios->vccq = vccq_330;
		ios->clock = 0;
		return (0);
#endif
	}
#ifdef MMCCAM
	if (ios->power_mode == power_up &&
	    (sc->host.caps & MMC_CAP_SD_CMD11) != 0) {
		ret = regulator_status(sc->mmc_helper.vmmc_supply, &supply_status);
		if (ret != 0 || supply_status != REGULATOR_STATUS_ENABLED)
			return (ret != 0 ? ret : EIO);
	}
#endif

	if (ios->bus_width == bus_width_8)
		WRITE4(sc, SDMMC_CTYPE, SDMMC_CTYPE_8BIT);
	else if (ios->bus_width == bus_width_4)
		WRITE4(sc, SDMMC_CTYPE, SDMMC_CTYPE_4BIT);
	else
		WRITE4(sc, SDMMC_CTYPE, 0);

	if ((sc->hwtype & HWTYPE_MASK) == HWTYPE_EXYNOS) {
		/* XXX: take care about DDR or SDR use here */
		WRITE4(sc, SDMMC_CLKSEL, sc->sdr_timing);
	}

	/* Set DDR mode */
	reg = READ4(sc, SDMMC_UHS_REG);
	if (ios->timing == bus_timing_uhs_ddr50 ||
	    ios->timing == bus_timing_mmc_ddr52 ||
	    ios->timing == bus_timing_mmc_hs400)
		reg |= (SDMMC_UHS_REG_DDR);
	else
		reg &= ~(SDMMC_UHS_REG_DDR);
	WRITE4(sc, SDMMC_UHS_REG, reg);

	if (sc->update_ios)
		ret = sc->update_ios(sc, ios);

	if (ret != 0)
		return (ret);
	return (dwmmc_setup_bus(sc, ios->clock) == 0 ? 0 : ETIMEDOUT);
}

/* The callout runs with sc_mtx held. */
static void
dwmmc_dma_timeout(void *arg)
{
	struct dwmmc_softc *sc = arg;

	DWMMC_ASSERT_LOCKED(sc);
	if (!sc->dma_map_loaded || sc->curcmd == NULL)
		return;
	sc->dma_timeouts++;
	sc->curcmd->error = MMC_ERR_TIMEOUT;
	dwmmc_tasklet(sc);
}

static int
dma_done(struct dwmmc_softc *sc, struct mmc_command *cmd)
{
	struct mmc_data *data;
	int idx;

	/* Data errors and IDMAC completion may be reported together. */
	if (!sc->dma_map_loaded)
		return (0);

	if (sc->idmac_guard)
		callout_stop(&sc->dma_deadline);

	/* A guarded fault must prevent further requests on this card. */
	if (sc->idmac_guard && cmd->error != MMC_ERR_NONE)
		sc->dma_fault = true;
	/* Guarded transfers reset IDMAC even after successful completion. */
	if (cmd->error != MMC_ERR_NONE || sc->idmac_guard) {
		if (dma_stop(sc) != 0) {
			if (sc->idmac_guard) {
				cmd->error = MMC_ERR_FAILED;
				sc->dma_fault = true;
				sc->dma_quiesce_failures++;
				device_printf(sc->dev,
				    "IDMAC reset failed; retaining active DMA mapping\n");
			}
			return (EIO);
		}
	}

	bus_dmamap_sync(sc->desc_tag, sc->desc_map,
	    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
	if (cmd->error == MMC_ERR_NONE) {
		for (idx = 0; idx < sc->dma_segments; idx++) {
			if (sc->desc_ring[idx].des0 & (DES0_OWN | DES0_CES)) {
				cmd->error = MMC_ERR_FAILED;
				if (sc->idmac_guard) {
					sc->dma_fault = true;
					sc->dma_ownership_errors++;
				} else if (dma_stop(sc) != 0)
					return (EIO);
				break;
			}
		}
	}

	sc->dma_active = false;
	if (cmd->error == MMC_ERR_NONE)
		sc->dma_completed++;
	else
		sc->dma_failed++;
	data = cmd->data;

	if (data->flags & MMC_DATA_WRITE)
		bus_dmamap_sync(sc->buf_tag, sc->buf_map,
			BUS_DMASYNC_POSTWRITE);
	else
		bus_dmamap_sync(sc->buf_tag, sc->buf_map,
			BUS_DMASYNC_POSTREAD);

	bus_dmamap_unload(sc->buf_tag, sc->buf_map);
	sc->dma_map_loaded = false;

	return (0);
}

static int
dma_stop(struct dwmmc_softc *sc)
{
	int reg;
	int i;

	reg = READ4(sc, SDMMC_CTRL);
	reg &= ~(SDMMC_CTRL_USE_IDMAC | SDMMC_CTRL_DMA_ENABLE);
	reg |= (SDMMC_CTRL_DMA_RESET);
	WRITE4(sc, SDMMC_CTRL, reg);

	reg = READ4(sc, SDMMC_BMOD);
	reg &= ~(SDMMC_BMOD_DE | SDMMC_BMOD_FB);
	reg |= (SDMMC_BMOD_SWR);
	WRITE4(sc, SDMMC_BMOD, reg);

	for (i = 0; i < 100; i++) {
		if ((READ4(sc, SDMMC_CTRL) & SDMMC_CTRL_DMA_RESET) == 0 &&
		    (READ4(sc, SDMMC_BMOD) & SDMMC_BMOD_SWR) == 0)
			return (0);
		DELAY(10);
	}
	return (ETIMEDOUT);
}

static int
dma_prepare(struct dwmmc_softc *sc, struct mmc_command *cmd)
{
	struct mmc_data *data;
	int err;
	int reg;

	data = cmd->data;

	reg = READ4(sc, SDMMC_INTMASK);
	reg &= ~(SDMMC_INTMASK_TXDR | SDMMC_INTMASK_RXDR);
	WRITE4(sc, SDMMC_INTMASK, reg);
	dprintf("%s: bus_dmamap_load size: %zu\n", __func__, data->len);
	sc->dma_map_error = 0;
	sc->dma_map_loaded = false;
	sc->dma_seen_done = false;
	err = bus_dmamap_load(sc->buf_tag, sc->buf_map,
		data->data, data->len, dwmmc_ring_setup,
		sc, BUS_DMA_NOWAIT);
	if (err != 0 || sc->dma_map_error != 0) {
		if (sc->dma_map_loaded) {
			bus_dmamap_unload(sc->buf_tag, sc->buf_map);
			sc->dma_map_loaded = false;
		}
		sc->dma_map_failures++;
		return (err != 0 ? err : sc->dma_map_error);
	}

	if (sc->idmac_guard) {
		WRITE4(sc, SDMMC_IDSTS, SDMMC_IDINTEN_MASK);
		WRITE4(sc, SDMMC_DBADDR, sc->desc_ring_paddr);
		WRITE4(sc, SDMMC_IDINTEN, SDMMC_IDINTEN_MASK);
	}

	sc->dma_active = true;
	sc->dma_started++;
	if (data->flags & MMC_DATA_WRITE)
		sc->dma_write_bytes += data->len;
	else
		sc->dma_read_bytes += data->len;

	/* Ensure the device can see the desc */
	bus_dmamap_sync(sc->desc_tag, sc->desc_map,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

	if (data->flags & MMC_DATA_WRITE)
		bus_dmamap_sync(sc->buf_tag, sc->buf_map,
			BUS_DMASYNC_PREWRITE);
	else
		bus_dmamap_sync(sc->buf_tag, sc->buf_map,
			BUS_DMASYNC_PREREAD);

	reg = (DEF_MSIZE << SDMMC_FIFOTH_MSIZE_S);
	reg |= ((sc->fifo_depth / 2) - 1) << SDMMC_FIFOTH_RXWMARK_S;
	reg |= (sc->fifo_depth / 2) << SDMMC_FIFOTH_TXWMARK_S;

	WRITE4(sc, SDMMC_FIFOTH, reg);
	wmb();

	reg = READ4(sc, SDMMC_CTRL);
	reg |= (SDMMC_CTRL_USE_IDMAC | SDMMC_CTRL_DMA_ENABLE);
	WRITE4(sc, SDMMC_CTRL, reg);
	wmb();

	reg = READ4(sc, SDMMC_BMOD);
	reg |= (SDMMC_BMOD_DE | SDMMC_BMOD_FB);
	WRITE4(sc, SDMMC_BMOD, reg);

	/* Start */
	WRITE4(sc, SDMMC_PLDMND, 1);

	return (0);
}

static int
pio_prepare(struct dwmmc_softc *sc, struct mmc_command *cmd)
{
	struct mmc_data *data;
	int reg;

	data = cmd->data;
	data->xfer_len = 0;

	reg = (DEF_MSIZE << SDMMC_FIFOTH_MSIZE_S);
	reg |= ((sc->fifo_depth / 2) - 1) << SDMMC_FIFOTH_RXWMARK_S;
	reg |= (sc->fifo_depth / 2) << SDMMC_FIFOTH_TXWMARK_S;

	WRITE4(sc, SDMMC_FIFOTH, reg);
	wmb();

	return (0);
}

static void
pio_read(struct dwmmc_softc *sc, struct mmc_command *cmd)
{
	struct mmc_data *data;
	uint32_t *p, status, words;

	if (cmd == NULL || cmd->data == NULL)
		return;

	data = cmd->data;
	if ((data->flags & MMC_DATA_READ) == 0)
		return;

	KASSERT((data->xfer_len & 3) == 0, ("xfer_len not aligned"));
	p = (uint32_t *)data->data + (data->xfer_len >> 2);

	while (data->xfer_len < data->len) {
		status = READ4(sc, SDMMC_STATUS);
		if (sc->pio_read_batch)
			sc->pio_read_status++;
		if (status & SDMMC_STATUS_FIFO_EMPTY)
			break;
		if (sc->pio_read_batch && (data->len & 3) == 0) {
			words = dwmmc_pio_batch_words(status,
			    (data->len - data->xfer_len) >> 2, sc->fifo_depth);
			if (words == 0) {
				/*
				 * Use the original single-word read when the
				 * occupancy field is inconsistent.
				 */
				words = 1;
				sc->pio_read_fallbacks++;
			}
			if (words > 1) {
				bus_read_multi_4(sc->res[0], SDMMC_DATA, p, words);
				sc->pio_read_bulk++;
			} else
				*p = READ4(sc, SDMMC_DATA);
			p += words;
			data->xfer_len += words << 2;
			sc->pio_read_words += words;
			continue;
		}
		*p++ = READ4(sc, SDMMC_DATA);
		data->xfer_len += 4;
	}

	WRITE4(sc, SDMMC_RINTSTS, SDMMC_INTMASK_RXDR);
}

static void
pio_write(struct dwmmc_softc *sc, struct mmc_command *cmd)
{
	struct mmc_data *data;
	uint32_t *p, status;

	if (cmd == NULL || cmd->data == NULL)
		return;

	data = cmd->data;
	if ((data->flags & MMC_DATA_WRITE) == 0)
		return;

	KASSERT((data->xfer_len & 3) == 0, ("xfer_len not aligned"));
	p = (uint32_t *)data->data + (data->xfer_len >> 2);

	while (data->xfer_len < data->len) {
		status = READ4(sc, SDMMC_STATUS);
		if (status & SDMMC_STATUS_FIFO_FULL)
			break;
		WRITE4(sc, SDMMC_DATA, *p++);
		data->xfer_len += 4;
	}

	WRITE4(sc, SDMMC_RINTSTS, SDMMC_INTMASK_TXDR);
}

static void
dwmmc_start_cmd(struct dwmmc_softc *sc, struct mmc_command *cmd)
{
	struct mmc_data *data;
	uint32_t blksz;
	uint32_t cmdr;

	dprintf("%s\n", __func__);

	DWMMC_ASSERT_LOCKED(sc);

	sc->curcmd = cmd;
	data = cmd->data;

#ifndef MMCCAM
	/* XXX Upper layers don't always set this */
	cmd->mrq = sc->req;
#endif
	/* Begin setting up command register. */

	cmdr = cmd->opcode;

	dprintf("cmd->opcode 0x%08x\n", cmd->opcode);

	if (cmd->opcode == MMC_STOP_TRANSMISSION ||
	    cmd->opcode == MMC_GO_IDLE_STATE ||
	    cmd->opcode == MMC_GO_INACTIVE_STATE)
		cmdr |= SDMMC_CMD_STOP_ABORT;
	else if (cmd->opcode != MMC_SEND_STATUS && data)
		cmdr |= SDMMC_CMD_WAIT_PRVDATA;

	/* Set up response handling. */
	if (MMC_RSP(cmd->flags) != MMC_RSP_NONE) {
		cmdr |= SDMMC_CMD_RESP_EXP;
		if (cmd->flags & MMC_RSP_136)
			cmdr |= SDMMC_CMD_RESP_LONG;
	}

	if (cmd->flags & MMC_RSP_CRC)
		cmdr |= SDMMC_CMD_RESP_CRC;

	/*
	 * XXX: Not all platforms want this.
	 */
	cmdr |= SDMMC_CMD_USE_HOLD_REG;

	if ((sc->flags & CARD_INIT_DONE) == 0) {
		sc->flags |= (CARD_INIT_DONE);
		cmdr |= SDMMC_CMD_SEND_INIT;
	}

	if (data) {
		if ((cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK ||
		     cmd->opcode == MMC_READ_MULTIPLE_BLOCK) &&
		     sc->use_auto_stop)
			cmdr |= SDMMC_CMD_SEND_ASTOP;

		cmdr |= SDMMC_CMD_DATA_EXP;
		if (data->flags & MMC_DATA_STREAM)
			cmdr |= SDMMC_CMD_MODE_STREAM;
		if (data->flags & MMC_DATA_WRITE)
			cmdr |= SDMMC_CMD_DATA_WRITE;

		WRITE4(sc, SDMMC_TMOUT, 0xffffffff);
#ifdef MMCCAM
		if (cmd->data->flags & MMC_DATA_BLOCK_SIZE) {
			WRITE4(sc, SDMMC_BLKSIZ, cmd->data->block_size);
			WRITE4(sc, SDMMC_BYTCNT, cmd->data->len);
		} else
#endif
		{
			WRITE4(sc, SDMMC_BYTCNT, data->len);
			blksz = (data->len < MMC_SECTOR_SIZE) ? \
				data->len : MMC_SECTOR_SIZE;
			WRITE4(sc, SDMMC_BLKSIZ, blksz);
		}

		if (sc->use_pio) {
			pio_prepare(sc, cmd);
		} else {
			if (dma_prepare(sc, cmd) != 0) {
				cmd->error = MMC_ERR_FAILED;
				sc->cmd_done = 1;
				/* No command was issued, so no stop is needed. */
				sc->flags &= ~PENDING_STOP;
				dwmmc_tasklet(sc);
				return;
			}
		}
		wmb();
	}

	dprintf("cmdr 0x%08x\n", cmdr);

	if (sc->idmac_guard && sc->dma_map_loaded)
		callout_reset(&sc->dma_deadline, 10 * hz, dwmmc_dma_timeout, sc);
	WRITE4(sc, SDMMC_CMDARG, cmd->arg);
	wmb();
	WRITE4(sc, SDMMC_CMD, cmdr | SDMMC_CMD_START);
};

static void
dwmmc_next_operation(struct dwmmc_softc *sc)
{
#ifdef MMCCAM
	union ccb *ccb;
#else
	struct mmc_request *req;
#endif
	struct mmc_command *cmd;

	dprintf("%s\n", __func__);
	DWMMC_ASSERT_LOCKED(sc);

#ifdef MMCCAM
	ccb = sc->ccb;
	if (ccb == NULL)
		return;
	cmd = &ccb->mmcio.cmd;
#else
	req = sc->req;
	if (req == NULL)
		return;
	cmd = req->cmd;
#endif

	sc->acd_rcvd = 0;
	sc->dto_rcvd = 0;
	sc->cmd_done = 0;

	/*
	 * XXX: Wait until card is still busy.
	 * We do need this to prevent data timeouts,
	 * mostly caused by multi-block write command
	 * followed by single-read.
	 */
	if (sc->idmac_guard) {
		int i;

		for (i = 0; !sc->dma_fault && i < 100000; i++) {
			if ((READ4(sc, SDMMC_STATUS) & SDMMC_STATUS_DATA_BUSY) == 0)
				break;
			DELAY(10);
		}
		if (i == 100000) {
			sc->dma_busy_timeouts++;
			sc->dma_fault = true;
			cmd->error = MMC_ERR_TIMEOUT;
		}
		if (sc->dma_fault) {
			if (cmd->error == MMC_ERR_NONE)
				cmd->error = MMC_ERR_FAILED;
			sc->flags &= ~(PENDING_CMD | PENDING_STOP);
		}
	} else {
		while (READ4(sc, SDMMC_STATUS) & SDMMC_STATUS_DATA_BUSY)
			continue;
	}

	if (sc->flags & PENDING_CMD) {
		sc->flags &= ~PENDING_CMD;
		dwmmc_start_cmd(sc, cmd);
		return;
	} else if (sc->flags & PENDING_STOP && !sc->use_auto_stop) {
		sc->flags &= ~PENDING_STOP;
		/// XXX: What to do with this?
		//dwmmc_start_cmd(sc, req->stop);
		return;
	}

	sc->curcmd = NULL;
#ifdef MMCCAM
	ccb->ccb_h.status =
		(ccb->mmcio.cmd.error == 0 ? CAM_REQ_CMP : CAM_REQ_CMP_ERR);
	xpt_done(ccb);
	sc->ccb = NULL;
#else
	req->done(req);
	sc->req = NULL;
#endif
}

static int
dwmmc_sd_update_clock(struct dwmmc_softc *sc, uint32_t enable,
    uint32_t flags)
{
	WRITE4(sc, SDMMC_CLKENA, enable);
	WRITE4(sc, SDMMC_CMD, SDMMC_CMD_UPD_CLK_ONLY | SDMMC_CMD_START | flags);
	for (int i = 0; i < 1000; i++) {
		if ((READ4(sc, SDMMC_CMD) & SDMMC_CMD_START) == 0)
			return (0);
		DELAY(1);
	}
	return (ETIMEDOUT);
}

static int
dwmmc_sd_voltage_switch(struct dwmmc_softc *sc, struct mmc_command *cmd)
{
	const uint32_t errors = DWMMC_CMD_ERR_FLAGS | SDMMC_INTMASK_HLE;
	const uint32_t events = errors | SDMMC_INTMASK_HTO;
	const uint32_t update = SDMMC_CMD_VOLT_SWITCH | SDMMC_CMD_WAIT_PRVDATA;
	uint32_t pending;
	int error;

	DWMMC_ASSERT_LOCKED(sc);
	if (sc->set_signal_voltage == NULL)
		return (MMC_ERR_INVALID);
	if (dwmmc_sd_update_clock(sc, SDMMC_CLKENA_CCLK_EN, 0) != 0)
		return (MMC_ERR_TIMEOUT);

	/* Bit 10 reports the voltage switch event during CMD11. */
	WRITE4(sc, SDMMC_RINTSTS, events | SDMMC_INTMASK_CMD_DONE);
	WRITE4(sc, SDMMC_CMDARG, 0);
	wmb();
	WRITE4(sc, SDMMC_CMD, SD_VOLTAGE_SWITCH | SDMMC_CMD_VOLT_SWITCH |
	    SDMMC_CMD_RESP_EXP | SDMMC_CMD_RESP_CRC | SDMMC_CMD_USE_HOLD_REG |
	    SDMMC_CMD_START);
	for (int i = 0; i < 2000; i++) {
		pending = READ4(sc, SDMMC_RINTSTS);
		if (pending & events)
			break;
		DELAY(10);
	}
	WRITE4(sc, SDMMC_RINTSTS, pending & (events | SDMMC_INTMASK_CMD_DONE));
	if (pending & errors)
		return (MMC_ERR_FAILED);
	if ((pending & SDMMC_INTMASK_HTO) == 0)
		return (MMC_ERR_TIMEOUT);

	cmd->resp[0] = READ4(sc, SDMMC_RESP0);
	if (R1_STATUS(cmd->resp[0]) != 0 ||
	    (READ4(sc, SDMMC_STATUS) & SDMMC_STATUS_DATA_BUSY) == 0)
		return (MMC_ERR_FAILED);
	if (dwmmc_sd_update_clock(sc, 0, update) != 0)
		return (MMC_ERR_TIMEOUT);
	error = sc->set_signal_voltage(sc, true);
	if (error != 0)
		return (MMC_ERR_FAILED);
	WRITE4(sc, SDMMC_UHS_REG,
	    READ4(sc, SDMMC_UHS_REG) | SDMMC_UHS_REG_18V);
	DELAY(10000);
	if (dwmmc_sd_update_clock(sc, SDMMC_CLKENA_CCLK_EN, update) != 0)
		return (MMC_ERR_TIMEOUT);
	DELAY(1000);
	if (READ4(sc, SDMMC_STATUS) & SDMMC_STATUS_DATA_BUSY)
		return (MMC_ERR_FAILED);
	return (MMC_ERR_NONE);
}

#ifdef MMCCAM
static int
dwmmc_cam_cmd11(struct dwmmc_softc *sc)
{
	struct mmc_command cmd = { 0 };
	int error;

	if ((sc->host.caps & MMC_CAP_SD_CMD11) == 0)
		return (EOPNOTSUPP);
	DWMMC_LOCK(sc);
	if (sc->curcmd != NULL || sc->dma_active || sc->dma_fault ||
	    sc->host.ios.vccq != vccq_330 ||
	    sc->host.ios.power_mode != power_on ||
	    sc->host.ios.clock == 0 || sc->host.ios.clock > 400000 ||
	    sc->host.ios.bus_width != bus_width_1) {
		DWMMC_UNLOCK(sc);
		return (EBUSY);
	}
	error = dwmmc_sd_voltage_switch(sc, &cmd);
	if (error == MMC_ERR_NONE)
		sc->host.ios.vccq = vccq_180;
	else {
		/* Abort the voltage switch state before a normal clock update. */
		if (dwmmc_ctrl_reset(sc, SDMMC_CTRL_RESET) != 0)
			error = MMC_ERR_TIMEOUT;
		WRITE4(sc, SDMMC_RINTSTS, DWMMC_CMD_ERR_FLAGS |
		    SDMMC_INTMASK_HTO | SDMMC_INTMASK_CMD_DONE | SDMMC_INTMASK_HLE);
	}
	DWMMC_UNLOCK(sc);
	if (error == MMC_ERR_TIMEOUT)
		return (ETIMEDOUT);
	return (error == MMC_ERR_NONE ? 0 : EIO);
}
#endif

/*
 * CMD19 returns 64 bytes.  Read this block through the FIFO so that an
 * expected CRC error during the sweep does not fault the data DMA path.
 */
int
dwmmc_read_tuning_block(struct dwmmc_softc *sc, uint32_t *block)
{
	const uint32_t errors = DWMMC_ERR_FLAGS | SDMMC_INTMASK_HTO |
	    SDMMC_INTMASK_FRUN;
	const uint32_t done = SDMMC_INTMASK_DTO | SDMMC_INTMASK_CMD_DONE;
	const uint32_t events = errors | done | SDMMC_INTMASK_RXDR;
	uint32_t pending, timeout;
	int error, words;

	DWMMC_LOCK(sc);
	if (sc->curcmd != NULL || sc->dma_active || sc->dma_fault) {
		DWMMC_UNLOCK(sc);
		return (EBUSY);
	}
	WRITE4(sc, SDMMC_RINTSTS, events);
	timeout = READ4(sc, SDMMC_TMOUT);
	/* Bound the data wait even when a bad tap loses the start bit. */
	WRITE4(sc, SDMMC_TMOUT, (0xffffu << 8) | 0xff);
	WRITE4(sc, SDMMC_BLKSIZ, 64);
	WRITE4(sc, SDMMC_BYTCNT, 64);
	WRITE4(sc, SDMMC_CMDARG, 0);
	wmb();
	WRITE4(sc, SDMMC_CMD, MMC_SEND_TUNING_BLOCK | SDMMC_CMD_START |
	    SDMMC_CMD_USE_HOLD_REG | SDMMC_CMD_RESP_EXP | SDMMC_CMD_RESP_CRC |
	    SDMMC_CMD_DATA_EXP);
	error = ETIMEDOUT;
	words = 0;
	for (int i = 0; i < 500; i++) {
		pending = READ4(sc, SDMMC_RINTSTS);
		/* A bad response can precede the end of the data phase. */
		if ((pending & errors) != 0 &&
		    (pending & (SDMMC_INTMASK_DTO | SDMMC_INTMASK_DRT |
		    SDMMC_INTMASK_RTO | SDMMC_INTMASK_HLE)) != 0) {
			error = EILSEQ;
			break;
		}
		while (words < 16 &&
		    (READ4(sc, SDMMC_STATUS) & SDMMC_STATUS_FIFO_EMPTY) == 0)
			block[words++] = READ4(sc, SDMMC_DATA);
		if (words == 16 && (pending & done) == done) {
			error = R1_STATUS(READ4(sc, SDMMC_RESP0)) != 0 ?
			    EILSEQ : 0;
			break;
		}
		DELAY(10);
	}
	/*
	 * An incomplete start-bit error can leave the data path stalled
	 * across FIFO resets.  Reload the clock after resetting the CIU
	 * and ask the sampler to check a previously good phase.
	 */
	if (error == ETIMEDOUT && (pending & SDMMC_INTMASK_SBE) != 0 &&
	    (pending & SDMMC_INTMASK_DTO) == 0) {
		uint32_t enable = READ4(sc, SDMMC_CLKENA);

		if (dwmmc_ctrl_reset(sc, SDMMC_CTRL_RESET |
		    SDMMC_CTRL_FIFO_RESET) != 0 ||
		    dwmmc_sd_update_clock(sc, enable, 0) != 0)
			error = EIO;
		else
			error = EAGAIN;
	} else if (error != 0 &&
	    dwmmc_ctrl_reset(sc, SDMMC_CTRL_FIFO_RESET) != 0)
		error = EIO;
	WRITE4(sc, SDMMC_RINTSTS, events);
	WRITE4(sc, SDMMC_TMOUT, timeout);
	DWMMC_UNLOCK(sc);
	return (error);
}

#ifndef MMCCAM
static int
dwmmc_tune(device_t brdev, device_t reqdev, bool hs400)
{
	struct dwmmc_softc *sc = device_get_softc(brdev);

	if (sc->tune != NULL && sc->host.ios.timing == bus_timing_uhs_sdr104)
		return (sc->tune(sc));
	return (0);
}

static int
dwmmc_request(device_t brdev, device_t reqdev, struct mmc_request *req)
{
	struct dwmmc_softc *sc;

	dprintf("%s\n", __func__);

	sc = device_get_softc(brdev);

	DWMMC_LOCK(sc);
	if (sc->idmac_guard && sc->dma_fault) {
		DWMMC_UNLOCK(sc);
		return (ENXIO);
	}
	if (sc->req != NULL) {
		DWMMC_UNLOCK(sc);
		return (EBUSY);
	}
	if (sc->host.mode == mode_sd && req->cmd->opcode == SD_VOLTAGE_SWITCH) {
		req->cmd->error = dwmmc_sd_voltage_switch(sc, req->cmd);
		DWMMC_UNLOCK(sc);
		req->done(req);
		return (0);
	}
	sc->req = req;
	sc->flags |= PENDING_CMD;
	if (sc->req->stop)
		sc->flags |= PENDING_STOP;

	dwmmc_next_operation(sc);
	DWMMC_UNLOCK(sc);

	return (0);
}

static int
dwmmc_get_ro(device_t brdev, device_t reqdev)
{

	dprintf("%s\n", __func__);

	return (0);
}

static int
dwmmc_acquire_host(device_t brdev, device_t reqdev)
{
	struct dwmmc_softc *sc;

	sc = device_get_softc(brdev);

	DWMMC_LOCK(sc);
	while (sc->bus_busy)
		msleep(sc, &sc->sc_mtx, PZERO, "dwmmcah", hz / 5);
	sc->bus_busy++;
	DWMMC_UNLOCK(sc);
	return (0);
}

static int
dwmmc_release_host(device_t brdev, device_t reqdev)
{
	struct dwmmc_softc *sc;

	sc = device_get_softc(brdev);

	DWMMC_LOCK(sc);
	sc->bus_busy--;
	wakeup(sc);
	DWMMC_UNLOCK(sc);
	return (0);
}
#endif	/* !MMCCAM */

static int
dwmmc_read_ivar(device_t bus, device_t child, int which, uintptr_t *result)
{
	struct dwmmc_softc *sc;

	sc = device_get_softc(bus);

	switch (which) {
	default:
		return (EINVAL);
	case MMCBR_IVAR_BUS_MODE:
		*(int *)result = sc->host.ios.bus_mode;
		break;
	case MMCBR_IVAR_BUS_WIDTH:
		*(int *)result = sc->host.ios.bus_width;
		break;
	case MMCBR_IVAR_CHIP_SELECT:
		*(int *)result = sc->host.ios.chip_select;
		break;
	case MMCBR_IVAR_CLOCK:
		*(int *)result = sc->host.ios.clock;
		break;
	case MMCBR_IVAR_F_MIN:
		*(int *)result = sc->host.f_min;
		break;
	case MMCBR_IVAR_F_MAX:
		*(int *)result = sc->host.f_max;
		break;
	case MMCBR_IVAR_HOST_OCR:
		*(int *)result = sc->host.host_ocr;
		break;
	case MMCBR_IVAR_MODE:
		*(int *)result = sc->host.mode;
		break;
	case MMCBR_IVAR_OCR:
		*(int *)result = sc->host.ocr;
		break;
	case MMCBR_IVAR_POWER_MODE:
		*(int *)result = sc->host.ios.power_mode;
		break;
	case MMCBR_IVAR_VDD:
		*(int *)result = sc->host.ios.vdd;
		break;
	case MMCBR_IVAR_VCCQ:
		*(int *)result = sc->host.ios.vccq;
		break;
	case MMCBR_IVAR_CAPS:
		*(int *)result = sc->host.caps;
		break;
	case MMCBR_IVAR_MAX_DATA:
		*(int *)result = DWMMC_MAX_DATA;
		break;
	case MMCBR_IVAR_TIMING:
		*(int *)result = sc->host.ios.timing;
		break;
	}
	return (0);
}

static int
dwmmc_write_ivar(device_t bus, device_t child, int which, uintptr_t value)
{
	struct dwmmc_softc *sc;

	sc = device_get_softc(bus);

	switch (which) {
	default:
		return (EINVAL);
	case MMCBR_IVAR_BUS_MODE:
		sc->host.ios.bus_mode = value;
		break;
	case MMCBR_IVAR_BUS_WIDTH:
		sc->host.ios.bus_width = value;
		break;
	case MMCBR_IVAR_CHIP_SELECT:
		sc->host.ios.chip_select = value;
		break;
	case MMCBR_IVAR_CLOCK:
		sc->host.ios.clock = value;
		break;
	case MMCBR_IVAR_MODE:
		sc->host.mode = value;
		break;
	case MMCBR_IVAR_OCR:
		sc->host.ocr = value;
		break;
	case MMCBR_IVAR_POWER_MODE:
		sc->host.ios.power_mode = value;
		break;
	case MMCBR_IVAR_VDD:
		sc->host.ios.vdd = value;
		break;
	case MMCBR_IVAR_TIMING:
		sc->host.ios.timing = value;
		break;
	case MMCBR_IVAR_VCCQ:
		sc->host.ios.vccq = value;
		break;
	/* These are read-only */
	case MMCBR_IVAR_CAPS:
	case MMCBR_IVAR_HOST_OCR:
	case MMCBR_IVAR_F_MIN:
	case MMCBR_IVAR_F_MAX:
	case MMCBR_IVAR_MAX_DATA:
		return (EINVAL);
	}
	return (0);
}

#ifdef MMCCAM
static int
dwmmc_get_tran_settings(device_t dev, struct ccb_trans_settings_mmc *cts)
{
	struct dwmmc_softc *sc;

	sc = device_get_softc(dev);

	cts->host_ocr = sc->host.host_ocr;
	cts->host_f_min = sc->host.f_min;
	cts->host_f_max = sc->host.f_max;
	cts->host_caps = sc->host.caps;
	cts->host_max_data = DWMMC_MAX_DATA;
	memcpy(&cts->ios, &sc->host.ios, sizeof(struct mmc_ios));

	return (0);
}

static int
dwmmc_set_tran_settings(device_t dev, struct ccb_trans_settings_mmc *cts)
{
	struct dwmmc_softc *sc;
	struct mmc_ios *ios, saved;
	struct mmc_ios *new_ios;
	int res;

	sc = device_get_softc(dev);
	ios = &sc->host.ios;

	new_ios = &cts->ios;

	if ((cts->ios_valid & MMC_SD_TUNE) != 0) {
		if ((sc->host.caps & MMC_CAP_SD_TUNE) == 0)
			return (EOPNOTSUPP);
		if (cts->ios_valid != MMC_SD_TUNE ||
		    ios->timing != bus_timing_uhs_sdr104 ||
		    ios->bus_width != bus_width_4 || ios->vccq != vccq_180 ||
		    ios->clock == 0 || ios->power_mode != power_on)
			return (EINVAL);
		res = sc->tune(sc);
		if (res != EIO && res != ETIMEDOUT)
			return (res);

		/*
		 * A failed CMD19 may leave the data path busy.  Quiesce it
		 * before the next clock update waits for previous data.
		 */
		DWMMC_LOCK(sc);
		if (sc->curcmd != NULL || sc->dma_active || sc->dma_fault ||
		    dwmmc_ctrl_reset(sc, SDMMC_CTRL_RESET |
		    SDMMC_CTRL_FIFO_RESET) != 0)
			res = EINVAL;
		else
			WRITE4(sc, SDMMC_RINTSTS, DWMMC_ERR_FLAGS |
			    SDMMC_INTMASK_HTO | SDMMC_INTMASK_FRUN |
			    SDMMC_INTMASK_DTO | SDMMC_INTMASK_CMD_DONE |
			    SDMMC_INTMASK_RXDR);
		DWMMC_UNLOCK(sc);
		return (res);
	}
	if ((cts->ios_valid & MMC_SD_CMD11) != 0) {
		if (cts->ios_valid != MMC_SD_CMD11)
			return (EINVAL);
		return (dwmmc_cam_cmd11(sc));
	}

	/* Only CMD11 may enter 1.8 V.  Later requests confirm the mode. */
	if (cts->ios_valid & MMC_VCCQ) {
		bool low = (READ4(sc, SDMMC_UHS_REG) & SDMMC_UHS_REG_18V) != 0;
		if (low ? (new_ios->vccq != vccq_180 || ios->vccq != vccq_180) :
		    new_ios->vccq != vccq_330)
			return (EOPNOTSUPP);
		if (cts->ios_valid == MMC_VCCQ) {
			ios->vccq = new_ios->vccq;
			return (0);
		}
	}

	saved = *ios;
	/* Update only requested fields */
	if (cts->ios_valid & MMC_CLK) {
		ios->clock = new_ios->clock;
		if (bootverbose)
			device_printf(sc->dev, "Clock => %d\n", ios->clock);
	}
	if (cts->ios_valid & MMC_VDD) {
		ios->vdd = new_ios->vdd;
		if (bootverbose)
			device_printf(sc->dev, "VDD => %d\n", ios->vdd);
	}
	if (cts->ios_valid & MMC_CS) {
		ios->chip_select = new_ios->chip_select;
		if (bootverbose)
			device_printf(sc->dev, "CS => %d\n", ios->chip_select);
	}
	if (cts->ios_valid & MMC_BW) {
		ios->bus_width = new_ios->bus_width;
		if (bootverbose)
			device_printf(sc->dev, "Bus width => %d\n", ios->bus_width);
	}
	if (cts->ios_valid & MMC_PM) {
		ios->power_mode = new_ios->power_mode;
		if (bootverbose)
			device_printf(sc->dev, "Power mode => %d\n", ios->power_mode);
	}
	if (cts->ios_valid & MMC_BT) {
		ios->timing = new_ios->timing;
		if (bootverbose)
			device_printf(sc->dev, "Timing => %d\n", ios->timing);
	}
	if (cts->ios_valid & MMC_BM) {
		ios->bus_mode = new_ios->bus_mode;
		if (bootverbose)
			device_printf(sc->dev, "Bus mode => %d\n", ios->bus_mode);
	}

	res = dwmmc_update_ios(sc->dev, NULL);
	if (res != 0)
		*ios = saved;
	else if (cts->ios_valid & MMC_VCCQ)
		ios->vccq = new_ios->vccq;
	return (res);
}

static int
dwmmc_cam_request(device_t dev, union ccb *ccb)
{
	struct dwmmc_softc *sc;
	struct ccb_mmcio *mmcio;

	sc = device_get_softc(dev);
	DWMMC_LOCK(sc);
	if (sc->idmac_guard && sc->dma_fault) {
		ccb->mmcio.cmd.error = MMC_ERR_FAILED;
		ccb->ccb_h.status = CAM_REQ_CMP_ERR;
		DWMMC_UNLOCK(sc);
		xpt_done(ccb);
		return (0);
	}

	KASSERT(ccb->ccb_h.pinfo.index == CAM_ACTIVE_INDEX,
	    ("%s: ccb %p index %d != CAM_ACTIVE_INDEX: func=%#x %s status %#x\n",
	    __func__, ccb, ccb->ccb_h.pinfo.index, ccb->ccb_h.func_code,
	    xpt_action_name(ccb->ccb_h.func_code), ccb->ccb_h.status));

	mmcio = &ccb->mmcio;

#ifdef DEBUG
	if (__predict_false(bootverbose)) {
		device_printf(sc->dev, "CMD%u arg %#x flags %#x dlen %u dflags %#x\n",
			    mmcio->cmd.opcode, mmcio->cmd.arg, mmcio->cmd.flags,
			    mmcio->cmd.data != NULL ? (unsigned int) mmcio->cmd.data->len : 0,
			    mmcio->cmd.data != NULL ? mmcio->cmd.data->flags: 0);
	}
#endif
	if (mmcio->cmd.data != NULL) {
		if (mmcio->cmd.data->len == 0 || mmcio->cmd.data->flags == 0)
			panic("%s: data %p data->len = %d, data->flags = %d -- something is b0rked",
			      __func__, mmcio->cmd.data, (int)mmcio->cmd.data->len, mmcio->cmd.data->flags);
	}

	if (sc->ccb != NULL) {
		device_printf(sc->dev, "%s: Controller still has an active command: "
		    "sc->ccb %p new ccb %p\n", __func__, sc->ccb, ccb);
		DWMMC_UNLOCK(sc);
		return (EBUSY);
	}
	sc->ccb = ccb;
	sc->flags |= PENDING_CMD;

	dwmmc_next_operation(sc);
	DWMMC_UNLOCK(sc);

	return (0);
}

static void
dwmmc_cam_poll(device_t dev)
{
	struct dwmmc_softc *sc;

	sc = device_get_softc(dev);
	dwmmc_intr(sc);
}
#endif /* MMCCAM */

static device_method_t dwmmc_methods[] = {
	/* Bus interface */
	DEVMETHOD(bus_read_ivar,	dwmmc_read_ivar),
	DEVMETHOD(bus_write_ivar,	dwmmc_write_ivar),

#ifndef MMCCAM
	/* mmcbr_if */
	DEVMETHOD(mmcbr_update_ios,	dwmmc_update_ios),
	DEVMETHOD(mmcbr_request,	dwmmc_request),
	DEVMETHOD(mmcbr_tune,		dwmmc_tune),
	DEVMETHOD(mmcbr_get_ro,		dwmmc_get_ro),
	DEVMETHOD(mmcbr_acquire_host,	dwmmc_acquire_host),
	DEVMETHOD(mmcbr_release_host,	dwmmc_release_host),
#endif

#ifdef MMCCAM
	/* MMCCAM interface */
	DEVMETHOD(mmc_sim_get_tran_settings,	dwmmc_get_tran_settings),
	DEVMETHOD(mmc_sim_set_tran_settings,	dwmmc_set_tran_settings),
	DEVMETHOD(mmc_sim_cam_request,		dwmmc_cam_request),
	DEVMETHOD(mmc_sim_cam_poll,		dwmmc_cam_poll),

	DEVMETHOD(bus_add_child,		bus_generic_add_child),
#endif

	DEVMETHOD_END
};

DEFINE_CLASS_0(dwmmc, dwmmc_driver, dwmmc_methods,
    sizeof(struct dwmmc_softc));
