/*-
 * Copyright (c) 2017 Ilya Bakulin.  All rights reserved.
 * Copyright (c) 2018-2019 The FreeBSD Foundation
 *
 * Portions of this software were developed by Björn Zeeb
 * under sponsorship from the FreeBSD Foundation.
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
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 *
 * Portions of this software may have been developed with reference to
 * the SD Simplified Specification.  The following disclaimer may apply:
 *
 * The following conditions apply to the release of the simplified
 * specification ("Simplified Specification") by the SD Card Association and
 * the SD Group. The Simplified Specification is a subset of the complete SD
 * Specification which is owned by the SD Card Association and the SD
 * Group. This Simplified Specification is provided on a non-confidential
 * basis subject to the disclaimers below. Any implementation of the
 * Simplified Specification may require a license from the SD Card
 * Association, SD Group, SD-3C LLC or other third parties.
 *
 * Disclaimers:
 *
 * The information contained in the Simplified Specification is presented only
 * as a standard specification for SD Cards and SD Host/Ancillary products and
 * is provided "AS-IS" without any representations or warranties of any
 * kind. No responsibility is assumed by the SD Group, SD-3C LLC or the SD
 * Card Association for any damages, any infringements of patents or other
 * right of the SD Group, SD-3C LLC, the SD Card Association or any third
 * parties, which may result from its use. No license is granted by
 * implication, estoppel or otherwise under any patent or other rights of the
 * SD Group, SD-3C LLC, the SD Card Association or any third party. Nothing
 * herein shall be construed as an obligation by the SD Group, the SD-3C LLC
 * or the SD Card Association to disclose or distribute any technical
 * information, know-how or other confidential information to any third party.
 */
/*
 * Implements the (kernel specific) SDIO parts.
 * This will hide all cam(4) functionality from the SDIO driver implementations
 * which will just be newbus/device(9) and hence look like any other driver for,
 * e.g., PCI.
 * The sdiob(4) parts effetively "translate" between the two worlds "bridging"
 * messages from MMCCAM to newbus and back.
 */

#include "opt_aic8800_bt.h"

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/types.h>
#include <sys/kernel.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/lock.h>
#include <sys/malloc.h>
#include <sys/module.h>
#include <sys/mutex.h>
#ifdef AIC8800_BT
#include <sys/sysctl.h>
#endif

#include <cam/cam.h>
#include <cam/cam_ccb.h>
#include <cam/cam_queue.h>
#include <cam/cam_periph.h>
#include <cam/cam_xpt.h>
#include <cam/cam_xpt_periph.h>
#include <cam/cam_xpt_internal.h> /* for cam_path */
#include <cam/cam_debug.h>

#include <dev/mmc/mmcreg.h>

#include <dev/sdio/sdiob.h>
#include <dev/sdio/sdio_subr.h>

#include "sdiob_internal.h"
#include "sdio_if.h"

/* Discovery waits for CAM work that runs on taskqueue_thread. */
static TASKQUEUE_DEFINE_THREAD(sdiob);

#ifdef DEBUG
#define	DPRINTF(...)		printf(__VA_ARGS__)
#define	DPRINTFDEV(_dev, ...)	device_printf((_dev), __VA_ARGS__)
#else
#define	DPRINTF(...)
#define	DPRINTFDEV(_dev, ...)
#endif

/* -------------------------------------------------------------------------- */
/*
 * SDIO CMD52 and CM53 implementations along with wrapper functions for
 * read/write and a CAM periph helper function.
 * These are the backend implementations of the sdio_if.m framework talking
 * through CAM to sdhci.
 * Note: these functions are also called during early discovery stage when
 * we are not a device(9) yet. Hence they cannot always use device_printf()
 * to log errors and have to call CAM_DEBUG() during these early stages.
 */

static int
sdioerror(union ccb *ccb, u_int32_t cam_flags, u_int32_t sense_flags)
{

	return (cam_periph_error(ccb, cam_flags, sense_flags));
}

static int
sdiob_r5_error(const struct mmc_command *cmd)
{
	const uint32_t errors = R5_COM_CRC_ERROR | R5_ILLEGAL_COMMAND |
	    R5_ERROR | R5_FUNCTION_NUMBER | R5_OUT_OF_RANGE;

	if (cmd->error != MMC_ERR_NONE || (cmd->resp[0] & errors) != 0)
		return (EIO);
	return (0);
}

/* CMD52: direct byte access. */
int
sdiob_rw_direct_sc(struct sdiob_softc *sc, uint8_t fn, uint32_t addr, bool wr,
    uint8_t *val)
{
	uint32_t arg, flags;
	int error;

	KASSERT((val != NULL), ("%s val passed as NULL\n", __func__));

	if (sc->ccb == NULL)
		sc->ccb = xpt_alloc_ccb();
	else
		memset(sc->ccb, 0, sizeof(*sc->ccb));
	xpt_setup_ccb(&sc->ccb->ccb_h, sc->periph->path, CAM_PRIORITY_NORMAL);
	CAM_DEBUG(sc->ccb->ccb_h.path, CAM_DEBUG_TRACE,
	    ("%s(fn=%d, addr=%#02x, wr=%d, *val=%#02x)\n", __func__,
	    fn, addr, wr, *val));

	flags = MMC_RSP_R5 | MMC_CMD_AC;
	arg = SD_IO_RW_FUNC(fn) | SD_IO_RW_ADR(addr);
	if (wr)
		arg |= SD_IO_RW_WR | SD_IO_RW_RAW | SD_IO_RW_DAT(*val);

	cam_fill_mmcio(&sc->ccb->mmcio,
		/*retries*/ 0,
		/*cbfcnp*/ NULL,
		/*flags*/ CAM_DIR_NONE,
		/*mmc_opcode*/ SD_IO_RW_DIRECT,
		/*mmc_arg*/ arg,
		/*mmc_flags*/ flags,
		/*mmc_data*/ 0,
		/*timeout*/ sc->cardinfo.f[fn].timeout);
	error = cam_periph_runccb(sc->ccb, sdioerror, CAM_FLAG_NONE, 0, NULL);
	if (error == 0)
		error = sdiob_r5_error(&sc->ccb->mmcio.cmd);
	if (error != 0) {
		if (sc->dev != NULL)
			device_printf(sc->dev,
			    "%s: Failed to %s address %#10x error=%d\n",
			    __func__, (wr) ? "write" : "read", addr, error);
		else
			CAM_DEBUG(sc->ccb->ccb_h.path, CAM_DEBUG_INFO,
			    ("%s: Failed to %s address: %#10x error=%d\n",
			    __func__, (wr) ? "write" : "read", addr, error));
		return (error);
	}

	if (!wr)
		*val = SD_R5_DATA(sc->ccb->mmcio.cmd.resp);

	return (0);
}

static int
sdio_rw_direct(device_t dev, uint8_t fn, uint32_t addr, bool wr,
    uint8_t *val)
{
	struct sdiob_softc *sc;
	int error;

	sc = device_get_softc(dev);
	cam_periph_lock(sc->periph);
	if (sc->recovering) {
		cam_periph_unlock(sc->periph);
		return (EBUSY);
	}
	error = sdiob_rw_direct_sc(sc, fn, addr, wr, val);
	cam_periph_unlock(sc->periph);
	return (error);
}

static int
sdiob_read_direct(device_t dev, uint8_t fn, uint32_t addr, uint8_t *val)
{
	int error;
	uint8_t v;

	error = sdio_rw_direct(dev, fn, addr, false, &v);
	/* Be polite and do not touch the value on read error. */
	if (error == 0 && val != NULL)
		*val = v;
	return (error);
}

static int
sdiob_write_direct(device_t dev, uint8_t fn, uint32_t addr, uint8_t val)
{

	return (sdio_rw_direct(dev, fn, addr, true, &val));
}

/*
 * CMD53: IO_RW_EXTENDED, read and write multiple I/O registers.
 * Increment false gets FIFO mode (single register address).
 */
/*
 * A b_count of 0 means byte mode, b_count > 0 gets block mode.
 * A b_count of >= 512 would mean infinitive block transfer, which would become
 * b_count = 0, is not yet supported.
 * For b_count == 0, blksz is the len of bytes, otherwise it is the amount of
 * full sized blocks (you must not round the blocks up and leave the last one
 * partial!)
 * For byte mode, the maximum of blksz is the functions cur_blksize.
 * This function should ever only be called by sdio_rw_extended_sc()! 
 */
int
sdiob_rw_extended_cam(struct sdiob_softc *sc, uint8_t fn, uint32_t addr,
    bool wr, uint8_t *buffer, bool incaddr, uint32_t b_count, uint16_t blksz)
{
	struct mmc_data mmcd;
	uint32_t arg, cam_flags, flags, len;
	int error;

	if (sc->ccb == NULL)
		sc->ccb = xpt_alloc_ccb();
	else
		memset(sc->ccb, 0, sizeof(*sc->ccb));
	xpt_setup_ccb(&sc->ccb->ccb_h, sc->periph->path, CAM_PRIORITY_NORMAL);
	CAM_DEBUG(sc->ccb->ccb_h.path, CAM_DEBUG_TRACE,
	    ("%s(fn=%d addr=%#0x wr=%d b_count=%u blksz=%u buf=%p incr=%d)\n",
	    __func__, fn, addr, wr, b_count, blksz, buffer, incaddr));

	KASSERT((b_count <= 511), ("%s: infinitive block transfer not yet "
	    "supported: b_count %u blksz %u, sc %p, fn %u, addr %#10x, %s, "
	    "buffer %p, %s\n", __func__, b_count, blksz, sc, fn, addr,
	    wr ? "wr" : "rd", buffer, incaddr ? "incaddr" : "fifo"));
	/* Blksz needs to be within bounds for both byte and block mode! */
	KASSERT((blksz <= sc->cardinfo.f[fn].cur_blksize), ("%s: blksz "
	    "%u > bur_blksize %u, sc %p, fn %u, addr %#10x, %s, "
	    "buffer %p, %s, b_count %u\n", __func__, blksz,
	    sc->cardinfo.f[fn].cur_blksize, sc, fn, addr,
	    wr ? "wr" : "rd", buffer, incaddr ? "incaddr" : "fifo",
	    b_count));
	if (b_count == 0) {
		/* Byte mode */
		len = blksz;
		if (blksz == 512)
			blksz = 0;
		arg = SD_IOE_RW_LEN(blksz);
	} else {
		/* Block mode. */
#ifdef __notyet__
		if (b_count > 511) {
			/* Infinitive block transfer. */
			b_count = 0;
		}
#endif
		len = b_count * blksz;
		arg = SD_IOE_RW_BLK | SD_IOE_RW_LEN(b_count);
	}

	flags = MMC_RSP_R5 | MMC_CMD_ADTC;
	arg |= SD_IOE_RW_FUNC(fn) | SD_IOE_RW_ADR(addr);
	if (incaddr)
		arg |= SD_IOE_RW_INCR;

	memset(&mmcd, 0, sizeof(mmcd));
	mmcd.data = buffer;
	mmcd.len = len;
	if (arg & SD_IOE_RW_BLK) {
		/* XXX both should be known from elsewhere, aren't they? */
		mmcd.block_size = blksz;
		mmcd.block_count = b_count;
	}

	if (wr) {
		arg |= SD_IOE_RW_WR;
		cam_flags = CAM_DIR_OUT;
		mmcd.flags = MMC_DATA_WRITE;
	} else {
		cam_flags = CAM_DIR_IN;
		mmcd.flags = MMC_DATA_READ;
	}
#ifdef __notyet__
	if (b_count == 0) {
		/* XXX-BZ TODO FIXME.  Cancel I/O: CCCR -> ASx */
		/* Stop cmd. */
	}
#endif
	cam_fill_mmcio(&sc->ccb->mmcio,
		/*retries*/ 0,
		/*cbfcnp*/ NULL,
		/*flags*/ cam_flags,
		/*mmc_opcode*/ SD_IO_RW_EXTENDED,
		/*mmc_arg*/ arg,
		/*mmc_flags*/ flags,
		/*mmc_data*/ &mmcd,
		/*timeout*/ sc->cardinfo.f[fn].timeout);
	if (arg & SD_IOE_RW_BLK) {
		mmcd.flags |= MMC_DATA_BLOCK_SIZE;
		if (b_count != 1)
			sc->ccb->mmcio.cmd.data->flags |= MMC_DATA_MULTI;
	}

	/* Execute. */
	error = cam_periph_runccb(sc->ccb, sdioerror, CAM_FLAG_NONE, 0, NULL);
	if (error == 0)
		error = sdiob_r5_error(&sc->ccb->mmcio.cmd);
	if (error != 0) {
		if (sc->dev != NULL)
			device_printf(sc->dev,
			    "%s: Failed to %s address %#10x buffer %p size %u "
			    "%s b_count %u blksz %u error=%d\n",
			    __func__, (wr) ? "write to" : "read from", addr,
			    buffer, len, (incaddr) ? "incr" : "fifo",
			    b_count, blksz, error);
		else
			CAM_DEBUG(sc->ccb->ccb_h.path, CAM_DEBUG_INFO,
			    ("%s: Failed to %s address %#10x buffer %p size %u "
			    "%s b_count %u blksz %u error=%d\n",
			    __func__, (wr) ? "write to" : "read from", addr,
			    buffer, len, (incaddr) ? "incr" : "fifo",
			    b_count, blksz, error));
		return (error);
	}

	return (0);
}

int
sdiob_rw_extended_sc(struct sdiob_softc *sc, uint8_t fn, uint32_t addr,
    bool wr, uint32_t size, uint8_t *buffer, bool incaddr)
{
	int error;
	uint32_t len;
	uint32_t b_count;

	if (size != 0 && sc->cardinfo.f[fn].cur_blksize == 0)
		return (EINVAL);

	/*
	 * If block mode is supported and we have at least 4 bytes to write and
	 * the size is at least one block, then start doing blk transfers.
	 */
	while (sc->cardinfo.support_multiblk &&
	    size > 4 && size >= sc->cardinfo.f[fn].cur_blksize) {
		b_count = size / sc->cardinfo.f[fn].cur_blksize;
		KASSERT(b_count >= 1, ("%s: block count too small %u size %u "
		    "cur_blksize %u\n", __func__, b_count, size,
		    sc->cardinfo.f[fn].cur_blksize));

#ifdef __notyet__
		/* XXX support inifinite transfer with b_count = 0. */
#else
		if (b_count > 511)
			b_count = 511;
#endif
		len = b_count * sc->cardinfo.f[fn].cur_blksize;
		error = sdiob_rw_extended_cam(sc, fn, addr, wr, buffer, incaddr,
		    b_count, sc->cardinfo.f[fn].cur_blksize);
		if (error != 0)
			return (error);

		size -= len;
		buffer += len;
		if (incaddr)
			addr += len;
	}

	while (size > 0) {
		len = MIN(size, MIN(sc->cardinfo.f[fn].cur_blksize, 512));

		error = sdiob_rw_extended_cam(sc, fn, addr, wr, buffer, incaddr,
		    0, len);
		if (error != 0)
			return (error);

		/* Prepare for next iteration. */
		size -= len;
		buffer += len;
		if (incaddr)
			addr += len;
	}

	return (0);
}

static int
sdiob_rw_extended(device_t dev, uint8_t fn, uint32_t addr, bool wr,
    uint32_t size, uint8_t *buffer, bool incaddr)
{
	struct sdiob_softc *sc;
	int error;

	sc = device_get_softc(dev);
	cam_periph_lock(sc->periph);
	if (sc->recovering) {
		cam_periph_unlock(sc->periph);
		return (EBUSY);
	}
	error = sdiob_rw_extended_sc(sc, fn, addr, wr, size, buffer, incaddr);
	cam_periph_unlock(sc->periph);
	return (error);
}

static int
sdiob_read_extended(device_t dev, uint8_t fn, uint32_t addr, uint32_t size,
    uint8_t *buffer, bool incaddr)
{

	return (sdiob_rw_extended(dev, fn, addr, false, size, buffer, incaddr));
}

static int
sdiob_write_extended(device_t dev, uint8_t fn, uint32_t addr, uint32_t size,
    uint8_t *buffer, bool incaddr)
{

	return (sdiob_rw_extended(dev, fn, addr, true, size, buffer, incaddr));
}

/* -------------------------------------------------------------------------- */
/* Bus interface, ivars handling. */

static int
sdiob_read_ivar(device_t dev, device_t child, int which, uintptr_t *result)
{
	struct sdiob_softc *sc;
	struct sdio_func *f;

	f = device_get_ivars(child);
	KASSERT(f != NULL, ("%s: dev %p child %p which %d, child ivars NULL\n",
	    __func__, dev, child, which));

	switch (which) {
	case SDIOB_IVAR_SUPPORT_MULTIBLK:
		sc = device_get_softc(dev);
		KASSERT(sc != NULL, ("%s: dev %p child %p which %d, sc NULL\n",
		    __func__, dev, child, which));
		*result = sc->cardinfo.support_multiblk;
		break;
	case SDIOB_IVAR_FUNCTION:
		*result = (uintptr_t)f;
		break;
	case SDIOB_IVAR_FUNCNUM:
		*result = f->fn;
		break;
	case SDIOB_IVAR_CLASS:
		*result = f->class;
		break;
	case SDIOB_IVAR_VENDOR:
		*result = f->vendor;
		break;
	case SDIOB_IVAR_DEVICE:
		*result = f->device;
		break;
	case SDIOB_IVAR_DRVDATA:
		*result = f->drvdata;
		break;
	default:
		return (ENOENT);
	}
	return (0);
}

static int
sdiob_write_ivar(device_t dev, device_t child, int which, uintptr_t value)
{
	struct sdio_func *f;

	f = device_get_ivars(child);
	KASSERT(f != NULL, ("%s: dev %p child %p which %d, child ivars NULL\n",
	    __func__, dev, child, which));

	switch (which) {
	case SDIOB_IVAR_SUPPORT_MULTIBLK:
	case SDIOB_IVAR_FUNCTION:
	case SDIOB_IVAR_FUNCNUM:
	case SDIOB_IVAR_CLASS:
	case SDIOB_IVAR_VENDOR:
	case SDIOB_IVAR_DEVICE:
		return (EINVAL);	/* Disallowed. */
	case SDIOB_IVAR_DRVDATA:
		f->drvdata = value;
		break;
	default:
		return (ENOENT);
	}

	return (0);
}

/* -------------------------------------------------------------------------- */
/*
 * Newbus functions for ourselves to probe/attach/detach and become a proper
 * device(9).  Attach will also probe for child devices (another driver
 * implementing SDIO).
 */

static int
sdiob_probe(device_t dev)
{

	device_set_desc(dev, "SDIO CAM-Newbus bridge");
	return (BUS_PROBE_DEFAULT);
}

static int
sdiob_attach(device_t dev)
{
	struct sdiob_softc *sc;
	int error, i;

	sc = device_get_softc(dev);
	if (sc == NULL)
		return (ENXIO);

	/*
	 * Now that we are a dev, create one child device per function,
	 * initialize the backpointer, so we can pass them around and
	 * call CAM operations on the parent, and also set the function
	 * itself as ivars, so that we can query/update them.
	 * Do this before any child gets a chance to attach.
	 */
	for (i = 0; i < sc->cardinfo.num_funcs; i++) {
		sc->child[i] = device_add_child(dev, NULL, DEVICE_UNIT_ANY);
		if (sc->child[i] == NULL) {
			device_printf(dev, "%s: failed to add child\n", __func__);
			return (ENXIO);
		}
		sc->cardinfo.f[i].dev = sc->child[i];

		/* Set the function as ivar to the child device. */
		device_set_ivars(sc->child[i], &sc->cardinfo.f[i]);
	}

	/*
	 * No one will ever attach to F0; we do the above to have a "device"
	 * to talk to in a general way in the code.
	 * Also do the probe/attach in a 2nd loop, so that all devices are
	 * present as we do have drivers consuming more than one device/func
	 * and might play "tricks" in order to do that assuming devices and
	 * ivars are available for all.
	 */
	for (i = 1; i < sc->cardinfo.num_funcs; i++) {
		error = device_probe_and_attach(sc->child[i]);
		if (error != 0 && bootverbose)
			device_printf(dev, "%s: device_probe_and_attach(%p %s) "
			    "failed %d for function %d, no child yet\n",
			     __func__,
			     sc->child, device_get_nameunit(sc->child[i]),
			     error, i);
	}

	sc->nb_state = NB_STATE_READY;

	cam_periph_lock(sc->periph);
	xpt_announce_periph(sc->periph, NULL);
	cam_periph_unlock(sc->periph);

	return (0);
}

static int
sdiob_detach(device_t dev)
{

#ifdef AIC8800_BT
	struct sdiob_softc *sc;

	sc = device_get_softc(dev);
	if (sc->nb_state == NB_STATE_REMOVING)
		return (bus_generic_detach(dev));
#endif
	return (EOPNOTSUPP);
}

/* -------------------------------------------------------------------------- */
/*
 * driver(9) and device(9) "control plane".
 * This is what we use when we are making ourselves a device(9) in order to
 * provide a newbus interface again, as well as the implementation of the
 * SDIO interface.
 */

static device_method_t sdiob_methods[] = {
	/* Device interface. */
	DEVMETHOD(device_probe,		sdiob_probe),
	DEVMETHOD(device_attach,	sdiob_attach),
	DEVMETHOD(device_detach,	sdiob_detach),

	/* Bus interface. */
	DEVMETHOD(bus_add_child,	bus_generic_add_child),
	DEVMETHOD(bus_driver_added,	bus_generic_driver_added),
	DEVMETHOD(bus_read_ivar,	sdiob_read_ivar),
	DEVMETHOD(bus_write_ivar,	sdiob_write_ivar),

	/* SDIO interface. */
	DEVMETHOD(sdio_read_direct,	sdiob_read_direct),
	DEVMETHOD(sdio_write_direct,	sdiob_write_direct),
	DEVMETHOD(sdio_read_extended,	sdiob_read_extended),
	DEVMETHOD(sdio_write_extended,	sdiob_write_extended),

	DEVMETHOD_END
};

static driver_t sdiob_driver = {
	SDIOB_NAME_S,
	sdiob_methods,
	0
};

/* -------------------------------------------------------------------------- */
/*
 * CIS related.
 * Read card and function information and populate the cardinfo structure.
 */

static int
sdio_read_direct_sc(struct sdiob_softc *sc, uint8_t fn, uint32_t addr,
    uint8_t *val)
{
	int error;
	uint8_t v;

	error = sdiob_rw_direct_sc(sc, fn, addr, false, &v);
	if (error == 0 && val != NULL)
		*val = v;
	return (error);
}

static int
sdio_func_read_cis(struct sdiob_softc *sc, uint8_t fn, uint32_t cis_addr)
{
	char cis1_info_buf[256];
	char *cis1_info[4];
	int start, i, count, ret;
	uint32_t addr;
	uint8_t ch, tuple_id, tuple_len, tuple_count, v;

	/* If we encounter any read errors, abort and return. */
#define	ERR_OUT(ret)							\
	if (ret != 0)							\
		goto err;
	ret = 0;
	/* Use to prevent infinite loop in case of parse errors. */
	tuple_count = 0;
	memset(cis1_info_buf, 0, 256);
	do {
		addr = cis_addr;
		ret = sdio_read_direct_sc(sc, 0, addr++, &tuple_id);
		ERR_OUT(ret);
		if (tuple_id == SD_IO_CISTPL_END)
			break;
		if (tuple_id == 0) {
			cis_addr++;
			continue;
		}
		ret = sdio_read_direct_sc(sc, 0, addr++, &tuple_len);
		ERR_OUT(ret);
		if (tuple_len == 0) {
			CAM_DEBUG(sc->ccb->ccb_h.path, CAM_DEBUG_PERIPH,
			    ("%s: parse error: 0-length tuple %#02x\n",
			    __func__, tuple_id));
			return (EIO);
		}

		switch (tuple_id) {
		case SD_IO_CISTPL_VERS_1:
			addr += 2;
			for (count = 0, start = 0, i = 0;
			     (count < 4) && ((i + 4) < 256); i++) {
				ret = sdio_read_direct_sc(sc, 0, addr + i, &ch);
				ERR_OUT(ret);
				DPRINTF("%s: count=%d, start=%d, i=%d, got "
				    "(%#02x)\n", __func__, count, start, i, ch);
				if (ch == 0xff)
					break;
				cis1_info_buf[i] = ch;
				if (ch == 0) {
					cis1_info[count] =
					    cis1_info_buf + start;
					start = i + 1;
					count++;
				}
			}
			DPRINTF("Card info: ");
			for (i=0; i < 4; i++)
				if (cis1_info[i])
					DPRINTF(" %s", cis1_info[i]);
			DPRINTF("\n");
			break;
		case SD_IO_CISTPL_MANFID:
			/* TPLMID_MANF */
			ret = sdio_read_direct_sc(sc, 0, addr++, &v);
			ERR_OUT(ret);
			sc->cardinfo.f[fn].vendor = v;
			ret = sdio_read_direct_sc(sc, 0, addr++, &v);
			ERR_OUT(ret);
			sc->cardinfo.f[fn].vendor |= (v << 8);
			/* TPLMID_CARD */
			ret = sdio_read_direct_sc(sc, 0, addr++, &v);
			ERR_OUT(ret);
			sc->cardinfo.f[fn].device = v;
			ret = sdio_read_direct_sc(sc, 0, addr, &v);
			ERR_OUT(ret);
			sc->cardinfo.f[fn].device |= (v << 8);
			break;
		case SD_IO_CISTPL_FUNCID:
			/* Not sure if we need to parse it? */
			break;
		case SD_IO_CISTPL_FUNCE:
			if (tuple_len < 4) {
				printf("%s: FUNCE is too short: %d\n",
				    __func__, tuple_len);
				break;
			}
			/* TPLFE_TYPE (Extended Data) */
			ret = sdio_read_direct_sc(sc, 0, addr++, &v);
			ERR_OUT(ret);
			if (fn == 0) {
				if (v != 0x00)
					break;
			} else {
				if (v != 0x01)
					break;
				addr += 0x0b;
			}
			ret = sdio_read_direct_sc(sc, 0, addr, &v);
			ERR_OUT(ret);
			sc->cardinfo.f[fn].max_blksize = v;
			ret = sdio_read_direct_sc(sc, 0, addr+1, &v);
			ERR_OUT(ret);
			sc->cardinfo.f[fn].max_blksize |= (v << 8);
			break;
		default:
			CAM_DEBUG(sc->ccb->ccb_h.path, CAM_DEBUG_PERIPH,
			    ("%s: Skipping fn %d tuple %d ID %#02x "
			    "len %#02x\n", __func__, fn, tuple_count,
			    tuple_id, tuple_len));
		}
		if (tuple_len == 0xff) {
			/* Also marks the end of a tuple chain (E1 16.2) */
			/* The tuple is valid, hence this going at the end. */
			break;
		}
		cis_addr += 2 + tuple_len;
		tuple_count++;
	} while (tuple_count < 20);
err:
#undef ERR_OUT
	return (ret);
}

static int
sdio_get_common_cis_addr(struct sdiob_softc *sc, uint32_t *addr)
{
	int error;
	uint32_t a;
	uint8_t val;

	error = sdio_read_direct_sc(sc, 0, SD_IO_CCCR_CISPTR + 0, &val);
	if (error != 0)
		goto err;
	a = val;
	error = sdio_read_direct_sc(sc, 0, SD_IO_CCCR_CISPTR + 1, &val);
	if (error != 0)
		goto err;
	a |= (val << 8);
	error = sdio_read_direct_sc(sc, 0, SD_IO_CCCR_CISPTR + 2, &val);
	if (error != 0)
		goto err;
	a |= (val << 16);

	if (a < SD_IO_CIS_START || a > SD_IO_CIS_START + SD_IO_CIS_SIZE) {
err:
		CAM_DEBUG(sc->ccb->ccb_h.path, CAM_DEBUG_PERIPH,
		    ("%s: bad CIS address: %#04x, error %d\n", __func__, a,
		    error));
	} else if (error == 0 && addr != NULL)
		*addr = a;

	return (error);
}

static int
sdiob_get_card_info(struct sdiob_softc *sc)
{
	struct mmc_params *mmcp;
	uint32_t cis_addr, fbr_addr;
	int fn, error;
	uint8_t fn_max, val;

	error = sdio_get_common_cis_addr(sc, &cis_addr);
	if (error != 0)
		return (-1);

	memset(&sc->cardinfo, 0, sizeof(sc->cardinfo));

	/* F0 must always be present. */
	fn = 0;
	error = sdio_func_read_cis(sc, fn, cis_addr);
	if (error != 0)
		return (error);
	sc->cardinfo.num_funcs++;
	/* Read CCCR Card Capability. */
	error = sdio_read_direct_sc(sc, 0, SD_IO_CCCR_CARDCAP, &val);
	if (error != 0)
		return (error);
	sc->cardinfo.support_multiblk = (val & CCCR_CC_SMB) ? true : false;
	DPRINTF("%s: F%d: Vendor %#04x product %#04x max block size %d bytes "
	    "support_multiblk %s\n",
	    __func__, fn, sc->cardinfo.f[fn].vendor, sc->cardinfo.f[fn].device,
	    sc->cardinfo.f[fn].max_blksize,
	    sc->cardinfo.support_multiblk ? "yes" : "no");

	/* mmcp->sdio_func_count contains the number of functions w/o F0. */
	mmcp = &sc->ccb->ccb_h.path->device->mmc_ident_data;
	fn_max = MIN(mmcp->sdio_func_count + 1, nitems(sc->cardinfo.f));
	for (fn = 1; fn < fn_max; fn++) {
		fbr_addr = SD_IO_FBR_START * fn + SD_IO_FBR_CIS_OFFSET;

		error = sdio_read_direct_sc(sc, 0, fbr_addr++, &val);
		if (error != 0)
			break;
		cis_addr = val;
		error = sdio_read_direct_sc(sc, 0, fbr_addr++, &val);
		if (error != 0)
			break;
		cis_addr |= (val << 8);
		error = sdio_read_direct_sc(sc, 0, fbr_addr++, &val);
		if (error != 0)
			break;
		cis_addr |= (val << 16);

		error = sdio_func_read_cis(sc, fn, cis_addr);
		if (error != 0)
			break;

		/* Use the common identification when this function has none. */
		if (sc->cardinfo.f[fn].vendor == 0) {
			sc->cardinfo.f[fn].vendor = sc->cardinfo.f[0].vendor;
			sc->cardinfo.f[fn].device = sc->cardinfo.f[0].device;
		}

		/* Read the Standard SDIO Function Interface Code. */
		fbr_addr = SD_IO_FBR_START * fn;
		error = sdio_read_direct_sc(sc, 0, fbr_addr++, &val);
		if (error != 0)
			break;
		sc->cardinfo.f[fn].class = (val & 0x0f);
		if (sc->cardinfo.f[fn].class == 0x0f) {
			error = sdio_read_direct_sc(sc, 0, fbr_addr, &val);
			if (error != 0)
				break;
			sc->cardinfo.f[fn].class = val;
		}

		sc->cardinfo.f[fn].fn = fn;
		sc->cardinfo.f[fn].cur_blksize = sc->cardinfo.f[fn].max_blksize;
		sc->cardinfo.f[fn].retries = 0;
		sc->cardinfo.f[fn].timeout = 5000;

		DPRINTF("%s: F%d: Class %d Vendor %#04x product %#04x "
		    "max_blksize %d bytes\n", __func__, fn,
		    sc->cardinfo.f[fn].class,
		    sc->cardinfo.f[fn].vendor, sc->cardinfo.f[fn].device,
		    sc->cardinfo.f[fn].max_blksize);
		if (sc->cardinfo.f[fn].vendor == 0) {
			DPRINTF("%s: F%d doesn't exist\n", __func__, fn);
			break;
		}
		sc->cardinfo.num_funcs++;
	}
	return (error);
}

/* -------------------------------------------------------------------------- */
/*
 * CAM periph registration, allocation, and detached from that a discovery
 * task, which goes off reads cardinfo, and then adds ourselves to our SIM's
 * device adding the devclass and registering the driver.  This keeps the
 * newbus chain connected though we will talk CAM in the middle (until one
 * day CAM might be newbusyfied).
 */

static int
sdio_newbus_sim_add(struct sdiob_softc *sc)
{
	device_t pdev;
	devclass_t bus_devclass;
	driver_t **drivers;
	int count, error, i;

	/* Add ourselves to our parent (SIM) device. */

	/* Add ourselves to our parent. That way we can become a parent. */
	pdev = xpt_path_sim_device(sc->periph->path);
	KASSERT(pdev != NULL,
	    ("%s: pdev is NULL, sc %p periph %p sim %p\n",
	    __func__, sc, sc->periph, sc->periph->sim));

	if (sc->dev == NULL)
		sc->dev = BUS_ADD_CHILD(pdev, 0, SDIOB_NAME_S, DEVICE_UNIT_ANY);
	if (sc->dev == NULL)
		return (ENXIO);
	device_set_softc(sc->dev, sc);

	/*
	 * Don't set description here; devclass_add_driver() ->
	 * device_probe_child() -> device_set_driver() will nuke it again.
	 */
	bus_devclass = device_get_devclass(pdev);
	if (bus_devclass == NULL) {
		printf("%s: Failed to get devclass from %s.\n", __func__,
		    device_get_nameunit(pdev));
		return (ENXIO);
	}

	bus_topo_lock();
	/* Registration may synchronously attach and set NB_STATE_READY. */
	sc->nb_state = NB_STATE_SIM_ADDED;
	/* The driver outlives individual cards on the same SIM class. */
	error = devclass_get_drivers(bus_devclass, &drivers, &count);
	if (error == 0) {
		for (i = 0; i < count; i++)
			if (drivers[i] == &sdiob_driver)
				break;
		free(drivers, M_TEMP);
		if (i == count)
			error = devclass_add_driver(bus_devclass, &sdiob_driver,
			    BUS_PASS_DEFAULT, NULL);
		else
			error = device_probe_and_attach(sc->dev);
	}
	bus_topo_unlock();
	if (error != 0) {
		printf("%s: Failed to register or attach SDIO bridge: %d.\n",
		    __func__, error);
		return (error);
	}

	return (0);
}

#ifdef AIC8800_BT
struct sdiob_reset_request {
	LIST_ENTRY(sdiob_reset_request) link;
	int bus;
	int error;
	/* Protected by sdiob_request_mtx. */
	enum { SDIOB_BUSY, SDIOB_SCAN, SDIOB_DISCOVER, SDIOB_DONE } state;
	union ccb *scan;
	struct cam_ed *device;
	bool abandoned;
	int result;
};

static LIST_HEAD(, sdiob_reset_request) sdiob_requests =
    LIST_HEAD_INITIALIZER(sdiob_requests);
static struct mtx sdiob_request_mtx;
MTX_SYSINIT(sdiob_request, &sdiob_request_mtx, "sdiob requests", MTX_DEF);

static struct sdiob_reset_request *
sdiob_request_find(int bus)
{
	struct sdiob_reset_request *r;

	mtx_assert(&sdiob_request_mtx, MA_OWNED);
	LIST_FOREACH(r, &sdiob_requests, link) {
		if (r->bus == bus)
			return (r);
	}
	return (NULL);
}

/* Consumes the lock and, after a timeout, the request itself. */
static void
sdiob_complete_locked(struct sdiob_reset_request *r, int error)
{

	mtx_assert(&sdiob_request_mtx, MA_OWNED);
	if (r->abandoned) {
		LIST_REMOVE(r, link);
		mtx_unlock(&sdiob_request_mtx);
		free(r, M_DEVBUF);
		return;
	}
	r->result = error;
	r->state = SDIOB_DONE;
	wakeup(r);
	mtx_unlock(&sdiob_request_mtx);
}

/* A successful probe still has an asynchronous registration pending. */
static void
sdiob_scan_done(struct cam_periph *periph, union ccb *ccb)
{
	struct sdiob_reset_request *r;
	cam_status status;

	status = ccb->ccb_h.status & CAM_STATUS_MASK;
	mtx_lock(&sdiob_request_mtx);
	r = sdiob_request_find(xpt_path_path_id(ccb->ccb_h.path));
	if (r != NULL && r->state == SDIOB_SCAN && r->scan == ccb) {
		r->scan = NULL;
		if (status != CAM_REQ_CMP)
			sdiob_complete_locked(r,
			    status == CAM_BUSY ? EBUSY :
			    status == CAM_RESRC_UNAVAIL ? ENOMEM : ENXIO);
		else
			mtx_unlock(&sdiob_request_mtx);
	} else
		mtx_unlock(&sdiob_request_mtx);
	xpt_free_path(ccb->ccb_h.path);
	xpt_free_ccb(ccb);
}

/* No deferred registration is pending on a terminal allocation error. */
static void
sdiob_registration_failed(struct cam_path *path)
{
	struct sdiob_reset_request *r;

	if (xpt_path_target_id(path) != 0 || xpt_path_lun_id(path) != 0)
		return;
	mtx_lock(&sdiob_request_mtx);
	r = sdiob_request_find(xpt_path_path_id(path));
	if (r != NULL && r->state == SDIOB_SCAN && r->device == path->device)
		sdiob_complete_locked(r, ENXIO);
	else
		mtx_unlock(&sdiob_request_mtx);
}

/* Bind the first replacement peripheral to the outstanding reset. */
static void
sdiob_claim_scan(struct sdiob_softc *sc)
{
	struct sdiob_reset_request *r;
	struct cam_path *path;

	path = sc->periph->path;
	if (xpt_path_target_id(path) != 0 || xpt_path_lun_id(path) != 0)
		return;
	mtx_lock(&sdiob_request_mtx);
	r = sdiob_request_find(xpt_path_path_id(path));
	if (r != NULL && r->state == SDIOB_SCAN && r->device == path->device) {
		r->state = SDIOB_DISCOVER;
		sc->reset_request = r;
	}
	mtx_unlock(&sdiob_request_mtx);
}

static void
sdiob_finish_scan(struct sdiob_softc *sc, int error)
{
	struct sdiob_reset_request *r;

	r = sc->reset_request;
	if (r == NULL)
		return;
	sc->reset_request = NULL;
	if (error == 0) {
		bus_topo_lock();
		cam_periph_lock(sc->periph);
		if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0 ||
		    !sdiob_aic8800_bt_match(sc) || sc->aic_reset_required ||
		    sc->sdio_state != SDIO_STATE_READY ||
		    sc->nb_state != NB_STATE_READY || sc->dev == NULL ||
		    !device_is_attached(sc->dev))
			error = ENXIO;
		cam_periph_unlock(sc->periph);
		bus_topo_unlock();
	}

	mtx_lock(&sdiob_request_mtx);
	sdiob_complete_locked(r, error);
}

SYSCTL_NODE(_hw, OID_AUTO, sdiob, CTLFLAG_RD | CTLFLAG_MPSAFE, 0,
    "SDIO bridge");

static void
sdiob_reset_task(void *context, int pending __unused)
{
	struct sdiob_reset_request *req;
	struct cam_periph *periph;
	struct cam_path *path;
	struct sdiob_softc *sc;
	union ccb *scan;
	u_int previous_state;

	req = context;
	req->error = ENXIO;
	scan = xpt_alloc_ccb();
	if (xpt_create_path(&path, NULL, req->bus, 0, 0) != CAM_REQ_CMP) {
		xpt_free_ccb(scan);
		return;
	}
	scan->ccb_h.path = path;
	xpt_path_lock(path);
	periph = cam_periph_find(path, SDIOB_NAME_S);
	if (periph == NULL ||
	    (periph->flags & CAM_PERIPH_INVALID) != 0)
		goto unlock;
	sc = periph->softc;
	if (!sdiob_aic8800_bt_match(sc))
		goto unlock;
	/*
	 * A failed reload retains the CAM hold but has no newbus device.
	 * Only an explicit reset may discard this unpublished peripheral.
	 */
	if (sc->sdio_state == SDIO_STATE_RELOAD_FAILED &&
	    sc->nb_state == NB_STATE_DEAD && sc->dev == NULL &&
	    !sc->recovering && sc->ccb != NULL) {
		req->error = EBUSY;
		for (u_int i = 0; i < nitems(sc->child); i++) {
			if (sc->child[i] != NULL)
				goto unlock;
		}
		req->error = 0;
		goto invalidate;
	}
	if (sc->sdio_state != SDIO_STATE_READY || sc->dev == NULL) {
		req->error = EBUSY;
		goto unlock;
	}
	xpt_path_unlock(path);

	/*
	 * Discovery and reset run on the same taskqueue.  The CAM hold
	 * taken by sdiobregister() keeps the old peripheral alive.
	 */
	bus_topo_lock();
	if (!device_is_attached(sc->dev)) {
		bus_topo_unlock();
		req->error = EBUSY;
		goto free_scan;
	}
	for (u_int i = 0; i < sc->cardinfo.num_funcs; i++) {
		if (sc->child[i] != NULL && device_is_attached(sc->child[i])) {
			bus_topo_unlock();
			req->error = EBUSY;
			goto free_scan;
		}
	}
	previous_state = sc->nb_state;
	sc->nb_state = NB_STATE_REMOVING;
	req->error = device_delete_child(device_get_parent(sc->dev), sc->dev);
	if (req->error == 0) {
		sc->nb_state = NB_STATE_DEAD;
		sc->dev = NULL;
		memset(sc->child, 0, sizeof(sc->child));
	} else {
		sc->nb_state = previous_state;
	}
	bus_topo_unlock();
	if (req->error != 0)
		goto free_scan;

	xpt_path_lock(path);
invalidate:
	if ((periph->flags & CAM_PERIPH_INVALID) == 0 &&
	    !xpt_async_try(AC_LOST_DEVICE, periph->path, NULL)) {
		/* The bridge is gone but CAM still owns the original card. */
		sc->sdio_state = SDIO_STATE_RELOAD_FAILED;
		req->error = ENOMEM;
		goto unlock;
	}
	sc->sdio_state = SDIO_STATE_DEAD;
	xpt_free_ccb(sc->ccb);
	sc->ccb = NULL;
	if ((periph->flags & CAM_PERIPH_INVALID) == 0)
		cam_periph_invalidate(periph);
	cam_periph_unhold(periph);
	xpt_path_unlock(path);

	/*
	 * MMC probe power-cycles the SDIO pwrseq and announces the new card.
	 * Normal discovery loads the firmware before publishing its children.
	 */
	mtx_lock(&sdiob_request_mtx);
	scan->ccb_h.cbfcnp = sdiob_scan_done;
	scan->crcn.flags = CAM_MMC_WAIT_PROBE;
	req->device = path->device;
	req->scan = scan;
	req->state = SDIOB_SCAN;
	mtx_unlock(&sdiob_request_mtx);
	xpt_rescan(scan);
	return;

unlock:
	xpt_path_unlock(path);
free_scan:
	xpt_free_path(path);
	xpt_free_ccb(scan);
}

static int
sdiob_query_error(union ccb *ccb, cam_flags camflags, uint32_t sense_flags)
{

	/* CAM has no retries left, but the caller retries this timeout. */
	if ((ccb->ccb_h.status & CAM_STATUS_MASK) == CAM_REQ_CMP_ERR &&
	    ccb->mmcio.cmd.error == MMC_ERR_TIMEOUT)
		sense_flags |= SF_NO_PRINT;
	return (cam_periph_error(ccb, camflags, sense_flags));
}

static int
sdiob_select_command(struct cam_periph *periph, union ccb *ccb,
    uint32_t opcode, uint32_t arg, uint32_t flags, uint32_t *response)
{
	bool retry;
	int error;

	/* Retry only the initial CMD5 with a zero argument. */
	retry = opcode == IO_SEND_OP_COND && arg == 0;
again:
	memset(ccb, 0, sizeof(*ccb));
	xpt_setup_ccb(&ccb->ccb_h, periph->path, CAM_PRIORITY_NORMAL);
	cam_fill_mmcio(&ccb->mmcio, 0, NULL, CAM_DIR_NONE, opcode, arg,
	    flags, NULL, 500);
	error = cam_periph_runccb(ccb, retry ? sdiob_query_error : sdioerror,
	    CAM_FLAG_NONE, 0, NULL);
	if (error == 0 && ccb->mmcio.cmd.error != MMC_ERR_NONE)
		error = EIO;
	if (retry && error == EIO && ccb->mmcio.cmd.error == MMC_ERR_TIMEOUT) {
		retry = false;
		cam_periph_unlock(periph);
		pause_sbt("sdioqry", 10 * SBT_1MS, 0, 0);
		cam_periph_lock(periph);
		if ((periph->flags & CAM_PERIPH_INVALID) != 0)
			return (ENXIO);
		goto again;
	}
	if (error == 0)
		*response = ccb->mmcio.cmd.resp[0];
	return (error);
}

static int
sdiob_aic8800_bt_select(struct cam_periph *periph, union ccb *ccb)
{
	struct mmc_params *mmcp;
	uint32_t ocr, r4, r6, r1;
	uint16_t rca;
	int error;

	mmcp = &periph->path->device->mmc_ident_data;
	error = sdiob_select_command(periph, ccb, IO_SEND_OP_COND, 0,
	    MMC_RSP_R4, &r4);
	if (error != 0)
		return (error);
	ocr = r4 & mmcp->io_ocr & R4_IO_OCR_MASK;
	if (ocr == 0 || (r4 & R4_IO_MEM_PRESENT) != 0 ||
	    R4_IO_NUM_FUNCTIONS(r4) != mmcp->sdio_func_count)
		return (ENXIO);

	for (u_int i = 0; i < 10; i++) {
		error = sdiob_select_command(periph, ccb, IO_SEND_OP_COND,
		    ocr, MMC_RSP_R4, &r4);
		if (error != 0)
			return (error);
		if ((r4 & MMC_OCR_CARD_BUSY) != 0)
			break;
		cam_periph_unlock(periph);
		pause_sbt("sdiordy", SBT_1MS * 10, 0, 0);
		cam_periph_lock(periph);
		if ((periph->flags & CAM_PERIPH_INVALID) != 0)
			return (ENXIO);
	}
	if ((r4 & MMC_OCR_CARD_BUSY) == 0)
		return (ETIMEDOUT);

	error = sdiob_select_command(periph, ccb, SD_SEND_RELATIVE_ADDR, 0,
	    MMC_RSP_R6 | MMC_CMD_BCR, &r6);
	if (error != 0)
		return (error);
	rca = r6 >> 16;
	if (rca == 0 || (r6 & 0xe000) != 0)
		return (EIO);
	error = sdiob_select_command(periph, ccb, MMC_SELECT_CARD,
	    (uint32_t)rca << 16, MMC_RSP_R1B | MMC_CMD_AC, &r1);
	if (error != 0)
		return (error);
	if ((r1 & (R1_COM_CRC_ERROR | R1_ILLEGAL_COMMAND | R1_CC_ERROR |
	    R1_ERROR)) != 0)
		return (EIO);
	mmcp->card_rca = rca;
	return (0);
}

static void
sdiob_reselect_task(void *context, int pending __unused)
{
	struct sdiob_reset_request *req;
	struct cam_path *path;
	struct cam_periph *periph;
	struct sdiob_softc *sc;
	union ccb *ccb;

	req = context;
	req->error = ENXIO;
	if (xpt_create_path(&path, NULL, req->bus, 0, 0) != CAM_REQ_CMP)
		return;
	ccb = xpt_alloc_ccb();

	/* Check for attached SDIO consumers before blocking bridge I/O. */
	bus_topo_lock();
	xpt_path_lock(path);
	periph = cam_periph_find(path, SDIOB_NAME_S);
	if (periph == NULL || (periph->flags & CAM_PERIPH_INVALID) != 0)
		goto out;
	sc = periph->softc;
	if (!sdiob_aic8800_bt_match(sc))
		goto out;
	req->error = EBUSY;
	if (sc->sdio_state != SDIO_STATE_READY || sc->dev == NULL ||
	    !device_is_attached(sc->dev))
		goto out;
	for (u_int i = 1; i < sc->cardinfo.num_funcs; i++) {
		if (sc->child[i] != NULL && device_is_attached(sc->child[i]))
			goto out;
	}
	if (sc->aic_reset_required) {
		xpt_print(path, "AIC8800D80 firmware recovery requires reset\n");
		req->error = ENOTRECOVERABLE;
		goto out;
	}
	req->error = cam_periph_acquire(periph);
	if (req->error != 0)
		goto out;
	sc->recovering = true;
	xpt_path_unlock(path);
	bus_topo_unlock();

	xpt_path_lock(path);
	if ((periph->flags & CAM_PERIPH_INVALID) == 0) {
		req->error = sdiob_aic8800_bt_select(periph, ccb);
		if (req->error == 0)
			req->error = sdiob_aic8800_bt_load(sc);
	} else
		req->error = ENXIO;
	sc->recovering = false;
	cam_periph_release_locked(periph);
	xpt_path_unlock(path);
	goto free_path;

out:
	xpt_path_unlock(path);
	bus_topo_unlock();
free_path:
	xpt_free_ccb(ccb);
	xpt_free_path(path);
}

static int
sdiob_recovery_sysctl(SYSCTL_HANDLER_ARGS)
{
	struct sdiob_reset_request *request;
	struct task task;
	sbintime_t deadline;
	int bus, error;

	bus = -1;
	error = sysctl_handle_int(oidp, &bus, 0, req);
	if (error != 0 || req->newptr == NULL)
		return (error);
	if (bus < 0 || (int)(path_id_t)bus != bus ||
	    (path_id_t)bus == CAM_BUS_WILDCARD)
		return (EINVAL);

	/* Reject a competing operation before it can queue behind us. */
	request = malloc(sizeof(*request), M_DEVBUF, M_WAITOK | M_ZERO);
	request->bus = bus;
	request->error = EIO;
	mtx_lock(&sdiob_request_mtx);
	if (sdiob_request_find(bus) != NULL) {
		mtx_unlock(&sdiob_request_mtx);
		free(request, M_DEVBUF);
		return (EBUSY);
	}
	LIST_INSERT_HEAD(&sdiob_requests, request, link);
	mtx_unlock(&sdiob_request_mtx);

	TASK_INIT(&task, 0, arg2 != 0 ? sdiob_reselect_task : sdiob_reset_task,
	    request);
	error = taskqueue_enqueue(taskqueue_sdiob, &task);
	if (error == 0) {
		taskqueue_drain(taskqueue_sdiob, &task);
		error = request->error;
	}

	mtx_lock(&sdiob_request_mtx);
	/* Discovery runs on the same worker as reset.  Wait here instead. */
	if (error == 0 && arg2 == 0) {
		deadline = sbinuptime() + 15 * SBT_1S;
		while (request->state != SDIOB_DONE) {
			if (sbinuptime() >= deadline) {
				/* Late discovery owns the request from now on. */
				request->abandoned = true;
				mtx_unlock(&sdiob_request_mtx);
				return (ETIMEDOUT);
			}
			msleep_sbt(request, &sdiob_request_mtx, PWAIT,
			    "sdioscan", deadline, 0, C_ABSOLUTE);
		}
		error = request->result;
	}
	LIST_REMOVE(request, link);
	mtx_unlock(&sdiob_request_mtx);
	free(request, M_DEVBUF);
	return (error);
}

SYSCTL_PROC(_hw_sdiob, OID_AUTO, aic8800_bt_reset,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, NULL, 0, sdiob_recovery_sysctl,
    "I", "Reset an opted-in AIC8800D80 on the specified CAM bus");
SYSCTL_PROC(_hw_sdiob, OID_AUTO, aic8800_bt_reselect,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_MPSAFE, NULL, 1, sdiob_recovery_sysctl,
    "I", "Reselect and load firmware on an opted-in AIC8800D80 CAM bus");
#endif

static void
sdiobdiscover(void *context, int pending)
{
	struct cam_periph *periph;
	struct sdiob_softc *sc;
	int error;

	KASSERT(context != NULL, ("%s: context is NULL\n", __func__));
	periph = (struct cam_periph *)context;
	CAM_DEBUG(periph->path, CAM_DEBUG_TRACE, ("%s\n", __func__));

	/* Periph was held for us when this task was enqueued. */
	if ((periph->flags & CAM_PERIPH_INVALID) != 0) {
#ifdef AIC8800_BT
		sdiob_finish_scan(periph->softc, ENXIO);
#endif
		cam_periph_release(periph);
		return;
	}

	sc = periph->softc;
	sc->sdio_state = SDIO_STATE_INITIALIZING;

	if (sc->ccb == NULL)
		sc->ccb = xpt_alloc_ccb();

	/*
	 * Read CCCR and FBR of each function, get manufacturer and device IDs,
	 * max block size, and whatever else we deem necessary.
	 */
	cam_periph_lock(periph);
	error = sdiob_get_card_info(sc);
#ifdef AIC8800_BT
	if (error == 0 && sdiob_aic8800_bt_match(sc)) {
		error = sdiob_aic8800_bt_load(sc);
		if (error != 0 && sc->reset_request != NULL &&
		    (periph->flags & CAM_PERIPH_INVALID) == 0) {
			sc->sdio_state = SDIO_STATE_RELOAD_FAILED;
			cam_periph_unlock(periph);
			sdiob_finish_scan(sc, error);
			return;
		}
	}
#endif
	if (error == 0)
		sc->sdio_state = SDIO_STATE_READY;
	else
		sc->sdio_state = SDIO_STATE_DEAD;
	cam_periph_unlock(periph);

	if (error != 0) {
#ifdef AIC8800_BT
		sdiob_finish_scan(sc, error);
#endif
		return;
	}

	CAM_DEBUG(periph->path, CAM_DEBUG_TRACE, ("%s: num_func %d\n",
	    __func__, sc->cardinfo.num_funcs));

	/*
	 * Now CAM portion of the driver has been initialized and
	 * we know VID/PID of all the functions on the card.
	 * Time to hook into the newbus.
	 */
	error = sdio_newbus_sim_add(sc);
	if (error != 0)
		sc->nb_state = NB_STATE_DEAD;
#ifdef AIC8800_BT
	if (sdiob_aic8800_bt_match(sc)) {
		if (error != 0)
			xpt_print(periph->path,
			    "AIC8800D80 SDIO publication failed: %d\n", error);
		else
			xpt_print(periph->path, "AIC8800D80 SDIO published\n");
	}
	sdiob_finish_scan(sc, error);
#endif

	return;
}

/* Called at the end of cam_periph_alloc() for us to finish allocation. */
static cam_status
sdiobregister(struct cam_periph *periph, void *arg)
{
	struct sdiob_softc *sc;
	int error;

	CAM_DEBUG(periph->path, CAM_DEBUG_TRACE, ("%s: arg %p\n", __func__, arg));
	if (arg == NULL) {
		printf("%s: no getdev CCB, can't register device pariph %p\n",
		    __func__, periph);
		return(CAM_REQ_CMP_ERR);
	}
	if (xpt_path_sim_device(periph->path) == NULL) {
		printf("%s: no device_t for sim %p\n", __func__, periph->sim);
		return(CAM_REQ_CMP_ERR);
	}

	sc = (struct sdiob_softc *) malloc(sizeof(*sc), M_DEVBUF,
	    M_NOWAIT|M_ZERO);
	if (sc == NULL) {
		printf("%s: unable to allocate sc\n", __func__);
		return (CAM_REQ_CMP_ERR);
	}
	sc->sdio_state = SDIO_STATE_DEAD;
	sc->nb_state = NB_STATE_DEAD;
	TASK_INIT(&sc->discover_task, 0, sdiobdiscover, periph);

	/* Refcount until we are setup.  Can't block. */
	error = cam_periph_hold(periph, PRIBIO);
	if (error != 0) {
		printf("%s: lost periph during registration!\n", __func__);
		free(sc, M_DEVBUF);
		return(CAM_REQ_CMP_ERR);
	}
	periph->softc = sc;
	sc->periph = periph;
#ifdef AIC8800_BT
	sdiob_claim_scan(sc);
#endif
	cam_periph_unlock(periph);

	error = taskqueue_enqueue(taskqueue_sdiob, &sc->discover_task);

	if (error != 0) {
#ifdef AIC8800_BT
		sdiob_finish_scan(sc, error);
#endif
		cam_periph_lock(periph);
		cam_periph_unhold(periph);
		periph->softc = NULL;
		free(sc, M_DEVBUF);
		return (CAM_REQ_CMP_ERR);
	}
	cam_periph_lock(periph);
	/* Discovery uses its own CCB and needs no scheduled start. */

	return (CAM_REQ_CMP);
}

static void
sdioboninvalidate(struct cam_periph *periph)
{

	CAM_DEBUG(periph->path, CAM_DEBUG_TRACE, ("%s:\n", __func__));

	return;
}

static void
sdiobcleanup(struct cam_periph *periph)
{
	struct sdiob_softc *sc = periph->softc;

	CAM_DEBUG(periph->path, CAM_DEBUG_TRACE, ("%s:\n", __func__));

	if (sc->ccb != NULL)
		xpt_free_ccb(sc->ccb);
	periph->softc = NULL;
	free(sc, M_DEVBUF);
}

static void
sdiobstart(struct cam_periph *periph, union ccb *ccb)
{

	CAM_DEBUG(periph->path, CAM_DEBUG_TRACE, ("%s: ccb %p\n", __func__, ccb));

	xpt_release_ccb(ccb);
}

static void
sdiobasync(void *softc, uint32_t code, struct cam_path *path, void *arg)
{
	struct cam_periph *periph;
	struct ccb_getdev *cgd;
	cam_status status;

	periph = (struct cam_periph *)softc;

	CAM_DEBUG(path, CAM_DEBUG_TRACE, ("%s(code=%d)\n", __func__, code));
	switch (code) {
	case AC_FOUND_DEVICE:
		if (arg == NULL)
			break;
		cgd = (struct ccb_getdev *)arg;
		if (cgd->protocol != PROTO_MMCSD)
			break;

		/* We do not support SD memory (Combo) Cards. */
		if ((path->device->mmc_ident_data.card_features &
		    CARD_FEATURE_MEMORY)) {
			CAM_DEBUG(path, CAM_DEBUG_TRACE,
			     ("Memory card, not interested\n"));
#ifdef AIC8800_BT
			sdiob_registration_failed(path);
#endif
			break;
		}

		/*
		 * Allocate a peripheral instance for this device which starts
		 * the probe process.
		 */
		status = cam_periph_alloc(sdiobregister, sdioboninvalidate,
		    sdiobcleanup, sdiobstart, SDIOB_NAME_S, CAM_PERIPH_BIO, path,
		    sdiobasync, AC_FOUND_DEVICE, cgd);
#ifdef AIC8800_BT
		if (status != CAM_REQ_CMP && status != CAM_REQ_INPROG &&
		    status != CAM_REQ_INVALID)
			sdiob_registration_failed(path);
#endif
		if (status != CAM_REQ_CMP && status != CAM_REQ_INPROG)
			CAM_DEBUG(path, CAM_DEBUG_PERIPH,
			     ("%s: Unable to attach to new device due to "
			     "status %#02x\n", __func__, status));
		break;
	default:
		CAM_DEBUG(path, CAM_DEBUG_PERIPH,
		     ("%s: cannot handle async code %#02x\n", __func__, code));
		cam_periph_async(periph, code, path, arg);
		break;
	}
}

static void
sdiobinit(void)
{
	cam_status status;

	/*
	 * Register for new device notification.  We will be notified for all
	 * already existing ones.
	 */
	status = xpt_register_async(AC_FOUND_DEVICE, sdiobasync, NULL, NULL);
	if (status != CAM_REQ_CMP)
		printf("%s: Failed to attach async callback, statux %#02x",
		    __func__, status);
}

/* This function will allow unloading the KLD. */
static int
sdiobdeinit(void)
{

	return (EOPNOTSUPP);
}

static struct periph_driver sdiobdriver =
{
	.init =		sdiobinit,
	.driver_name =	SDIOB_NAME_S,
	.units =	TAILQ_HEAD_INITIALIZER(sdiobdriver.units),
	.generation =	0,
	.flags =	0,
	.deinit =	sdiobdeinit,
};

PERIPHDRIVER_DECLARE(SDIOB_NAME, sdiobdriver);
MODULE_VERSION(SDIOB_NAME, 1);

#ifdef AIC8800_BT
MODULE_DEPEND(SDIOB_NAME, firmware, 1, 1, 1);
#endif
