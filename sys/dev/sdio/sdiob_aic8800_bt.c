/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Hiroki Sato <hrs@FreeBSD.org>
 */

#include "opt_aic8800_bt.h"

#ifdef AIC8800_BT
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/endian.h>
#include <sys/firmware.h>
#include <sys/kernel.h>
#include <sys/malloc.h>

#include <cam/cam.h>
#include <cam/cam_ccb.h>
#include <cam/cam_periph.h>
#include <cam/cam_xpt.h>
#include <crypto/sha2/sha256.h>
#include <dev/mmc/mmcreg.h>

#include "sdiob_internal.h"

/* Private SDIO discovery code for the AIC8800D80 U02 Bluetooth mailbox. */

#define AIC8800D80_SDIO_VID	0xc8a1
#define AIC8800D80_SDIO_F1_PID	0x0082
#define AIC8800D80_SDIO_F2_PID	0x0182

#define CCCR_BUS_WIDTH_MASK	0x03

#define AIC_ID_ADDR	0x40500000u
#define AIC_BLOCK	512
#define AIC_FN		1
#define AIC_CHUNK	1024
#define AIC_MEM_READ	0x400
#define AIC_MEM_WRITE	0x402
#define AIC_BLOCK_WRITE	0x40b

/*
 * Firmware is registered by external firmware(9) modules.  Preload the
 * three images for boot-time SDIO discovery.
 */
static int aic_bt_enable;
TUNABLE_INT("hw.sdiob.aic8800_bt", &aic_bt_enable);

enum aic_image { AIC_ADID, AIC_PATCH, AIC_TABLE, AIC_IMAGE_COUNT };

static const struct {
	const char *name;
	size_t size;
	const uint8_t digest[SHA256_DIGEST_LENGTH];
} aic_images[AIC_IMAGE_COUNT] = {
	{ "fw_adid_8800d80_u02", 1708, {
		0xa5, 0x26, 0xcb, 0xd0, 0x2f, 0xcd, 0xc4, 0x95,
		0xf0, 0x49, 0xf3, 0xad, 0x6b, 0x59, 0x33, 0xcb,
		0x08, 0xcd, 0x98, 0x4b, 0x16, 0x79, 0x0c, 0x71,
		0x6a, 0x06, 0x0d, 0x58, 0x2f, 0xee, 0x1a, 0x56,
	} },
	{ "fw_patch_8800d80_u02", 28468, {
		0xbe, 0x3d, 0x13, 0xe5, 0xcf, 0x1a, 0xdb, 0x18,
		0xa5, 0x7d, 0xc8, 0x29, 0xda, 0x34, 0xf6, 0xbf,
		0x94, 0x50, 0xac, 0xe5, 0xc9, 0x2b, 0x8d, 0x9b,
		0xaa, 0x39, 0xf5, 0x5b, 0xa3, 0x10, 0x31, 0x8f,
	} },
	{ "fw_patch_table_8800d80_u02", 23272, {
		0x6f, 0xb9, 0x28, 0x4b, 0x3d, 0x1d, 0x6b, 0xa8,
		0x8e, 0x14, 0x95, 0xad, 0xce, 0x7c, 0x2d, 0xa0,
		0x2c, 0x0c, 0xc8, 0xcd, 0x0d, 0xf8, 0x3a, 0x6c,
		0xa2, 0x3c, 0x2f, 0x8a, 0x5f, 0x0d, 0x8a, 0x45,
	} },
};

static const unsigned int aic_counts[] = { 4, 2790, 49, 9, 3, 23, 8 };

static int
aic_pause(struct sdiob_softc *sc, unsigned int usec)
{

	if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
		return (ENXIO);
	/* Keep short mailbox polls at their original interval. */
	if (usec < 10000)
		DELAY(usec);
	else
		cam_periph_sleep(sc->periph, sc, 0, "aicsettle",
		    MAX(1, howmany(hz * usec, 1000000)));
	return ((sc->periph->flags & CAM_PERIPH_INVALID) != 0 ? ENXIO : 0);
}

static int
aic_rw_direct(struct sdiob_softc *sc, uint8_t fn, uint32_t reg, bool write,
    uint8_t *value)
{

	if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
		return (ENXIO);
	return (sdiob_rw_direct_sc(sc, fn, reg, write, value));
}

static int
aic_read_direct(struct sdiob_softc *sc, uint8_t fn, uint32_t reg,
    uint8_t *value)
{

	*value = 0;
	return (aic_rw_direct(sc, fn, reg, false, value));
}

static int
aic_bt_set_bus(struct sdiob_softc *sc)
{
	const uint32_t clock = 12000000;
	struct cam_periph *periph = sc->periph;
	struct ccb_trans_settings_mmc *cts;
	union ccb *ccb = sc->ccb;
	uint8_t cap, speed, width;
	int error;

	error = aic_read_direct(sc, 0, SD_IO_CCCR_CARDCAP, &cap);
	if (error != 0 || (cap & CCCR_CC_LSC) != 0)
		return (error);
	error = aic_read_direct(sc, 0, SD_IO_CCCR_SPEED, &speed);
	if (error != 0 || (speed & CCCR_SPEED_BSS_MASK) != 0)
		return (error);

	memset(ccb, 0, sizeof(*ccb));
	xpt_setup_ccb(&ccb->ccb_h, periph->path, CAM_PRIORITY_NORMAL);
	ccb->ccb_h.func_code = XPT_GET_TRAN_SETTINGS;
	xpt_action(ccb);
	if ((ccb->ccb_h.status & CAM_STATUS_MASK) != CAM_REQ_CMP)
		return (EIO);

	cts = &ccb->cts.proto_specific.mmc;
	if ((cts->host_caps & MMC_CAP_4_BIT_DATA) == 0 ||
	    cts->host_f_max < clock || cts->ios.timing != bus_timing_normal)
		return (0);

	error = aic_read_direct(sc, 0, SD_IO_CCCR_BUS_WIDTH, &width);
	if (error != 0)
		return (error);

	/* An incomplete switch can leave the card and host out of sync. */
	sc->aic_reset_required = true;
	if ((width & CCCR_BUS_WIDTH_MASK) != CCCR_BUS_WIDTH_4) {
		width &= ~CCCR_BUS_WIDTH_MASK;
		width |= CCCR_BUS_WIDTH_4;
		error = aic_rw_direct(sc, 0, SD_IO_CCCR_BUS_WIDTH, true, &width);
		if (error != 0)
			return (error);
	}

	memset(ccb, 0, sizeof(*ccb));
	xpt_setup_ccb(&ccb->ccb_h, periph->path, CAM_PRIORITY_NORMAL);
	ccb->ccb_h.func_code = XPT_MMC_SET_TRAN_SETTINGS;
	ccb->ccb_h.timeout = 1000;
	cts->ios_valid = MMC_CLK | MMC_BW;
	cts->ios.clock = clock;
	cts->ios.bus_width = bus_width_4;
	error = cam_periph_runccb(ccb, NULL, CAM_FLAG_NONE, 0, NULL);
	if (error != 0)
		return (error);
	if ((ccb->ccb_h.status & CAM_STATUS_MASK) != CAM_REQ_CMP)
		return (EIO);

	error = aic_read_direct(sc, 0, SD_IO_CCCR_BUS_WIDTH, &width);
	if (error != 0)
		return (error);
	if ((width & CCCR_BUS_WIDTH_MASK) != CCCR_BUS_WIDTH_4)
		return (EIO);
	sc->aic_reset_required = false;
	return (0);
}

static int
aic_receive(struct sdiob_softc *sc, uint16_t opcode, uint32_t address,
    bool read_request, unsigned reply_size, uint32_t *result,
    const char **stage)
{
	uint8_t *rx, value, status;
	unsigned rxlen, frame;
	int error;

	*stage = "response status";
	for (unsigned i = 0; i < 300; i++) {
		error = aic_read_direct(sc, AIC_FN, 4, &status);
		if (error != 0)
			return (error);
		if ((status & 0x7f) != 0)
			break;
		error = aic_pause(sc, 1000);
		if (error != 0)
			return (error);
	}
	rxlen = (status & 0x7f) * AIC_BLOCK;
	if ((status & 0x7f) == 120) {
		error = aic_read_direct(sc, AIC_FN, 5, &value);
		if (error != 0)
			return (error);
		rxlen = 4 * value;
	}
	if (rxlen == 0)
		return (ETIMEDOUT);
	if (rxlen < 16 + reply_size || rxlen > 4 * AIC_BLOCK)
		return (EMSGSIZE);
	if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
		return (ENXIO);
	rx = malloc(rxlen, M_DEVBUF, M_NOWAIT | M_ZERO);
	if (rx == NULL)
		return (ENOMEM);
	*stage = "response FIFO";
	error = sdiob_rw_extended_sc(sc, AIC_FN, 0x0f, false, rxlen, rx,
	    false);
	if (error == 0) {
		*stage = "response validation";
		frame = le16dec(rx);
		if (frame < 12 + reply_size || frame > rxlen - 4 ||
		    (rx[2] & 0x7f) != 0x11 || le16dec(rx + 4) != opcode + 1 ||
		    le16dec(rx + 10) < reply_size || le16dec(rx + 10) > frame - 12 ||
		    (read_request && le32dec(rx + 16) != address))
			error = EPROTO;
		else if (reply_size != 0)
			*result = le32dec(rx + (read_request ? 20 : 16));
	}
	free(rx, M_DEVBUF);
	return (error);
}

static int aic_read_config(struct sdiob_softc *, uint8_t, uint32_t,
    uint8_t *);

/* One request at a time. Stop on the first transfer or response error. */
static int
aic_command(struct sdiob_softc *sc, uint16_t opcode, uint32_t address,
    const uint8_t *data, unsigned size, uint32_t *result, const char **stage)
{
	uint8_t tx[3 * AIC_BLOCK] = {0};
	uint8_t value, crc = 0;
	unsigned args, txlen, reply_size;
	int error;

	if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
		return (ENXIO);
	if (size > AIC_CHUNK || (data != NULL && size == 0) ||
	    (opcode == AIC_MEM_WRITE && (data == NULL || size != 4)))
		return (EINVAL);
	args = data == NULL ? 4 : (opcode == AIC_MEM_WRITE ? 8 : (8 + AIC_CHUNK));
	txlen = roundup2(20 + args, AIC_BLOCK);
	reply_size = data == NULL ? 8 : (opcode == AIC_MEM_WRITE ? 0 : 4);

	*stage = "flow credits";
	for (unsigned i = 0; i < 50; i++) {
		if (opcode == AIC_MEM_READ && address == AIC_ID_ADDR)
			error = aic_read_config(sc, AIC_FN, 3, &value);
		else
			error = aic_read_direct(sc, AIC_FN, 3, &value);
		if (error != 0)
			return (error);
		if (value * sizeof(tx) >= txlen)
			break;
		error = aic_pause(sc, 1000);
		if (error != 0)
			return (error);
	}
	if (value * sizeof(tx) < txlen)
		return (ETIMEDOUT);

	le16enc(tx, 12 + args);
	tx[2] = 0x11;
	for (unsigned i = 0; i < 3; i++) {
		crc ^= tx[i];
		for (unsigned bit = 0; bit < 8; bit++)
			crc = (crc << 1) ^ ((crc & 0x80) ? 7 : 0);
	}
	tx[3] = crc;
	le16enc(tx + 8, opcode);
	le16enc(tx + 10, 1);
	le16enc(tx + 12, 100);
	le16enc(tx + 14, args);
	le32enc(tx + 16, address);
	if (data != NULL) {
		if (opcode == AIC_MEM_WRITE)
			memcpy(tx + 20, data, size);
		else {
			le32enc(tx + 20, size);
			memcpy(tx + 24, data, size);
		}
	}

	if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
		return (ENXIO);
	/*
	 * Allow the mailbox to settle before the initial chip ID request.
	 * Do not delay each firmware write.
	 */
	if (opcode == AIC_MEM_READ && address == AIC_ID_ADDR) {
		*stage = "chip ID command settle";
		error = aic_pause(sc, 20000);
		if (error != 0)
			return (error);
		*stage = "chip ID command FIFO";
	} else
		*stage = "command FIFO";
	error = sdiob_rw_extended_cam(sc, AIC_FN, 0x10, true, tx, false,
	    txlen / AIC_BLOCK, AIC_BLOCK);
	if (error != 0)
		return (error);

	return (aic_receive(sc, opcode, address, data == NULL, reply_size,
	    result, stage));
}

static int
aic_upload(struct sdiob_softc *sc, const struct firmware *fw,
    uint32_t address, const char **stage)
{
	const uint8_t *data = fw->data;
	uint32_t result;
	size_t offset, chunk;
	int error;

	for (offset = 0; offset < fw->datasize; offset += chunk) {
		chunk = MIN(AIC_CHUNK, fw->datasize - offset);
		error = aic_command(sc, AIC_BLOCK_WRITE, address + offset,
		    data + offset, chunk, &result, stage);
		if (error != 0)
			return (error);
		if (result != 0) {
			*stage = "upload acknowledgement";
			return (EIO);
		}
	}

	/* Read back the first and last words of each uploaded image. */
	for (offset = 0;; offset = fw->datasize - sizeof(result)) {
		error = aic_command(sc, AIC_MEM_READ, address + offset, NULL, 0,
		    &result, stage);
		if (error != 0)
			return (error);
		if (result != le32dec(data + offset)) {
			*stage = "upload readback";
			return (EIO);
		}
		if (offset == fw->datasize - sizeof(result))
			break;
	}
	return (0);
}

static int
aic_parse_table(const struct firmware *fw, const uint8_t **records)
{
	static const uint8_t tag[16] = "AICBT_PT_TAG";
	const uint8_t *data = fw->data;
	size_t offset, bytes;
	unsigned int count, kind;

	if (fw->datasize < sizeof(tag) ||
	    memcmp(data, tag, sizeof(tag)) != 0)
		return (EINVAL);
	offset = sizeof(tag);
	while (offset != fw->datasize) {
		if (fw->datasize - offset < 24)
			return (EINVAL);
		kind = le32dec(data + offset + 16);
		count = le32dec(data + offset + 20);
		offset += 24;
		if (kind >= nitems(aic_counts) || records[kind] != NULL ||
		    count != aic_counts[kind])
			return (EINVAL);
		bytes = count * 8;
		if (bytes > fw->datasize - offset)
			return (EINVAL);
		records[kind] = data + offset;
		offset += bytes;
	}
	for (kind = 0; kind < nitems(aic_counts); kind++)
		if (records[kind] == NULL)
			return (EINVAL);
	return (0);
}

static int
aic_apply_table(struct sdiob_softc *sc, const uint8_t **records,
    const char **stage)
{
	/* Bluetooth-only mode with a 1.5 Mbaud H:4 UART. */
	static const uint32_t mode[] = {
		1, UINT32_MAX, 0, 5, 2, 1500000, 1, 0, 0x6f2f,
	};
	const uint8_t *pair;
	uint8_t value[4];
	int error;

	/* The last record describes the firmware version. */
	for (unsigned int kind = 0; kind < nitems(aic_counts) - 1; kind++) {
		pair = records[kind];
		for (unsigned int i = 0; i < aic_counts[kind]; i++, pair += 8) {
			le32enc(value, kind == 3 ? mode[i] : le32dec(pair + 4));
			error = aic_command(sc, AIC_MEM_WRITE, le32dec(pair),
			    value, sizeof(value), NULL, stage);
			if (error != 0)
				return (error);
			/* Pace patch writes during in-place recovery. */
			if (sc->recovering) {
				cam_periph_unlock(sc->periph);
				pause_sbt("aicpace", 19 * SBT_1MS / 32,
				    0, C_PREL(1));
				cam_periph_lock(sc->periph);
				if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
					return (ENXIO);
			}
		}
		if (kind == 4)
			DELAY(100);
	}
	return (0);
}

static int
aic_read_config(struct sdiob_softc *sc, uint8_t fn, uint32_t reg,
    uint8_t *value)
{
	const struct mmc_command *cmd;
	int error;

	for (unsigned int attempt = 1;; attempt++) {
		error = aic_read_direct(sc, fn, reg, value);
		if (error == 0 || error == ENXIO || attempt == 3)
			return (error);
		cmd = &sc->ccb->mmcio.cmd;
		if (cmd->error != MMC_ERR_TIMEOUT &&
		    (cmd->error != MMC_ERR_NONE ||
		    (cmd->resp[0] & R5_COM_CRC_ERROR) == 0))
			return (error);
		error = aic_pause(sc, 20000);
		if (error != 0)
			return (error);
	}
}

static int
aic_bt_program(struct sdiob_softc *sc, const struct firmware **fw,
    const uint8_t **records, const char **stage)
{
	static const struct {
		uint16_t reg;
		uint8_t value;
	} setup[] = {
		{ 0x110, AIC_BLOCK & 0xff }, { 0x111, AIC_BLOCK >> 8 },
		{ 0xf2, 0x7f }, { 0xf0, 0x40 },
		{ 0xf8, 0 }, { 0xf1, 0 },
	};
	sbintime_t deadline;
	uint8_t saved[nitems(setup)], enable, value;
	unsigned changed = 0;
	unsigned block_size = sc->cardinfo.f[AIC_FN].cur_blksize;
	bool rollback_ok = true;
	uint32_t id;
	int error, restore;

	*stage = "read enable";
	error = aic_read_direct(sc, 0, SD_IO_CCCR_FN_ENABLE, &enable);
	if (error != 0)
		return (error);
	*stage = "enable function";
	value = enable | (1u << AIC_FN);
	error = aic_rw_direct(sc, 0, SD_IO_CCCR_FN_ENABLE, true, &value);
	if (error != 0)
		goto restore_enable;
	*stage = "wait ready";
	for (unsigned i = 0; i < 50; i++) {
		error = aic_read_direct(sc, 0, SD_IO_CCCR_FN_READY, &value);
		if (error != 0 || (value & (1u << AIC_FN)) != 0)
			break;
		error = aic_pause(sc, 1000);
		if (error != 0)
			break;
	}
	if (error == 0 && (value & (1u << AIC_FN)) == 0)
		error = ETIMEDOUT;
	if (error != 0)
		goto restore_enable;
	error = aic_pause(sc, 20000);
	if (error != 0)
		goto restore_enable;
	*stage = "snapshot FBR and common registers";
	for (unsigned i = 0; i < nitems(setup); i++) {
		error = aic_read_config(sc, 0, setup[i].reg, &saved[i]);
		if (error != 0)
			goto restore_enable;
	}

	*stage = "configure FBR and common registers";
	for (unsigned i = 0; i < nitems(setup); i++) {
		/* A timed-out write may nevertheless have reached the card. */
		changed = i + 1;
		value = setup[i].value;
		error = aic_rw_direct(sc, 0, setup[i].reg, true, &value);
		if (error != 0)
			goto restore_enable;
	}
	sc->cardinfo.f[AIC_FN].cur_blksize = AIC_BLOCK;

	*stage = "mailbox setup";
	error = aic_read_config(sc, AIC_FN, 0x07, &value);
	if (error != 0)
		goto restore_enable;
	/* A mailbox write may take effect even when its reply is lost. */
	sc->aic_reset_required = true;
	if (value != 1) {
		value = 1;
		error = aic_rw_direct(sc, AIC_FN, 0x07, true, &value);
		if (error != 0)
			goto restore_enable;
	}
	value = 7;
	error = aic_rw_direct(sc, AIC_FN, 0x00, true, &value);
	if (error != 0)
		goto restore_enable;

	*stage = "initial credit settle";
	if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0) {
		error = ENXIO;
		goto restore_enable;
	}
	/*
	 * Reading the first transmit credit immediately after mailbox
	 * setup can cause a CMD52 timeout or response CRC error.
	 * Drop the CAM path lock while waiting for the mailbox to settle.
	 */
	deadline = sbinuptime() + 5 * SBT_1MS;
	do {
		msleep_sbt(sc, xpt_path_mtx(sc->periph->path), 0,
		    "aiccredit", deadline, 0, C_ABSOLUTE);
		if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0) {
			error = ENXIO;
			goto restore_enable;
		}
	} while (sbinuptime() < deadline);

	error = aic_command(sc, AIC_MEM_READ, AIC_ID_ADDR, NULL, 0, &id, stage);
	if (error != 0)
		goto restore_enable;
	if (id != 0xfb078820) {
		*stage = "unsupported silicon ID";
		error = ENODEV;
		goto restore_enable;
	}
	error = aic_upload(sc, fw[AIC_ADID], 0x201940, stage);
	if (error == 0)
		error = aic_upload(sc, fw[AIC_PATCH], 0x1e0000, stage);
	if (error == 0)
		error = aic_apply_table(sc, records, stage);

restore_enable:
	/*
	 * Restoring the host-visible setup does not undo firmware writes.
	 * After an ambiguous transfer the module must be reset before retry.
	 */
	if (error != 0) {
		while (changed != 0) {
			unsigned int i = --changed;

			if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
				break;
			restore = aic_read_config(sc, 0, setup[i].reg, &value);
			if (restore != 0 || value != saved[i]) {
				value = saved[i];
				(void)aic_rw_direct(sc, 0, setup[i].reg, true,
				    &value);
				restore = aic_read_config(sc, 0, setup[i].reg,
				    &value);
			}
			if (restore != 0 || value != saved[i])
				rollback_ok = false;
		}
	}
	if ((sc->periph->flags & CAM_PERIPH_INVALID) != 0)
		return (ENXIO);
	value = enable;
	(void)aic_rw_direct(sc, 0, SD_IO_CCCR_FN_ENABLE, true, &value);
	restore = aic_read_config(sc, 0, SD_IO_CCCR_FN_ENABLE, &value);
	rollback_ok = rollback_ok && restore == 0 && value == enable;
	if (error != 0)
		sc->cardinfo.f[AIC_FN].cur_blksize =
		    rollback_ok ? block_size : 0;
	if (!rollback_ok) {
		sc->aic_reset_required = true;
		*stage = "restore SDIO configuration";
		return (EIO);
	}
	if (error == 0)
		sc->aic_reset_required = false;
	return (error);
}

bool
sdiob_aic8800_bt_match(struct sdiob_softc *sc)
{

	return (aic_bt_enable != 0 && sc->cardinfo.num_funcs == 3 &&
	    sc->cardinfo.f[1].vendor == AIC8800D80_SDIO_VID &&
	    sc->cardinfo.f[1].device == AIC8800D80_SDIO_F1_PID &&
	    sc->cardinfo.f[2].vendor == AIC8800D80_SDIO_VID &&
	    sc->cardinfo.f[2].device == AIC8800D80_SDIO_F2_PID);
}

int
sdiob_aic8800_bt_load(struct sdiob_softc *sc)
{
	const struct firmware *fw[AIC_IMAGE_COUNT] = { NULL };
	const uint8_t *records[nitems(aic_counts)] = { NULL };
	struct cam_periph *periph = sc->periph;
	uint8_t digest[SHA256_DIGEST_LENGTH];
	SHA256_CTX sha;
	const char *stage;
	int error = 0;

	cam_periph_assert(periph, MA_OWNED);
	error = aic_bt_set_bus(sc);
	if (error != 0) {
		xpt_print(periph->path, "AIC8800D80 SDIO bus setup: %d\n", error);
		return (error);
	}
	cam_periph_unlock(periph);
	for (unsigned int i = 0; i < nitems(fw); i++) {
		stage = aic_images[i].name;
		fw[i] = firmware_get_flags(stage, FIRMWARE_GET_NOWARN);
		if (fw[i] == NULL) {
			error = ENOENT;
			break;
		}
		if (fw[i]->datasize != aic_images[i].size) {
			error = EINVAL;
			break;
		}
		SHA256_Init(&sha);
		SHA256_Update(&sha, fw[i]->data, fw[i]->datasize);
		SHA256_Final(digest, &sha);
		if (memcmp(digest, aic_images[i].digest, sizeof(digest)) != 0) {
			error = EINVAL;
			break;
		}
	}
	if (error == 0) {
		stage = "parse patch table";
		error = aic_parse_table(fw[AIC_TABLE], records);
	}

	cam_periph_lock(periph);
	if (error == 0) {
		if ((periph->flags & CAM_PERIPH_INVALID) != 0) {
			stage = "card removal";
			error = ENXIO;
		} else {
			error = aic_bt_program(sc, fw, records, &stage);
		}
	}
	cam_periph_unlock(periph);
	for (unsigned int i = 0; i < nitems(fw); i++)
		if (fw[i] != NULL)
			firmware_put(fw[i], 0);
	cam_periph_lock(periph);
	if (error == 0 && (periph->flags & CAM_PERIPH_INVALID) != 0) {
		stage = "card removal";
		error = ENXIO;
	}
	if (error != 0)
		xpt_print(periph->path, "AIC8800D80 Bluetooth firmware: %s: %d\n",
		    stage, error);
	return (error);
}
#endif /* AIC8800_BT */
