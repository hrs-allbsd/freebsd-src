/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Hiroki Sato <hrs@FreeBSD.org>
 */

#ifndef _DEV_SDIO_SDIOB_INTERNAL_H_
#define _DEV_SDIO_SDIOB_INTERNAL_H_

#include <sys/bus.h>
#include <sys/taskqueue.h>

#include <dev/sdio/sdio_subr.h>

struct sdiob_softc {
	uint32_t			sdio_state;
#define	SDIO_STATE_DEAD			0x0001
#define	SDIO_STATE_INITIALIZING		0x0002
#define	SDIO_STATE_READY		0x0004
#define	SDIO_STATE_RELOAD_FAILED	0x0008
	uint32_t			nb_state;
#define	NB_STATE_DEAD			0x0001
#define	NB_STATE_SIM_ADDED		0x0002
#define	NB_STATE_READY			0x0004
#define	NB_STATE_REMOVING		0x0008

	/* CAM side. */
	struct card_info		cardinfo;
	struct cam_periph		*periph;
	union ccb			*ccb;
	bool				recovering;
	bool				aic_reset_required;
	struct task			discover_task;
#ifdef AIC8800_BT
	struct sdiob_reset_request	*reset_request;
#endif

	/* Newbus side. */
	device_t			dev;	/* Ourselves. */
	device_t			child[8];
};

int	sdiob_rw_direct_sc(struct sdiob_softc *, uint8_t, uint32_t, bool,
	    uint8_t *);
int	sdiob_rw_extended_cam(struct sdiob_softc *, uint8_t, uint32_t, bool,
	    uint8_t *, bool, uint32_t, uint16_t);
int	sdiob_rw_extended_sc(struct sdiob_softc *, uint8_t, uint32_t, bool,
	    uint32_t, uint8_t *, bool);

#ifdef AIC8800_BT
bool	sdiob_aic8800_bt_match(struct sdiob_softc *);
int	sdiob_aic8800_bt_load(struct sdiob_softc *);
#endif

#endif /* _DEV_SDIO_SDIOB_INTERNAL_H_ */
