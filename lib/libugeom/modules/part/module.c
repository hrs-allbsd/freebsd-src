/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
#include <sys/module.h>

#include <errno.h>

#include "ugeom_module.h"

int g_part_usermode_event(int);
int g_part_apm_register(void);
int g_part_bsd_register(void);
int g_part_bsd64_register(void);
int g_part_ebr_register(void);
int g_part_gpt_register(void);
int g_part_ldm_register(void);
int g_part_mbr_register(void);

static int
part_modevent(int event)
{
	int error;

	if (event != MOD_LOAD)
		return (EOPNOTSUPP);
	error = g_part_usermode_event(event);
	if (error == 0)
		error = g_part_apm_register();
	if (error == 0)
		error = g_part_bsd_register();
	if (error == 0)
		error = g_part_bsd64_register();
	if (error == 0)
		error = g_part_ebr_register();
	if (error == 0)
		error = g_part_gpt_register();
	if (error == 0)
		error = g_part_ldm_register();
	if (error == 0)
		error = g_part_mbr_register();
	return (error);
}

const struct ugeom_module ugeom_module = {
	.version = UGEOM_MODULE_VERSION,
	.name = "PART",
	.modevent = part_modevent,
};
