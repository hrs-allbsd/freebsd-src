/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include "ugeom_module.h"

int g_part_register(void);
int g_part_gpt_register(void);

static int
part_load(void)
{
	int error;

	error = g_part_register();
	if (error == 0)
		error = g_part_gpt_register();
	return (error);
}

const struct ugeom_module ugeom_module = {
	.version = UGEOM_MODULE_VERSION,
	.name = "PART",
	.load = part_load,
};
