/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include "ugeom_module.h"

#define UGEOM_STRING(name) #name
#define UGEOM_CLASS_STRING(name) UGEOM_STRING(name)

int UGEOM_MODEVENT(int);

const struct ugeom_module ugeom_module = {
	.version = UGEOM_MODULE_VERSION,
	.name = UGEOM_CLASS_STRING(UGEOM_NAME),
#ifdef UGEOM_FLAGS
	.flags = UGEOM_FLAGS,
#endif
	.modevent = UGEOM_MODEVENT,
};
