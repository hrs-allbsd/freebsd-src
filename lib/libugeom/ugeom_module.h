/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _UGEOM_MODULE_H_
#define	_UGEOM_MODULE_H_

#define	UGEOM_MODULE_VERSION	2
#define	UGEOM_MODULE_WRITABLE	0x01
#define	UGEOM_MODULE_UNLOAD	0x02

/*
 * An engine module exports ugeom_module. The GEOM structures and functions
 * used by modevent() are private and must come from the same FreeBSD source
 * tree.  UGEOM_MODULE_UNLOAD requests MOD_UNLOAD before disk teardown.
 */
struct ugeom_module {
	unsigned int version;
	const char *name;
	unsigned int flags;
	int (*modevent)(int);
};

extern const struct ugeom_module ugeom_module;

#endif
