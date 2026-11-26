/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _UGEOM_MODULE_H_
#define	_UGEOM_MODULE_H_

#define	UGEOM_MODULE_VERSION	1
#define	UGEOM_MODULE_WRITABLE	0x01

/*
 * An engine module exports ugeom_module. The GEOM structures and functions
 * used by load() are private and must come from the same FreeBSD source tree.
 * shutdown(), if supplied, stops class workers before provider teardown.
 */
struct ugeom_module {
	unsigned int version;
	const char *name;
	unsigned int flags;
	int (*load)(void);
	void (*shutdown)(void);
};

extern const struct ugeom_module ugeom_module;

#endif
