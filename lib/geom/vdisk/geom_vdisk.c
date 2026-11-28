/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/cdefs.h>

#include <stdint.h>
#include <libgeom.h>
#include <geom/vdisk/g_vdisk.h>

#include "core/geom.h"

#define	GEOM_CLASS_PREFIX	gvdisk_

uint32_t PUBSYM(lib_version) = G_LIB_VERSION;
uint32_t PUBSYM(version) = G_VDISK_VERSION;

struct g_command PUBSYM(class_commands)[] = {
	{ "attach", G_FLAG_LOADKLD, NULL, {
		{ 'w', "writable", NULL, G_TYPE_BOOL },
		G_OPT_SENTINEL
	}, "[-w] provider" },
	{ "detach", 0, NULL, G_NULL_OPTS, "provider" },
	G_CMD_SENTINEL
};
