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
		{ 'S', "sectorsize", G_VAL_OPTIONAL, G_TYPE_NUMBER },
		{ 'y', "testmode", NULL, G_TYPE_BOOL },
		G_OPT_SENTINEL
	    }, "[-S sectorsize] [-y] provider" },
	{ "create", G_FLAG_LOADKLD | G_FLAG_WRITE, NULL, {
		{ 'f', "format", NULL, G_TYPE_STRING },
		{ 's', "size", NULL, G_TYPE_NUMBER },
		{ 'S', "sectorsize", G_VAL_OPTIONAL, G_TYPE_NUMBER },
		{ 'P', "physsectorsize", G_VAL_OPTIONAL, G_TYPE_NUMBER },
		{ 'H', "heads", G_VAL_OPTIONAL, G_TYPE_NUMBER },
		{ 'T', "track", G_VAL_OPTIONAL, G_TYPE_NUMBER },
		{ 't', "timestamp", G_VAL_OPTIONAL, G_TYPE_NUMBER },
		{ 'U', "uuid", G_VAL_OPTIONAL, G_TYPE_STRING },
		{ 'y', "testmode", NULL, G_TYPE_BOOL },
		G_OPT_SENTINEL
	    }, "-f format -s size [-S sectorsize] [-P physical-sector-size] "
	        "[-H heads] [-T tracksize] [-t timestamp] [-U uuid] [-y] provider" },
	{ "detach", 0, NULL, G_NULL_OPTS, "provider" },
	G_CMD_SENTINEL
};
