# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

.include "${.CURDIR}/../module.mk"

SHLIB_NAME=	ugeom_part.so
.PATH: ${GEOM}/part
.PATH.m: ${GEOM}/part
SRCS=		module.c g_part.c g_part_apm.c g_part_bsd.c g_part_bsd64.c \
		g_part_ebr.c g_part_gpt.c g_part_ldm.c g_part_mbr.c \
		g_part_if.c g_part_if.h
LIBADD+=	sbuf util z

CLEANFILES+=	g_part_if.c g_part_if.h

.include <bsd.lib.mk>
