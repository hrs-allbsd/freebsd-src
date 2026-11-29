# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

PACKAGE=	geom
LIB=		ukern
SHLIB_MAJOR=	1
SHLIBDIR?=	/lib
MK_PROFILE=	no
WARNS?=		2

.PATH: ${SRCTOP}/sys/libkern
SRCS=		ukern_compat.c ukern_taskqueue.c gsb_crc32.c
CFLAGS+=	-I${SRCTOP} -idirafter ${SRCTOP}/sys
LIBADD=		pthread sbuf

HAS_TESTS=	yes
SUBDIR.${MK_TESTS}+= tests

.include <bsd.lib.mk>
