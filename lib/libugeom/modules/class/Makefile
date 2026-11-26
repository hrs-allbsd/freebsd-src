# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

.include "${.CURDIR}/../classes.mk"

.if defined(UGEOM_CLASS)
.include "${.CURDIR}/../module.mk"

SHLIB_NAME=	ugeom_${UGEOM_CLASS}.so
.PATH: ${.CURDIR}/../class ${UGEOM_PATH}
SRCS=		module.c ${UGEOM_SRCS}
CFLAGS+=	-DUGEOM_NAME=${UGEOM_NAME} \
		-DUGEOM_MODEVENT=g_${UGEOM_CLASS}_usermode_event
.if defined(UGEOM_FLAGS)
CFLAGS+=	-DUGEOM_FLAGS=${UGEOM_FLAGS}
.endif
LIBADD+=	pthread sbuf ${UGEOM_LIBADD}

.include <bsd.lib.mk>
.endif
