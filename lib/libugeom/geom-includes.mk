# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

# Use checkout GEOM headers without preferring kernel sys/ headers.
UGEOM_INCLUDE_DIR=	${.OBJDIR}/ugeom-include
CFLAGS+=		-I${UGEOM_INCLUDE_DIR}
DPSRCS+=		${UGEOM_INCLUDE_DIR}/geom
CLEANFILES+=		${UGEOM_INCLUDE_DIR}/geom

${UGEOM_INCLUDE_DIR}/geom:
	mkdir -p ${.TARGET:H}
	ln -s ${GEOM} ${.TARGET}
