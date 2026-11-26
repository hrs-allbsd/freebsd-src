# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

.include <bsd.init.mk>
.include "classes.mk"

SUBDIR=		${UGEOM_CLASSES}
SUBDIR_PARALLEL=

DIRS=		UGEOMDIR
UGEOMDIR=	/lib/ugeom
UGEOMDIRPACKAGE= geom
.if ${MK_DEBUG_FILES} != "no"
DIRS+=		UGEOMDEBUGDIR
UGEOMDEBUGDIR=	${DEBUGDIR}${UGEOMDIR}
UGEOMDEBUGDIRPACKAGE= geom
.endif

.include <bsd.dirs.mk>
.include <bsd.subdir.mk>

.for class in ${SUBDIR}
realinstall_subdir_${DIRPRFX}${class}: installdirs
.endfor
