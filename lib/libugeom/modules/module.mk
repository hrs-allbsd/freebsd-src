# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

UGEOM=		${SRCTOP}/lib/libugeom
GEOM=		${SRCTOP}/sys/geom

.include "${.PARSEDIR}/../geom-includes.mk"

UKERN=		${SRCTOP}/lib/libukern
.if defined(LIBUKERN)
LDADD_ukern=	${LIBUKERN}
LDFLAGS+=	-Wl,-rpath,${LIBUKERN:H}
.endif
.if defined(LIBUGEOM)
LDADD_ugeom=	${LIBUGEOM}
.endif
PACKAGE=	geom
SHLIBDIR=	/lib/ugeom
MK_PROFILE=	no
WARNS?=		2
CFLAGS+=	-Wno-sign-compare -Wno-missing-field-initializers
CFLAGS+=	-DUSERMODE -I${UGEOM} -I${.OBJDIR} -I${UKERN} -I${SRCTOP} \
		-idirafter ${SRCTOP}/sys
LIBADD+=	ugeom ukern
LDFLAGS+=	-Wl,-z,defs

AWK?=		awk

.m.c:	${SRCTOP}/sys/tools/makeobjops.awk
	${AWK} -f ${SRCTOP}/sys/tools/makeobjops.awk ${.IMPSRC} -c

.m.h:	${SRCTOP}/sys/tools/makeobjops.awk
	${AWK} -f ${SRCTOP}/sys/tools/makeobjops.awk ${.IMPSRC} -h
