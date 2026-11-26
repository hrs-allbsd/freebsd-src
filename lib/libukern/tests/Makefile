# SPDX-License-Identifier: BSD-2-Clause
# Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>

PACKAGE=	tests
ATF_TESTS_C=	taskqueue_test
CFLAGS+=	-I${.CURDIR}/..
LIBADD+=	pthread ukern
.if defined(LIBUKERN)
LDADD_ukern=	${LIBUKERN}
.endif

.include <bsd.test.mk>
