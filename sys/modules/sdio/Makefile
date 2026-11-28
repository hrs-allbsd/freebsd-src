.PATH: ${.CURDIR}/../../dev/sdio

KMOD=	sdio
SRCS=	sdiob.c sdiob_aic8800_bt.c sdio_subr.c
SRCS+=	sdio_if.c
SRCS+=	device_if.h bus_if.h sdio_if.h opt_cam.h opt_aic8800_bt.h

.include <bsd.kmod.mk>
