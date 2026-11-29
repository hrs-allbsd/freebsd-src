/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _LIBUGEOM_H_
#define	_LIBUGEOM_H_

#include <sys/types.h>
#include <stdbool.h>

struct gctl_req;

struct ugeom_provider_info {
	off_t mediasize;
	off_t stripesize;
	off_t stripeoffset;
	unsigned int sectorsize;
};

#define	UGEOM_OPEN_EBR		0x01	/* Interpret the root file as EBR. */
#define	UGEOM_OPEN_PHYSECTORSIZE	0x02	/* Use physical_sectorsize. */

struct ugeom_open_options {
	unsigned int sectorsize;
	unsigned int fwheads;
	unsigned int fwsectors;
	unsigned int flags;
	/* Read only when UGEOM_OPEN_PHYSECTORSIZE is set. */
	unsigned int physical_sectorsize;
};

/*
 * One session per process. Callers serialize lifecycle, control and provider
 * operations. ugeom_open() opens and owns an fd for path on success.
 */
/* Load trusted ugeom_*.so engine modules before opening the session. */
int	ugeom_load_modules(const char *);
const char *ugeom_module_error(void);
int	ugeom_open(const char *, bool, unsigned int);
int	ugeom_open_flags(const char *, bool, unsigned int, unsigned int);
int	ugeom_open_with_options(const char *, bool,
	    const struct ugeom_open_options *);
int	ugeom_close(void);
bool	ugeom_active(void);
int	ugeom_issue(struct gctl_req *);
char	*ugeom_getxml(void);
int	ugeom_info(const char *, off_t *, unsigned int *);
int	ugeom_get_provider_info(const char *, struct ugeom_provider_info *);
int	ugeom_can_write(const char *);
int	ugeom_read(const char *, off_t, void *, size_t);
int	ugeom_write(const char *, off_t, const void *, size_t);

#endif
