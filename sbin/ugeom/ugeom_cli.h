/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#ifndef _UGEOM_CLI_H_
#define	_UGEOM_CLI_H_

#include <sys/types.h>
#include <stdbool.h>

struct ugeom_open_options;

int	ugeom_cli_stream(int, char **, bool, bool, off_t, off_t, int,
	    const char *, bool, bool, const struct ugeom_open_options *);
bool	ugeom_stream_inspect(int, char **);
bool	ugeom_class_writable(const char *, const char *);
int	ugeom_geom_main(int, char **);

#endif
