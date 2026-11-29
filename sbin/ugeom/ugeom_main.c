/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <limits.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <libxo/xo.h>

#include <lib/libugeom/ugeom.h>
#include "ugeom_cli.h"

static void
usage(void)
{
	fprintf(stderr,
	    "usage: ugeom class path [-S sectorsize] command [args]\n"
	    "       ugeom geom path [-S sectorsize] {-t|-p provider}\n"
	    "       ugeom stream path [-S sectorsize]\n"
	    "                    [-w [-i input] | -o output] [-O offset] [-n bytes]\n"
	    "                    provider [class [class-options] ...]\n"
	    "                    [inspect [--libxo options]]\n");
	exit(1);
}

static off_t
parse_bytes(const char *value)
{
	intmax_t bytes;
	char *end;

	errno = 0;
	bytes = strtoimax(value, &end, 10);
	if (errno != 0 || end == value || *end != '\0' || bytes < 0 ||
	    bytes > OFF_MAX)
		errx(1, "invalid byte count '%s'", value);
	return ((off_t)bytes);
}

static void
close_session(void)
{
	int error;

	error = ugeom_close();
	if (error != 0)
		warnc(error, "close GEOM session");
}

static void
open_session(const char *path, bool writable, unsigned int size)
{
	const char *directory, *detail;
	int error;

	directory = issetugid() ? NULL : getenv("UGEOM_MODULE_DIR");
	if (directory == NULL)
		directory = UGEOM_MODULE_DIR;
	error = ugeom_load_modules(directory);
	if (error == 0)
		error = ugeom_open(path, writable, size);
	if (error != 0) {
		detail = ugeom_module_error();
		if (detail != NULL)
			errx(1, "%s", detail);
		errc(1, error, "%s (module directory %s)", path, directory);
	}
	if (atexit(close_session) != 0)
		errx(1, "cannot register GEOM session cleanup");
}

int
main(int argc, char **argv)
{
	const char *input_path, *output_path, *path;
	char geom_name[] = "geom";
	char *command, *end;
	off_t length, offset;
	unsigned long size;
	bool geom, inspect, stream, writable;
	int argind, ch, error, output;

	argc = xo_parse_args(argc, argv);
	if (argc < 0)
		return (EXIT_FAILURE);

	input_path = output_path = NULL;
	length = -1;
	offset = -1;
	size = 0;
	writable = false;
	if (argc < 3 || argv[1][0] == '-' || argv[2][0] == '-')
		usage();
	command = argv[1];
	path = argv[2];
	argc -= 2;
	argv += 2;
	stream = strcmp(command, "stream") == 0;
	geom = strcmp(command, "geom") == 0;
	for (;;) {
		argind = optind;
		ch = getopt(argc, argv,
		    stream ? "+i:n:o:O:S:w" : geom ? "+S:hp:t" : "+S:");
		if (ch == -1) {
			argind = optind;
			break;
		}
		/* Let geom(8) parse its own arguments from this point. */
		if (ch == 'h' || ch == 'p' || ch == 't')
			break;
		switch (ch) {
		case 'i':
			input_path = optarg;
			break;
		case 'n':
			length = parse_bytes(optarg);
			break;
		case 'o':
			output_path = optarg;
			break;
		case 'O':
			offset = parse_bytes(optarg);
			break;
		case 'S':
			errno = 0;
			size = strtoul(optarg, &end, 10);
			if (errno != 0 || end == optarg || *end != '\0' ||
			    size < 512 || size > 4096 || (size & (size - 1)) != 0)
				usage();
			break;
		case 'w':
			writable = true;
			break;
		default:
			usage();
		}
	}
	argc -= argind;
	argv += argind;
	if (argc == 0)
		usage();
	inspect = stream && ugeom_stream_inspect(argc, argv);
	if (inspect) {
		if (writable || input_path != NULL || output_path != NULL ||
		    offset >= 0 || length >= 0)
			errx(1, "inspect cannot be combined with "
			    "-w, -i, -o, -O, or -n");
		argv[--argc] = NULL;
	}
	if (input_path != NULL && !writable)
		errx(1, "-i requires -w");
	if (output_path != NULL && writable)
		errx(1, "-o cannot be combined with -w");
	if (offset < 0)
		offset = 0;
	output = -1;
	if (stream) {
		if (!writable && output_path == NULL) {
			if (!inspect && isatty(STDOUT_FILENO))
				errx(1, "standard output is a terminal. Use "
				    "-o output or redirect standard output. Use "
				    "a final inspect step for provider information");
			output = fcntl(STDOUT_FILENO, F_DUPFD_CLOEXEC, 3);
			if (output < 0)
				err(1, "save standard output");
		}
		/*
		 * GEOM classes can print during taste and teardown.
		 * Keep their diagnostics separate from the command output.
		 */
		if (dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
			err(1, "redirect GEOM diagnostics");
	}
	if (geom && argv[0][0] != '-')
		usage();

	if (!stream && !geom)
		writable = ugeom_class_writable(command, argv[0]);
	open_session(path, writable, size);
	if (stream) {
		error = ugeom_cli_stream(argc, argv, writable, inspect, offset,
		    length, output, writable ? input_path : output_path);
		if (error == 0) {
			error = ugeom_close();
			if (error != 0)
				errc(1, error, "close GEOM session");
		}
		return (error);
	}

	/*
	 * Reuse the slots consumed by the class name and session options
	 * to build the argument vector expected by geom(8).
	 */
	if (!geom) {
		*--argv = command;
		argc++;
	}
	*--argv = geom_name;
	argc++;
	setprogname("geom");
	xo_set_program("geom");
	optind = optreset = 1;
	return (ugeom_geom_main(argc, argv));
}
