/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
#include <sys/endian.h>
#include <sys/queue.h>
#include <sys/stat.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <limits.h>
#include <libgeom.h>
#include <libutil.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <libxo/xo.h>

#include <geom/vdisk/g_vdisk.h>
#include <geom/vdisk/g_vdisk_create.h>
#include <lib/libugeom/ugeom.h>
#include "ugeom_cli.h"

static void
usage(void)
{
	fprintf(stderr,
	    "usage: ugeom class path [image-options] command [args]\n"
	    "       ugeom vdisk path create -f format -s size\n"
	    "                    [-S sectorsize] [-P physical-sector-size]\n"
	    "                    [-H heads] [-T tracksize]\n"
	    "                    [-t timestamp] [-U uuid] [-y]\n"
	    "       ugeom geom path [image-options] {-t|-p provider}\n"
	    "       ugeom stream path [image-options]\n"
	    "                    [-w [-i input] [-z] | [-f vmdks] [-o output]]\n"
	    "                    [-O offset] [-n bytes]\n"
	    "                    provider [class [class-options] ...]\n"
	    "                    [inspect [--libxo options]]\n"
	    "image-options: [-E] [-H heads] [-P physical-sector-size]\n"
	    "               [-S sectorsize] [-T tracksize]\n");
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

static unsigned int
parse_geometry(const char *value, unsigned int maximum, const char *quantity)
{
	const char *error;
	long long number;

	number = strtonum(value, 1, maximum, &error);
	if (error != NULL)
		errx(1, "invalid %s '%s' (expected 1 to %u)", quantity, value,
		    maximum);
	return (number);
}

static void
close_session(void)
{
	int error;

	error = ugeom_close();
	if (error != 0)
		warnc(error, "close GEOM session");
}

static const char *
module_directory(void)
{
	const char *directory;

	directory = issetugid() ? NULL : getenv("UGEOM_MODULE_DIR");
	return (directory == NULL ? UGEOM_MODULE_DIR : directory);
}

static void
open_session(const char *path, bool writable,
    const struct ugeom_open_options *options)
{
	const char *directory, *detail;
	int error;

	directory = module_directory();
	error = ugeom_load_modules(directory);
	if (error == 0)
		error = ugeom_open_with_options(path, writable, options);
	if (error != 0) {
		detail = ugeom_module_error();
		if (detail != NULL)
			errx(1, "%s", detail);
		errc(1, error, "%s (module directory %s)", path, directory);
	}
	if (atexit(close_session) != 0)
		errx(1, "cannot register GEOM session cleanup");
}

static int
create_vdisk_image(const char *path, const char *format, intmax_t size,
    off_t backing_size, intmax_t logical, intmax_t physical, intmax_t heads,
    intmax_t track, const intmax_t *timestamp, const char *uuid, int testmode)
{
	struct gctl_req *req;
	struct stat st;
	const char *message, *slash;
	char *directory, *temporary;
	uint32_t version = G_VDISK_VERSION;
	int close_error, error, fd, nargs = 1;

	if (lstat(path, &st) == 0)
		return (EEXIST);
	if (errno != ENOENT)
		return (errno);
	slash = strrchr(path, '/');
	if (asprintf(&directory, "%.*s.ugeom.XXXXXX",
	    slash == NULL ? 0 : (int)(slash - path + 1), path) < 0)
		return (ENOMEM);
	if (mkdtemp(directory) == NULL) {
		error = errno;
		free(directory);
		return (error);
	}
	if (asprintf(&temporary, "%s/image", directory) < 0) {
		error = ENOMEM;
		goto out;
	}

	fd = open(temporary, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
	if (fd < 0) {
		error = errno;
		goto remove_file;
	}
	error = ftruncate(fd, backing_size) == -1 ? errno : 0;
	if (close(fd) == -1 && error == 0)
		error = errno;
	if (error != 0)
		goto remove_file;

	error = ugeom_load_modules(module_directory());
	if (error == 0)
		error = ugeom_open(temporary, true, VHD_SECTOR_SIZE);
	if (error != 0)
		goto remove_file;

	req = gctl_get_handle();
	if (req == NULL) {
		error = ENOMEM;
	} else {
		gctl_ro_param(req, "class", -1, G_VDISK_CLASS_NAME);
		gctl_ro_param(req, "verb", -1, "create");
		gctl_ro_param(req, "version", sizeof(version), &version);
		gctl_ro_param(req, "nargs", sizeof(nargs), &nargs);
		gctl_ro_param(req, "arg0", -1, "disk0");
		gctl_ro_param(req, "format", -1, format);
		gctl_ro_param(req, "size", sizeof(size), &size);
		if (logical != 0)
			gctl_ro_param(req, "sectorsize", sizeof(logical), &logical);
		if (physical != 0)
			gctl_ro_param(req, "physsectorsize", sizeof(physical),
			    &physical);
		if (heads != 0)
			gctl_ro_param(req, "heads", sizeof(heads), &heads);
		if (track != 0)
			gctl_ro_param(req, "track", sizeof(track), &track);
		if (timestamp != NULL)
			gctl_ro_param(req, "timestamp", sizeof(*timestamp),
			    timestamp);
		if (uuid != NULL)
			gctl_ro_param(req, "uuid", -1, uuid);
		if (testmode != 0)
			gctl_ro_param(req, "testmode", sizeof(testmode),
			    &testmode);
		message = gctl_issue(req);
		if (message != NULL) {
			warnx("%s", message);
			error = EIO;
		}
		gctl_free(req);
	}
	close_error = ugeom_close();
	if (error == 0)
		error = close_error;
	if (error == 0 && link(temporary, path) == -1)
		error = errno;
remove_file:
	if (unlink(temporary) == -1 && errno != ENOENT)
		warn("%s", temporary);
	free(temporary);
out:
	if (rmdir(directory) == -1)
		warn("%s", directory);
	free(directory);
	return (error);
}

static void
create_vdisk(const char *path, int argc, char **argv, unsigned long sector)
{
	const char *format, *uuid;
	const intmax_t *timestamp;
	intmax_t heads, logical, physical, timestamp_value, track;
	int64_t size, seconds;
	enum vdisk_format create_format;
	int ch, error, testmode;

	format = uuid = NULL;
	timestamp = NULL;
	heads = logical = physical = size = track = 0;
	testmode = 0;
	optind = optreset = 1;
	while ((ch = getopt(argc, argv, "+f:H:P:s:S:t:T:U:y")) != -1) {
		switch (ch) {
		case 'f':
			format = optarg;
			break;
		case 'H':
			heads = parse_geometry(optarg, 255, "head count");
			break;
		case 'T':
			track = parse_geometry(optarg, 63, "sectors per track");
			break;
		case 'P':
			physical = parse_geometry(optarg, 4096,
			    "VHDX physical sector size");
			break;
		case 'S':
			logical = parse_geometry(optarg, 4096,
			    "VHDX logical sector size");
			break;
		case 's':
			if (expand_number(optarg, &size) == -1)
				errx(1, "invalid virtual disk capacity: %s", optarg);
			break;
		case 't':
			if (expand_number(optarg, &seconds) == -1)
				errx(1, "invalid VHD timestamp: %s", optarg);
			timestamp_value = seconds;
			timestamp = &timestamp_value;
			break;
		case 'U':
			uuid = optarg;
			break;
		case 'y':
			testmode = 1;
			break;
		default:
			usage();
		}
	}
	if (optind != argc || format == NULL)
		usage();
	if (!g_vdisk_create_format(format, &create_format))
		errx(1, "unsupported create format: %s", format);
	if (sector != 0 && sector != VHD_SECTOR_SIZE)
		errx(1, "virtual disk creation requires 512-byte backing sectors");
	if (size <= 0 || size > (int64_t)G_VDISK_CREATE_MAX_SIZE ||
	    size % VHD_SECTOR_SIZE != 0)
		errx(1, "invalid virtual disk capacity");
	if (logical != 0 || physical != 0) {
		if (create_format != VDISK_VHDX)
			errx(1, "sector size options require VHDX creation");
		if (!g_vdisk_vhdx_sectors(logical != 0 ? logical : 512,
		    physical != 0 ? physical : logical))
			errx(1, "use 512 or 4096 bytes for VHDX sector sizes "
			    "with physical at least logical");
	}
	if (logical != 0 && size % logical != 0)
		errx(1, "virtual disk capacity must be a multiple of the "
		    "logical sector size");
	if ((heads != 0 || track != 0) && !g_vdisk_create_has_chs(create_format))
		errx(1, "CHS options require VHD or VMDK creation");
	if (testmode != 0 && g_vdisk_create_testmode_version(create_format) == 0)
		errx(1, "test mode requires VHD, VHDX, or VMDK creation");
	error = create_vdisk_image(path, format, size,
	    g_vdisk_create_size(size, create_format, logical != 0 ? logical : 512),
	    logical, physical, heads, track, timestamp, uuid, testmode);
	if (error != 0)
		errc(1, error, "%s", path);
}

int
main(int argc, char **argv)
{
	struct ugeom_open_options options = { 0 };
	const char *input_path, *output_path, *path;
	char geom_name[] = "geom";
	char *command, *end;
	off_t length, offset;
	unsigned long size;
	bool geom, inspect, pad, stream, vmdks, writable;
	int argind, ch, error, output;

	argc = xo_parse_args(argc, argv);
	if (argc < 0)
		return (EXIT_FAILURE);

	input_path = output_path = NULL;
	length = -1;
	offset = -1;
	pad = vmdks = writable = false;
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
		    stream ? "+Ef:H:i:n:o:O:P:S:T:wz" :
		    geom ? "+EH:P:S:T:hp:t" : "+EH:P:S:T:");
		if (ch == -1) {
			argind = optind;
			break;
		}
		/* Let geom(8) parse its own arguments from this point. */
		if (ch == 'h' || ch == 'p' || ch == 't')
			break;
		switch (ch) {
		case 'E':
			options.flags |= UGEOM_OPEN_EBR;
			break;
		case 'f':
			if (strcmp(optarg, "vmdks") != 0)
				errx(1, "unsupported stream output format: %s", optarg);
			vmdks = true;
			break;
		case 'H':
			options.fwheads = parse_geometry(optarg, 255, "head count");
			break;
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
		case 'P':
			options.physical_sectorsize = parse_geometry(optarg,
			    1U << 31, "physical sector size");
			if (options.physical_sectorsize < 512 ||
			    !powerof2(options.physical_sectorsize))
				errx(1, "physical sector size must be a power of "
				    "two of at least 512 bytes");
			options.flags |= UGEOM_OPEN_PHYSECTORSIZE;
			break;
		case 'S':
			errno = 0;
			size = strtoul(optarg, &end, 10);
			if (errno != 0 || end == optarg || *end != '\0' ||
			    size < 512 || size > 4096 || (size & (size - 1)) != 0)
				usage();
			options.sectorsize = size;
			break;
		case 'T':
			options.fwsectors = parse_geometry(optarg, 63,
			    "sectors per track");
			break;
		case 'w':
			writable = true;
			break;
		case 'z':
			pad = true;
			break;
		default:
			usage();
		}
	}
	argc -= argind;
	argv += argind;
	if (argc == 0)
		usage();
	if (strcasecmp(command, "vdisk") == 0 &&
	    strcmp(argv[0], "create") == 0) {
		if (options.flags != 0 || options.fwheads != 0 ||
		    options.fwsectors != 0)
			usage();
		create_vdisk(path, argc, argv, options.sectorsize);
		return (EXIT_SUCCESS);
	}
	inspect = stream && ugeom_stream_inspect(argc, argv);
	if (vmdks && (inspect || writable))
		errx(1, "-f cannot be combined with -w or inspect");
	if (inspect) {
		if (writable || input_path != NULL || output_path != NULL ||
		    offset >= 0 || length >= 0)
			errx(1, "inspect cannot be combined with "
			    "-w, -i, -o, -O, or -n");
		argv[--argc] = NULL;
	}
	if (pad && (!writable || length >= 0))
		errx(1, "-z requires -w and cannot be combined with -n");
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
	open_session(path, writable, &options);
	if (stream) {
		error = ugeom_cli_stream(argc, argv, writable, inspect, offset,
		    length, output, writable ? input_path : output_path, vmdks,
		    pad, &options);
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
