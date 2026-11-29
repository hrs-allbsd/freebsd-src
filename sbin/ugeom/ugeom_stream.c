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
#include <libgeom.h>
#include <libutil.h>
#include <limits.h>
#include <paths.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <libxo/xo.h>

#include <geom/nop/g_nop.h>
#include <geom/vdisk/g_vdisk.h>
#include <geom/vdisk/vmdk_format.h>
#include <geom/vdisk/vmdk_stream.h>

#include "core/geom.h"
#include "misc/subr.h"
#include <lib/libugeom/ugeom.h>
#include "ugeom_cli.h"

#define	STREAM_BUFFER_SIZE	(1024 * 1024)
#define	SPARSE_BLOCK_SIZE	4096
#define	NOP_OPTSTRING_SIZE	(2 * G_OPT_MAX + 1)

extern struct g_command gnop_class_commands[];

static const char child_options[] = "+p:";
static const char vdisk_options[] = "+p:S:y";

static void
nop_optstring(char *optstring)
{
	const struct g_option *option;

	/* Each class option of gnop create takes a number or string. */
	*optstring++ = '+';
	for (option = gnop_class_commands[0].gc_options; option->go_name != NULL;
	    option++) {
		*optstring++ = option->go_char;
		*optstring++ = ':';
	}
	*optstring = '\0';
}

bool
ugeom_stream_inspect(int argc, char **argv)
{
	char nop_options[NOP_OPTSTRING_SIZE];
	const char *options;
	int ch, saved_opterr;
	bool inspect;

	/* Identify the output mode before opening the backing provider. */
	saved_opterr = opterr;
	opterr = 0;
	inspect = false;
	nop_optstring(nop_options);
	for (argc--, argv++; argc > 0; argc -= optind, argv += optind) {
		if (strcasecmp(argv[0], "inspect") == 0) {
			if (argc != 1)
				errx(1, "inspect must be the final stream step");
			inspect = true;
			break;
		}
		options = strcasecmp(argv[0], "nop") == 0 ?
		    nop_options : strcasecmp(argv[0], "vdisk") == 0 ?
		    vdisk_options : child_options;
		optind = optreset = 1;
		while ((ch = getopt(argc, argv, options)) != -1 && ch != '?')
			continue;
		if (ch == '?')
			break;
	}
	opterr = saved_opterr;
	return (inspect);
}

static const char *
provider_name(const char *name)
{
	if (strncmp(name, _PATH_DEV, sizeof(_PATH_DEV) - 1) == 0)
		return (name + sizeof(_PATH_DEV) - 1);
	return (name);
}

static char *
find_child(const char *parent, const char *class_name, const char *child)
{
	struct gmesh mesh;
	struct gclass *class;
	struct ggeom *geom;
	struct gconsumer *consumer;
	struct gprovider *provider;
	const char *match;
	char *name, *xml;
	int error;

	xml = ugeom_getxml();
	if (xml == NULL)
		err(1, "read GEOM topology");
	error = geom_xml2tree(&mesh, xml);
	free(xml);
	if (error != 0)
		errc(1, error, "parse GEOM topology");

	match = NULL;
	LIST_FOREACH(class, &mesh.lg_class, lg_class) {
		if (strcasecmp(class->lg_name, class_name) != 0)
			continue;
		LIST_FOREACH(geom, &class->lg_geom, lg_geom) {
			LIST_FOREACH(consumer, &geom->lg_consumer, lg_consumer) {
				if (consumer->lg_provider != NULL &&
				    strcmp(consumer->lg_provider->lg_name,
				    parent) == 0)
					break;
			}
			if (consumer == NULL)
				continue;
			LIST_FOREACH(provider, &geom->lg_provider, lg_provider) {
				if (child != NULL &&
				    strcmp(provider->lg_name, child) != 0)
					continue;
				if (match != NULL)
					errx(1, "%s has multiple %s children; "
					    "specify %s -p provider",
					    parent, class_name, class_name);
				match = provider->lg_name;
			}
		}
	}
	if (match == NULL)
		errx(1, "%s has no matching %s child provider", parent,
		    class_name);
	name = strdup(match);
	geom_deletetree(&mesh);
	if (name == NULL)
		err(1, "strdup");
	return (name);
}

static char *
select_child(const char *parent, int argc, char **argv)
{
	const char *child;
	int ch;

	child = NULL;
	while ((ch = getopt(argc, argv, child_options)) != -1) {
		if (ch != 'p' || child != NULL || optarg[0] == '\0')
			errx(1, "usage: %s [-p provider]", argv[0]);
		child = provider_name(optarg);
	}
	return (find_child(parent, argv[0], child));
}

static char *
stack_nop(const char *parent, int argc, char **argv)
{
	const struct g_option *options;
	struct gctl_req *req;
	const char *message, *prefix;
	char *name, optstring[NOP_OPTSTRING_SIZE];
	intmax_t values[G_OPT_MAX];
	int64_t number;
	uint32_t version = G_NOP_VERSION;
	int ch, i, nargs = 1;

	req = gctl_get_handle();
	gctl_ro_param(req, "class", -1, G_NOP_CLASS_NAME);
	gctl_ro_param(req, "verb", -1, "create");
	gctl_ro_param(req, "version", sizeof(version), &version);
	gctl_ro_param(req, "nargs", sizeof(nargs), &nargs);
	gctl_ro_param(req, "arg0", -1, parent);

	options = gnop_class_commands[0].gc_options;
	nop_optstring(optstring);

	prefix = parent;
	while ((ch = getopt(argc, argv, optstring)) != -1) {
		if (ch == '?')
			errx(1, "invalid option for NOP");
		for (i = 0; options[i].go_char != ch; i++)
			continue;
		if (gctl_has_param(req, options[i].go_name))
			errx(1, "NOP option -%c specified twice", ch);
		if (G_OPT_TYPE(&options[i]) == G_TYPE_STRING) {
			gctl_ro_param(req, options[i].go_name, -1, optarg);
			if (ch == 'Z')
				prefix = optarg;
		} else {
			if (expand_number(optarg, &number) == -1 ||
			    (ch == 'd' && number > UINT_MAX))
				errx(1, "invalid NOP option -%c value '%s'",
				    ch, optarg);
			values[i] = number;
			gctl_ro_param(req, options[i].go_name,
			    sizeof(values[i]), &values[i]);
		}
	}

	if (asprintf(&name, "%s%s", prefix, G_NOP_SUFFIX) < 0)
		err(1, "asprintf");
	message = gctl_issue(req);
	if (message != NULL)
		errx(1, "create NOP on %s: %s", parent, message);
	gctl_free(req);
	return (name);
}

static char *
stack_vdisk(const char *parent, int argc, char **argv, bool writing)
{
	struct gctl_req *req;
	const char *child, *message;
	int64_t number;
	intmax_t sectorsize;
	uint32_t version = G_VDISK_VERSION;
	int ch, nargs = 1, testmode = 0;

	child = NULL;
	sectorsize = 0;
	while ((ch = getopt(argc, argv, vdisk_options)) != -1) {
		switch (ch) {
		case 'p':
			if (child != NULL || optarg[0] == '\0')
				errx(1, "specify one VDISK child provider");
			child = provider_name(optarg);
			break;
		case 'S':
			if (sectorsize != 0 || expand_number(optarg, &number) == -1 ||
			    (number != 512 && number != 4096))
				errx(1, "specify one VDISK sector size of 512 or 4096");
			sectorsize = number;
			break;
		case 'y':
			if (!writing)
				errx(1, "vdisk -y requires stream -w");
			testmode = 1;
			break;
		default:
			errx(1, "usage: vdisk [-S sectorsize] [-p provider] [-y]");
		}
	}

	req = gctl_get_handle();
	gctl_ro_param(req, "class", -1, G_VDISK_CLASS_NAME);
	gctl_ro_param(req, "verb", -1, "attach");
	gctl_ro_param(req, "version", sizeof(version), &version);
	gctl_ro_param(req, "nargs", sizeof(nargs), &nargs);
	gctl_ro_param(req, "arg0", -1, parent);
	if (sectorsize != 0)
		gctl_ro_param(req, "sectorsize", sizeof(sectorsize), &sectorsize);
	if (testmode != 0)
		gctl_ro_param(req, "testmode", sizeof(testmode), &testmode);
	message = gctl_issue(req);
	if (message != NULL)
		errx(1, "attach VDISK on %s: %s", parent, message);
	gctl_free(req);
	return (find_child(parent, argv[0], child));
}

static size_t
read_input(int fd, const char *source, void *buf, size_t count)
{
	ssize_t len;
	size_t used;

	for (used = 0; used < count; used += len) {
		do {
			len = read(fd, (char *)buf + used, count - used);
		} while (len < 0 && errno == EINTR);
		if (len < 0)
			err(1, "read %s", source);
		if (len == 0)
			break;
	}
	return (used);
}

static int
open_input(const char *path)
{
	struct stat st;
	int fd;

	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0 || fstat(fd, &st) < 0)
		err(1, "%s", path);
	/* The writable backing image is already locked exclusively. */
	if (S_ISREG(st.st_mode) && flock(fd, LOCK_SH | LOCK_NB) < 0)
		err(1, "%s", path);
	return (fd);
}

static int
open_output(const char *path)
{
	struct stat st;
	int fd;

	fd = open(path, O_WRONLY | O_CREAT | O_CLOEXEC, 0666);
	if (fd < 0 || fstat(fd, &st) < 0)
		err(1, "%s", path);
	/*
	 * The regular-file backend holds a lock on its image.  Take an
	 * exclusive lock before truncating, including through an alias.
	 */
	if (S_ISREG(st.st_mode) &&
	    (flock(fd, LOCK_EX | LOCK_NB) < 0 || ftruncate(fd, 0) < 0))
		err(1, "%s", path);
	return (fd);
}

static void
write_output(int fd, const char *target, const void *buf, size_t count)
{
	ssize_t len;
	size_t used;

	for (used = 0; used < count; used += len) {
		do {
			len = write(fd, (const char *)buf + used, count - used);
		} while (len < 0 && errno == EINTR);
		if (len < 0)
			err(1, "write %s", target);
		if (len == 0)
			errc(1, EIO, "write %s", target);
	}
}

static bool
sparse_output(int fd)
{
	struct stat st;
	int flags;

	/* Skipped writes must land in empty space. */
	if (fstat(fd, &st) < 0 || !S_ISREG(st.st_mode) || st.st_size != 0)
		return (false);
	flags = fcntl(fd, F_GETFL);
	return (flags >= 0 && (flags & O_APPEND) == 0 &&
	    lseek(fd, 0, SEEK_CUR) == 0);
}

static void
write_sparse_output(int fd, const char *target, const void *buf, size_t count,
    off_t offset)
{
	static const char zeros[SPARSE_BLOCK_SIZE];
	const char *bytes;
	size_t pos, size, start;

	bytes = buf;
	/* Only write runs of blocks containing nonzero bytes. */
	for (start = pos = 0; ; pos += size) {
		size = MIN(sizeof(zeros), count - pos);
		if (size != 0 && memcmp(bytes + pos, zeros, size) != 0)
			continue;
		if (start < pos) {
			if (lseek(fd, offset + (off_t)start, SEEK_SET) < 0)
				err(1, "seek %s", target);
			write_output(fd, target, bytes + start, pos - start);
		}
		if (size == 0)
			break;
		start = pos + size;
	}
}

struct vmdk_export {
	const char	*provider;
	const char	*target;
	off_t		offset;
	int		fd;
};

static int
read_vmdk_source(void *arg, uint64_t offset, void *buf, size_t len)
{
	const struct vmdk_export *export = arg;

	return (ugeom_read(export->provider, export->offset + offset, buf,
	    len));
}

static int
write_vmdk_output(void *arg, const void *buf, size_t len)
{
	const struct vmdk_export *export = arg;

	write_output(export->fd, export->target, buf, len);
	return (0);
}

int
ugeom_cli_stream(int argc, char **argv, bool writing, bool inspect,
    off_t offset, off_t length, int fd, const char *path, bool vmdks,
    bool pad, const struct ugeom_open_options *options)
{
	struct ugeom_provider_info info;
	char *current, *next;
	const char *step, *target;
	off_t mediasize, output_size, remaining;
	unsigned int sectorsize;
	size_t chunk, count, tail, used;
	bool sparse;
	int error;
	void *buffer;

	current = strdup(provider_name(argv[0]));
	if (current == NULL)
		err(1, "strdup");
	argc--;
	argv++;
	while (argc > 0) {
		step = argv[0];
		if (step[0] == '\0' || step[0] == '-' || strchr(step, ':') != NULL)
			errx(1, "invalid GEOM layer name '%s'", step);
		optind = optreset = 1;
		if (strcasecmp(step, "nop") == 0)
			next = stack_nop(current, argc, argv);
		else if (strcasecmp(step, "vdisk") == 0)
			next = stack_vdisk(current, argc, argv, writing);
		else
			next = select_child(current, argc, argv);
		free(current);
		current = next;
		argc -= optind;
		argv += optind;
	}

	error = ugeom_get_provider_info(current, &info);
	if (error != 0)
		errc(1, error, "%s", current);
	mediasize = info.mediasize;
	sectorsize = info.sectorsize;
	if (inspect) {
		FILE *fp;

		fp = fdopen(fd, "w");
		if (fp == NULL)
			err(1, "standard output");
		xo_set_file(fp);
		if (xo_open_container("provider") < 0 ||
		    xo_emit("{Lcw:Name}{:name}\n"
		    "{Lcw:Mediasize}{:mediasize/%jd}\n"
		    "{Lcw:Sectorsize}{:sectorsize/%u}\n",
		    current, (intmax_t)mediasize, sectorsize) < 0 ||
		    ((info.stripesize != 0 || info.stripeoffset != 0) &&
		    xo_emit("{Lcw:Stripesize}{:stripesize/%jd}\n"
		    "{Lcw:Stripeoffset}{:stripeoffset/%jd}\n",
		    (intmax_t)info.stripesize, (intmax_t)info.stripeoffset) < 0) ||
		    xo_close_container("provider") < 0 || xo_finish() < 0)
			errx(1, "write provider information to standard output");
		xo_set_file(stdout);
		if (fclose(fp) == EOF)
			err(1, "standard output");
		free(current);
		return (0);
	}
	if (sectorsize == 0 || sectorsize > STREAM_BUFFER_SIZE ||
	    offset > mediasize || offset % sectorsize != 0 ||
	    (length >= 0 && (length % sectorsize != 0 ||
	    length > mediasize - offset)) ||
	    (length < 0 && mediasize % sectorsize != 0))
		errx(1, "%s: offset and length must be sector-aligned and "
		    "within the provider", current);

	output_size = remaining = length >= 0 ? length : mediasize - offset;
	if (vmdks) {
		struct vmdk_export export = {
			.provider = current,
			.target = path != NULL ? path : "standard output",
			.offset = offset,
		};
		const struct vmdk_stream_io io = {
			.arg = &export,
			.read = read_vmdk_source,
			.write = write_vmdk_output,
		};

		unsigned int cylinders, heads, track;

		if (sectorsize != VMDK_SECTOR_SIZE || remaining == 0 ||
		    remaining > G_VDISK_CREATE_MAX_SIZE)
			errx(1, "vmdks requires 512-byte sectors and a nonempty "
			    "range of at most 2040 GiB");
		heads = options->fwheads != 0 ? options->fwheads : VMDK_CHS_HEADS;
		track = options->fwsectors != 0 ? options->fwsectors : VMDK_CHS_TRACK;
		cylinders = vmdk_chs_cylinders(remaining / VMDK_SECTOR_SIZE,
		    heads, track);
		export.fd = path != NULL ? open_output(path) : fd;
		error = vmdk_stream_encode(&io, remaining,
		    VMDK_STREAM_GRAIN_SIZE / VMDK_SECTOR_SIZE,
		    cylinders, heads, track, false);
		if (error != 0)
			errc(1, error, "export %s to %s", current, export.target);
		if (close(export.fd) < 0)
			err(1, "close %s", export.target);
		free(current);
		return (0);
	}
	chunk = STREAM_BUFFER_SIZE - STREAM_BUFFER_SIZE % sectorsize;
	buffer = malloc(chunk);
	if (buffer == NULL)
		err(1, "malloc");
	if (writing) {
		error = ugeom_can_write(current);
		if (error != 0)
			errc(1, error, "%s", current);
		target = path != NULL ? path : "standard input";
		fd = path != NULL ? open_input(path) : STDIN_FILENO;
	} else {
		target = path != NULL ? path : "standard output";
		if (path != NULL)
			fd = open_output(path);
	}
	sparse = !writing && sparse_output(fd);
	while (remaining > 0) {
		count = MIN((off_t)chunk, remaining);
		if (writing) {
			used = read_input(fd, target, buffer, count);
			tail = used % sectorsize;
			if (used < count && (length >= 0 ||
			    (tail != 0 && !pad)))
				errx(1, "short or unaligned %s at provider "
				    "offset %jd", target, (intmax_t)offset);
			if (used == 0)
				break;
			if (tail != 0) {
				memset((char *)buffer + used, 0, sectorsize - tail);
				used += sectorsize - tail;
			}
			error = ugeom_write(current, offset, buffer, used);
			count = used;
		} else {
			error = ugeom_read(current, offset, buffer, count);
			if (error == 0) {
				if (sparse)
					write_sparse_output(fd, target, buffer,
					    count, output_size - remaining);
				else
					write_output(fd, target, buffer, count);
			}
		}
		if (error != 0)
			errc(1, error, "%s at offset %jd", current,
			    (intmax_t)offset);
		remaining -= count;
		offset += count;
	}
	if (writing && length < 0 && remaining == 0 &&
	    read_input(fd, target, buffer, 1) != 0)
		errx(1, "%s exceeds the size of %s", target, current);
	if (sparse) {
		if (ftruncate(fd, output_size) < 0)
			err(1, "resize %s", target);
		/* A shell may reuse this open file description. */
		if (lseek(fd, output_size, SEEK_SET) < 0)
			err(1, "seek %s", target);
	}
	if ((!writing || path != NULL) && close(fd) < 0)
		err(1, "close %s", target);
	free(buffer);
	free(current);
	return (0);
}
