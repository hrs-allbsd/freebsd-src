/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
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

#include <geom/nop/g_nop.h>

#include "core/geom.h"
#include "misc/subr.h"
#include <lib/libugeom/ugeom.h>
#include "ugeom_cli.h"

#define	STREAM_BUFFER_SIZE	(1024 * 1024)

extern struct g_command gnop_class_commands[];

static const char *
provider_name(const char *name)
{
	if (strncmp(name, _PATH_DEV, sizeof(_PATH_DEV) - 1) == 0)
		return (name + sizeof(_PATH_DEV) - 1);
	return (name);
}

static char *
select_child(const char *parent, int argc, char **argv)
{
	struct gmesh mesh;
	struct gclass *class;
	struct ggeom *geom;
	struct gconsumer *consumer;
	struct gprovider *provider;
	const char *class_name, *child, *match;
	char *name, *xml;
	int ch, error;

	class_name = argv[0];
	child = NULL;
	while ((ch = getopt(argc, argv, "+p:")) != -1) {
		if (ch != 'p' || child != NULL || optarg[0] == '\0')
			errx(1, "usage: %s [-p provider]", class_name);
		child = provider_name(optarg);
	}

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
stack_nop(const char *parent, int argc, char **argv)
{
	const struct g_option *options;
	struct gctl_req *req;
	const char *message, *prefix;
	char *name, optstring[2 * G_OPT_MAX + 1];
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

	/* Each class option of gnop create takes a number or string. */
	options = gnop_class_commands[0].gc_options;
	optstring[0] = '+';
	for (i = 0; options[i].go_name != NULL; i++) {
		optstring[2 * i + 1] = options[i].go_char;
		optstring[2 * i + 2] = ':';
	}
	optstring[2 * i + 1] = '\0';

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

static size_t
read_input(void *buf, size_t count)
{
	ssize_t len;
	size_t used;

	for (used = 0; used < count; used += len) {
		do {
			len = read(STDIN_FILENO, (char *)buf + used,
			    count - used);
		} while (len < 0 && errno == EINTR);
		if (len < 0)
			err(1, "read standard input");
		if (len == 0)
			break;
	}
	return (used);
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

int
ugeom_cli_stream(int argc, char **argv, bool writing, off_t offset,
    off_t length, int output, const char *output_path)
{
	char *current, *next;
	const char *step, *target;
	off_t mediasize, remaining;
	unsigned int sectorsize;
	size_t chunk, count, used;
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
		else
			next = select_child(current, argc, argv);
		free(current);
		current = next;
		argc -= optind;
		argv += optind;
	}

	error = ugeom_info(current, &mediasize, &sectorsize);
	if (error != 0)
		errc(1, error, "%s", current);
	if (sectorsize == 0 || sectorsize > STREAM_BUFFER_SIZE ||
	    offset > mediasize || offset % sectorsize != 0 ||
	    (length >= 0 && (length % sectorsize != 0 ||
	    length > mediasize - offset)) ||
	    (length < 0 && mediasize % sectorsize != 0))
		errx(1, "%s: offset and length must be sector-aligned and "
		    "within the provider", current);

	remaining = length >= 0 ? length : mediasize - offset;
	chunk = STREAM_BUFFER_SIZE - STREAM_BUFFER_SIZE % sectorsize;
	buffer = malloc(chunk);
	if (buffer == NULL)
		err(1, "malloc");
	target = output_path != NULL ? output_path : "standard output";
	if (output_path != NULL)
		output = open_output(output_path);
	while (remaining > 0) {
		count = MIN((off_t)chunk, remaining);
		if (writing) {
			used = read_input(buffer, count);
			if (used < count && (length >= 0 ||
			    used % sectorsize != 0))
				errx(1, "short or unaligned standard input at "
				    "provider offset %jd", (intmax_t)offset);
			if (used == 0)
				break;
			error = ugeom_write(current, offset, buffer, used);
			count = used;
		} else {
			error = ugeom_read(current, offset, buffer, count);
			if (error == 0)
				write_output(output, target, buffer, count);
		}
		if (error != 0)
			errc(1, error, "%s at offset %jd", current,
			    (intmax_t)offset);
		remaining -= count;
		offset += count;
	}
	if (writing && length < 0 && remaining == 0 &&
	    read_input(buffer, 1) != 0)
		errx(1, "standard input exceeds the size of %s", current);
	if (output >= 0 && close(output) < 0)
		err(1, "close %s", target);
	free(buffer);
	free(current);
	return (0);
}
