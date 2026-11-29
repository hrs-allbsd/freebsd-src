/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/param.h>
#include <sys/module.h>
#include <sys/queue.h>

#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ugeom.h"
#include "ugeom_module.h"

struct loaded_module {
	TAILQ_ENTRY(loaded_module) link;
	const struct ugeom_module *module;
	void *handle;
	bool active;
};

static TAILQ_HEAD(module_list, loaded_module) modules =
    TAILQ_HEAD_INITIALIZER(modules);
static bool starting;
static char module_error[512];

int ugeom_start_modules(bool);
int ugeom_stop_modules(void);

static int
module_file(const struct dirent *entry)
{
	static const char prefix[] = "ugeom_";
	const char *suffix;

	suffix = strrchr(entry->d_name, '.');
	return (strncmp(entry->d_name, prefix, sizeof(prefix) - 1) == 0 &&
	    suffix != NULL && suffix > entry->d_name + sizeof(prefix) - 1 &&
	    strcmp(suffix, ".so") == 0);
}

static int
load_module(struct module_list *pending, const char *directory,
    const char *name)
{
	const struct ugeom_module *module;
	struct loaded_module *entry;
	const char *detail;
	char *path;
	void *handle;
	int error;

	if (asprintf(&path, "%s/%s", directory, name) < 0)
		return (ENOMEM);
	handle = dlopen(path, RTLD_LOCAL | RTLD_NOW);
	if (handle == NULL) {
		detail = dlerror();
		error = ENOEXEC;
		goto fail;
	}
	module = dlsym(handle, "ugeom_module");
	if (module == NULL) {
		detail = "missing ugeom_module descriptor";
		error = ENOEXEC;
		goto fail;
	}
	if (module->version != UGEOM_MODULE_VERSION) {
		detail = "unsupported module version";
		error = EPROTONOSUPPORT;
		goto fail;
	}
	if (module->name == NULL || module->name[0] == '\0' ||
	    module->modevent == NULL ||
	    (module->flags & ~(UGEOM_MODULE_WRITABLE | UGEOM_MODULE_UNLOAD)) != 0) {
		detail = "invalid module descriptor";
		error = EINVAL;
		goto fail;
	}
	TAILQ_FOREACH(entry, pending, link) {
		if (strcmp(entry->module->name, module->name) == 0) {
			detail = "duplicate module name";
			error = EEXIST;
			goto fail;
		}
	}
	entry = calloc(1, sizeof(*entry));
	if (entry == NULL) {
		detail = strerror(ENOMEM);
		error = ENOMEM;
		goto fail;
	}
	entry->module = module;
	entry->handle = handle;
	TAILQ_INSERT_TAIL(pending, entry, link);
	free(path);
	return (0);
fail:
	snprintf(module_error, sizeof(module_error), "%s: %s", path, detail);
	if (handle != NULL)
		dlclose(handle);
	free(path);
	return (error);
}

const char *
ugeom_module_error(void)
{
	return (module_error[0] == '\0' ? NULL : module_error);
}

int
ugeom_load_modules(const char *directory)
{
	struct module_list pending = TAILQ_HEAD_INITIALIZER(pending);
	struct loaded_module *entry;
	struct dirent **files;
	int count, error, i;

	module_error[0] = '\0';
	if (starting || !TAILQ_EMPTY(&modules))
		return (EBUSY);
	if (directory == NULL || directory[0] == '\0')
		return (EINVAL);
	count = scandir(directory, &files, module_file, alphasort);
	if (count < 0)
		return (errno);
	error = 0;
	for (i = 0; i < count; i++) {
		if (error == 0)
			error = load_module(&pending, directory, files[i]->d_name);
		free(files[i]);
	}
	free(files);
	if (error == 0) {
		TAILQ_CONCAT(&modules, &pending, link);
	} else {
		while ((entry = TAILQ_LAST(&pending, module_list)) != NULL) {
			TAILQ_REMOVE(&pending, entry, link);
			dlclose(entry->handle);
			free(entry);
		}
	}
	return (error);
}

int
ugeom_start_modules(bool writable)
{
	struct loaded_module *entry;
	int error;

	starting = true;
	TAILQ_FOREACH(entry, &modules, link) {
		if (!writable && (entry->module->flags & UGEOM_MODULE_WRITABLE) != 0)
			continue;
		error = entry->module->modevent(MOD_LOAD);
		if (error != 0) {
			snprintf(module_error, sizeof(module_error), "%s: %s",
			    entry->module->name, strerror(error));
			return (error);
		}
		entry->active = true;
	}
	return (0);
}

int
ugeom_stop_modules(void)
{
	struct loaded_module *entry;
	int error, result;

	error = 0;
	/* Registered class and scheme definitions stay mapped until exit. */
	TAILQ_FOREACH_REVERSE(entry, &modules, module_list, link) {
		if (!entry->active ||
		    (entry->module->flags & UGEOM_MODULE_UNLOAD) == 0)
			continue;
		result = entry->module->modevent(MOD_UNLOAD);
		if (error == 0)
			error = result;
	}
	return (error);
}
