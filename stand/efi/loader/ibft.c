/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 */
#include <stand.h>
#include <sys/linker.h>
#include <bootstrap.h>
#include <efi.h>
#include <acpi.h>
#include "ibft.h"

static int detected;
static struct iscsi_boot_auth boot_auth;

static int
number(const char *key, unsigned value)
{
	char buf[24];

	snprintf(buf, sizeof(buf), "%u", value);
	return (setenv(key, buf, 1));
}

void
efi_ibft_detect(void)
{
	ACPI_TABLE_HEADER *table;
	struct ibft_config c;
	int error;

	table = efi_acpi_find_table((uint8_t *)"iBFT");
	if (table == NULL)
		return;
	error = ibft_decode(table, table->Length, &c);
	if (error != 0) {
		printf("iBFT: invalid or unsupported boot configuration (%d)\n", error);
		return;
	}
	/* Publish the commit marker only when every field has been exported. */
	if (setenv("iscsi.boot.initiator", c.initiator, 1) != 0 ||
	    setenv("iscsi.boot.target", c.target, 1) != 0 ||
	    setenv("iscsi.boot.address", c.address, 1) != 0 ||
	    setenv("iscsi.boot.gateway", c.gateway, 1) != 0 ||
	    setenv("iscsi.boot.portal", c.portal, 1) != 0 ||
	    setenv("iscsi.boot.mac", c.mac, 1) != 0 ||
	    setenv("iscsi.boot.lun", c.lun, 1) != 0 ||
	    number("iscsi.boot.prefix", c.prefix) != 0 ||
	    number("iscsi.boot.port", c.port) != 0 ||
	    number("iscsi.boot.vlan", c.vlan) != 0)
		return;
	boot_auth = c.auth;
	explicit_bzero(&c.auth, sizeof(c.auth));
	if (setenv("iscsi.boot.present", "1", 1) == 0)
		detected = 1;
}

int
efi_ibft_prepare(void)
{
	const char *enable, *root;
	char *end;
	unsigned long partition;

	enable = getenv("iscsi_boot_enable");
	if (enable != NULL && strcasecmp(enable, "YES") == 0) {
		if (!detected) {
			printf("iBFT: boot requested, but no supported iBFT was found\n");
			return (EINVAL);
		}
		root = getenv("iscsi_boot_root");
		partition = root != NULL && root[0] == 'p' ?
		    strtoul(root + 1, &end, 10) : 0;
		if (partition == 0 || partition > 128 || *end != '\0') {
			printf("iBFT: set iscsi_boot_root=p<root GPT partition number>\n");
			return (EINVAL);
		}
		struct preloaded_file *kernel = file_findfile(NULL, "elf kernel");
		if (kernel == NULL)
			kernel = file_findfile(NULL, "elf64 kernel");
		if (kernel == NULL)
			return (ENOENT);
		struct file_metadata *md = file_findmetadata(kernel, MODINFOMD_ISCSI_AUTH);
		if (md != NULL)
			memcpy(md->md_data, &boot_auth, sizeof(boot_auth));
		else {
			file_addmetadata(kernel, MODINFOMD_ISCSI_AUTH,
			    sizeof(boot_auth), &boot_auth);
			if (file_findmetadata(kernel, MODINFOMD_ISCSI_AUTH) == NULL)
				return (ENOMEM);
		}
		if (setenv("iscsi.boot.root", root, 1) != 0 ||
		    setenv("iscsi.boot.stage", "bootstrap", 1) != 0)
			return (ENOMEM);
	} else {
		unsetenv("iscsi.boot.stage");
	}
	return (0);
}
