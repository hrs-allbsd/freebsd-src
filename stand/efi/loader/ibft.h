/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 */
#ifndef _LOADER_IBFT_H_
#define _LOADER_IBFT_H_

#include <dev/iscsi/iscsi_boot.h>

/* No pointers into firmware memory escape the decoder. */
struct ibft_config {
	char initiator[224];
	char target[224];
	char address[46];
	char gateway[46];
	char portal[46];
	char mac[18];
	char lun[17];
	struct iscsi_boot_auth auth;
	unsigned prefix;
	unsigned port;
	unsigned vlan;
};

int ibft_decode(const void *, size_t, struct ibft_config *);
void efi_ibft_detect(void);
int efi_ibft_prepare(void);
void *efi_acpi_find_table(uint8_t *);
#endif
