/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 */
#ifndef _DEV_ISCSI_BOOT_H_
#define _DEV_ISCSI_BOOT_H_

/* Private loader metadata, never part of the public kernel environment. */
#define MODINFOMD_ISCSI_AUTH 0x0011
#define ISCSI_BOOT_AUTH_VERSION 2
#define ISCSI_BOOT_AUTH_SYSCTL "kern.iscsi_boot_auth"
struct iscsi_boot_auth {
	uint32_t version;
	uint32_t method; /* 0: None, 1: one-way CHAP, 2: mutual CHAP. */
	char user[256];
	char secret[256];
	char reverse_user[256];
	char reverse_secret[256];
};
#endif
