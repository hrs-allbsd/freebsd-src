/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 */
/* Decode the version 1 iBFT wire format without unaligned accesses. */
#ifdef IBFT_TEST
#include <sys/types.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#else
#include <stand.h>
#endif
#include "ibft.h"

#define VALID 1
#define SELECTED 2

static unsigned
u16(const unsigned char *p)
{
	return (p[0] | (p[1] << 8));
}

static const unsigned char *
block(const unsigned char *p, size_t len, unsigned off, unsigned type,
    unsigned size)
{
	if (off < 48 || off > len || size > len - off)
		return (NULL);
	if (p[off] != type || p[off + 1] != 1 ||
	    u16(p + off + 2) < size || u16(p + off + 2) > len - off)
		return (NULL);
	return (p + off);
}

static int
name(const unsigned char *p, size_t len, const unsigned char *field,
    char *dst, size_t cap)
{
	unsigned n = u16(field), off = u16(field + 2), i;

	if (n == 0 || n >= cap || off < 48 || off > len || n > len - off)
		return (EINVAL);
	/* Restrict to the unquoted iSCSI name alphabet; never emit shell syntax. */
	for (i = 0; i < n; i++) {
		unsigned char c = p[off + i];
		if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') ||
		    c == '-' || c == '.' || c == ':'))
			return (EINVAL);
	}
	memcpy(dst, p + off, n);
	dst[n] = '\0';
	return (0);
}

/* Credentials are bounded printable strings; the helper quotes them for iscsi.conf. */
static int
credential(const unsigned char *p, size_t len, const unsigned char *field,
    char *dst, size_t cap)
{
	unsigned n = u16(field), off = u16(field + 2), i;

	if (n == 0 || n >= cap || off < 48 || off > len || n > len - off)
		return (EINVAL);
	for (i = 0; i < n; i++)
		if (p[off + i] < 32 || p[off + i] > 126 || p[off + i] == '"')
			return (EINVAL);
	memcpy(dst, p + off, n);
	dst[n] = '\0';
	return (0);
}

/* iBFT uses IPv4-mapped addresses or native IPv6 in its 16-byte fields. */
static unsigned
ip_version(const unsigned char *p)
{
	static const unsigned char mapped[12] =
	    { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255, 255 };

	return (memcmp(p, mapped, sizeof(mapped)) == 0 ? 4 : 6);
}

static int
ip_address(const unsigned char *p, char *dst, unsigned version, int optional)
{
	static const unsigned char zero[16];

	if (memcmp(p, zero, sizeof(zero)) == 0) {
		if (!optional)
			return (EINVAL);
		strcpy(dst, version == 4 ? "0.0.0.0" : "::");
		return (0);
	}
	if (ip_version(p) != version)
		return (EAFNOSUPPORT);
	if (version == 4) {
		if (!optional && (p[12] == 0 || p[12] >= 224))
			return (EINVAL);
		snprintf(dst, 46, "%u.%u.%u.%u", p[12], p[13], p[14], p[15]);
	} else {
		if (p[0] == 255 ||
		    (memcmp(p, zero, 15) == 0 && p[15] == 1))
			return (EINVAL);
		/* libsa has no inet_ntop(); an uncompressed address is unambiguous. */
		snprintf(dst, 46, "%x:%x:%x:%x:%x:%x:%x:%x",
		    (p[0] << 8) | p[1], (p[2] << 8) | p[3],
		    (p[4] << 8) | p[5], (p[6] << 8) | p[7],
		    (p[8] << 8) | p[9], (p[10] << 8) | p[11],
		    (p[12] << 8) | p[13], (p[14] << 8) | p[15]);
	}
	return (0);
}

int
ibft_decode(const void *data, size_t available, struct ibft_config *out)
{
	const unsigned char *p = data, *c, *ini, *t = NULL, *nic = NULL, *b;
	struct ibft_config cfg;
	size_t len, i;
	unsigned sum = 0, selected = 0, off, version;
	int error;

	memset(out, 0, sizeof(*out));
	memset(&cfg, 0, sizeof(cfg));
	if (available < 48 || memcmp(p, "iBFT", 4) != 0 || p[8] != 1)
		return (EINVAL);
	len = (size_t)p[4] | ((size_t)p[5] << 8) |
	    ((size_t)p[6] << 16) | ((size_t)p[7] << 24);
	if (len < 48 || len > available || len > 65535)
		return (EINVAL);
	for (i = 0; i < len; i++)
		sum += p[i];
	if ((sum & 255) != 0)
		return (EINVAL);
	c = block(p, len, 48, 1, 18);
	if (c == NULL)
		return (EINVAL);
	/* Extended control blocks/multipath require a separate selection policy. */
	if (u16(c + 2) != 18 || u16(c + 6) != 0)
		return (EOPNOTSUPP);
	ini = block(p, len, u16(c + 8), 2, 74);
	if (ini == NULL || !(ini[5] & VALID))
		return (EINVAL);
	for (i = 0; i < 2; i++) {
		off = u16(c + 12 + 4 * i);
		if (off == 0)
			continue;
		b = block(p, len, off, 4, 54);
		if (b == NULL)
			return (EINVAL);
		if ((b[5] & (VALID | SELECTED)) == (VALID | SELECTED)) {
			t = b;
			selected++;
		}
	}
	if (selected != 1)
		return (EINVAL);
	for (i = 0; i < 2; i++) {
		off = u16(c + 10 + 4 * i);
		if (off == 0)
			continue;
		b = block(p, len, off, 3, 102);
		if (b == NULL)
			return (EINVAL);
		if (b[4] == t[33] && (b[5] & VALID)) {
			if (nic != NULL)
				return (EINVAL);
			nic = b;
		}
	}
	if (nic == NULL || u16(nic + 88) > 4094)
		return (EINVAL);
	version = ip_version(nic + 6);
	if (nic[22] > (version == 4 ? 32 : 128))
		return (EINVAL);
	/* RADIUS credentials cannot be resolved by this bootstrap. */
	if (t[32] > 2 || (t[5] & 12) != 0)
		return (EOPNOTSUPP);
	cfg.auth.version = ISCSI_BOOT_AUTH_VERSION;
	cfg.auth.method = t[32];
	if (cfg.auth.method != 0 &&
	    ((error = credential(p, len, t + 38, cfg.auth.user,
	    sizeof(cfg.auth.user))) != 0 ||
	    (error = credential(p, len, t + 42, cfg.auth.secret,
	    sizeof(cfg.auth.secret))) != 0))
		return (error);
	if (cfg.auth.method == 2) {
		if ((error = credential(p, len, t + 46, cfg.auth.reverse_user,
		    sizeof(cfg.auth.reverse_user))) != 0 ||
		    (error = credential(p, len, t + 50, cfg.auth.reverse_secret,
		    sizeof(cfg.auth.reverse_secret))) != 0)
			return (error);
		if (strcmp(cfg.auth.secret, cfg.auth.reverse_secret) == 0)
			return (EINVAL);
	}

	if ((error = name(p, len, ini + 70, cfg.initiator,
	    sizeof(cfg.initiator))) != 0 ||
	    (error = name(p, len, t + 34, cfg.target,
	    sizeof(cfg.target))) != 0 ||
	    (error = ip_address(nic + 6, cfg.address, version, 0)) != 0 ||
	    (error = ip_address(nic + 24, cfg.gateway, version, 1)) != 0 ||
	    (error = ip_address(t + 6, cfg.portal, version, 0)) != 0)
		return (error);
	cfg.prefix = nic[22];
	cfg.port = u16(t + 22);
	cfg.vlan = u16(nic + 88);
	if (cfg.port == 0 || (nic[90] & 1) != 0 ||
	    memcmp(nic + 90, "\0\0\0\0\0\0", 6) == 0)
		return (EINVAL);
	snprintf(cfg.mac, sizeof(cfg.mac), "%02x:%02x:%02x:%02x:%02x:%02x",
	    nic[90], nic[91], nic[92], nic[93], nic[94], nic[95]);
	for (i = 0; i < 8; i++)
		snprintf(cfg.lun + 2 * i, 3, "%02x", t[24 + i]);
	*out = cfg;
	return (0);
}
