/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 */
/* Monotonic, per-session recovery budget, independent of wall clock and reroot. */
#ifndef _ISCSI_BOOT_POLICY_H_
#define _ISCSI_BOOT_POLICY_H_

struct iscsi_boot_policy {
	long long start, last_reply, stable;
	int recovering;
};

#define ISCSI_BOOT_UNRESPONSIVE 1
#define ISCSI_BOOT_EXHAUSTED 2

static inline void
iscsi_boot_policy_start(struct iscsi_boot_policy *p, long long now)
{
	p->start = p->last_reply = now;
	p->stable = -1;
	p->recovering = 1;
}

/* Leave time for another attempt near a deadline; do not extend the budget. */
static inline unsigned
iscsi_boot_policy_delay(const struct iscsi_boot_policy *p, long long now,
    unsigned delay, unsigned limit, int login, int silence, int total)
{
	long long left = p->start + total - now;
	long long quiet = p->last_reply + silence - now;
	if (quiet < left)
		left = quiet;
	left = left > login ? (left - login) / 2 : 1;
	if (left < 1)
		left = 1;
	if (delay > limit)
		delay = limit;
	if (delay > left)
		delay = left;
	return (delay);
}

static inline int
iscsi_boot_policy_step(struct iscsi_boot_policy *p, long long now,
    int connected, int usable, int silence, int total)
{
	if (!p->recovering) {
		if (connected)
			return (0);
		iscsi_boot_policy_start(p, now);
	}
	if (now - p->start >= total)
		return (ISCSI_BOOT_EXHAUSTED);
	if (now - p->last_reply >= silence)
		return (ISCSI_BOOT_UNRESPONSIVE);
	/* A momentary login must not renew the overall budget. */
	if (connected && usable) {
		if (p->stable < 0)
			p->stable = now;
		if (now - p->stable >= 5) {
			p->recovering = 0;
			return (0);
		}
	} else
		p->stable = -1;
	return (0);
}
#endif
