/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright 2026 Hiroki Sato <hrs@FreeBSD.org>
 */
/* Shared by the static reroot seed and rescue init. */
#ifndef _INIT_ISCSI_BOOT_H_
#define _INIT_ISCSI_BOOT_H_

#include <sys/stat.h>
#include <sys/uio.h>
#include <sys/wait.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>

#define ISCSI_BOOT_MOUNT "/dev/reroot/iscsi"
#define ISCSI_BOOT_PID ISCSI_BOOT_MOUNT "/tmp/iscsid.pid"

static inline int
iscsi_boot_active(void)
{
	char stage[32] = "";

	return (kenv(KENV_GET, "iscsi.boot.stage", stage, sizeof(stage) - 1) > 0 &&
	    strcmp(stage, "ready") == 0);
}

#ifdef ISCSI_BOOT_RESUME
static int
iscsi_boot_copy(const char *source, const char *dest)
{
	char buf[16384];
	ssize_t n, w, done;
	int in, out, saved;

	in = open(source, O_RDONLY);
	if (in < 0)
		return (-1);
	out = open(dest, O_WRONLY | O_CREAT | O_EXCL, 0555);
	if (out < 0) {
		saved = errno;
		close(in);
		errno = saved;
		return (-1);
	}
	while ((n = read(in, buf, sizeof(buf))) != 0) {
		if (n < 0) {
			if (errno == EINTR)
				continue;
			goto fail;
		}
		for (done = 0; done < n; done += w) {
			w = write(out, buf + done, n - done);
			if (w < 0 && errno == EINTR) {
				w = 0;
				continue;
			}
			if (w <= 0) {
				if (w == 0)
					errno = EIO;
				goto fail;
			}
		}
	}
	close(in);
	return (close(out));
fail:
	saved = errno;
	close(in);
	close(out);
	(void)unlink(dest);
	errno = saved;
	return (-1);
}

/*
 * Run BEFORE RB_REROOT. The seed's tmpfs is the one filesystem preserved by
 * kern_reroot(), so copy the recovery executable into it rather than starting
 * it from a separate md mount that vfs_unmountall() would tear down.
 */
static int
iscsi_boot_prepare(void)
{
	static const char *dirs[] = { ISCSI_BOOT_MOUNT, ISCSI_BOOT_MOUNT "/rescue",
	    ISCSI_BOOT_MOUNT "/etc", ISCSI_BOOT_MOUNT "/tmp",
	    ISCSI_BOOT_MOUNT "/tmp/run", ISCSI_BOOT_MOUNT "/var" };
	char stage[32] = "", fdarg[24], ready[] = "ready";
	pid_t child, waited;
	int status, fd, original, nullfd;
	size_t i;

	if (kenv(KENV_GET, "iscsi.boot.stage", stage, sizeof(stage) - 1) <= 0 ||
	    (strcmp(stage, "reroot") != 0 && strcmp(stage, "ready") != 0))
		return (0);
	for (i = 0; i < sizeof(dirs) / sizeof(dirs[0]); i++)
		if (mkdir(dirs[i], 0700) != 0 && errno != EEXIST)
			return (-1);
	if (iscsi_boot_copy("/rescue/rescue",
	    ISCSI_BOOT_MOUNT "/rescue/iscsid") != 0 ||
	    iscsi_boot_copy("/rescue/iscsi-boot-helper",
	    ISCSI_BOOT_MOUNT "/rescue/iscsi-boot-helper") != 0 ||
	    symlink("/tmp/run", ISCSI_BOOT_MOUNT "/var/run") != 0)
		return (-1);
	child = fork();
	if (child < 0)
		return (-1);
	if (child == 0) {
		/* init may have closed 0..2; daemon(3) must not overwrite pidfile fds. */
		nullfd = open("/dev/null", O_RDWR);
		if (nullfd < 0)
			_exit(125);
		for (int n = 0; n < 3; n++)
			if (dup2(nullfd, n) < 0)
				_exit(125);
		if (nullfd > 2)
			close(nullfd);
		/* Open on the ORIGINAL /dev, which kern_reroot() preserves. */
		original = open("/dev/iscsi", O_RDWR);
		if (original < 0)
			_exit(125);
		fd = fcntl(original, F_DUPFD, 3);
		close(original);
		if (fd < 0)
			_exit(125);
		snprintf(fdarg, sizeof(fdarg), "%d", fd);
		if (setenv("TZ", "UTC0", 1) != 0)
			_exit(126);
		execl(ISCSI_BOOT_MOUNT "/rescue/iscsid", "iscsid",
		    "-F", fdarg, "-r", ISCSI_BOOT_MOUNT,
		    "-P", "/tmp/iscsid.pid", NULL);
		_exit(127);
	}
	do {
		waited = waitpid(child, &status, 0);
	} while (waited < 0 && errno == EINTR);
	if (waited < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
		errno = EIO;
		return (-1);
	}
	/* daemon(3)'s parent exits before the child writes its pidfile. */
	for (i = 0; i < 100; i++) {
		FILE *fp = fopen(ISCSI_BOOT_PID, "r");
		long pid;
		if (fp != NULL) {
			status = fscanf(fp, "%ld", &pid);
			fclose(fp);
			if (status == 1 && pid > 1 && kill((pid_t)pid, 0) == 0)
				return (kenv(KENV_SET, "iscsi.boot.stage", ready, sizeof(ready)));
		}
		usleep(10000);
	}
	errno = ETIMEDOUT;
	return (-1);
}

#endif
#endif
