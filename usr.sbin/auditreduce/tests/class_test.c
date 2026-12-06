/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Hiroki Sato <hrs@FreeBSD.org>
 */

#include <sys/types.h>
#include <sys/wait.h>

#include <bsm/audit_kevents.h>
#include <bsm/libbsm.h>

#include <atf-c.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static void
write_record(FILE *fp, au_event_t event, int status)
{
	unsigned char buf[4096];
	size_t len;
	int d;

	d = au_open();
	ATF_REQUIRE(d >= 0);
	ATF_REQUIRE_EQ(0, au_write(d, au_to_return32(status, 0)));
	len = sizeof(buf);
	ATF_REQUIRE_EQ(0, au_close_buffer(d, event, buf, &len));
	ATF_REQUIRE_EQ(len, fwrite(buf, 1, len, fp));
}

static void
check_selection(const atf_tc_t *tc, const char *flags, bool use_stdin,
    int expected_status)
{
	const char *program;
	FILE *fp;
	unsigned char *buf;
	tokenstr_t token;
	pid_t pid;
	int fd, len, status;

	program = atf_tc_get_config_var_wd(tc, "auditreduce",
	    "/usr/sbin/auditreduce");
	pid = fork();
	ATF_REQUIRE(pid >= 0);
	if (pid == 0) {
		fd = open("output", O_WRONLY | O_CREAT | O_TRUNC, 0600);
		if (fd < 0 || dup2(fd, STDOUT_FILENO) < 0)
			_exit(127);
		close(fd);
		if (use_stdin) {
			fd = open("trail", O_RDONLY);
			if (fd < 0 || dup2(fd, STDIN_FILENO) < 0)
				_exit(127);
			close(fd);
			execl(program, program, "-c", flags, (char *)NULL);
		} else
			execl(program, program, "-c", flags, "trail",
			    (char *)NULL);
		_exit(127);
	}
	ATF_REQUIRE_EQ(pid, waitpid(pid, &status, 0));
	ATF_REQUIRE(WIFEXITED(status));
	ATF_REQUIRE_EQ(0, WEXITSTATUS(status));
	fp = fopen("output", "r");
	ATF_REQUIRE(fp != NULL);
	len = au_read_rec(fp, &buf);
	ATF_REQUIRE(len > 0);
	ATF_REQUIRE_EQ(0, au_fetch_tok(&token, buf, len));
	ATF_REQUIRE_EQ(AUE_EXECVE, token.tt.hdr32.e_type);
	ATF_REQUIRE_EQ(0, au_fetch_tok(&token, buf + token.len,
	    len - token.len));
	ATF_REQUIRE_EQ(expected_status, token.tt.ret32.status);
	free(buf);
	if (strcmp(flags, "ex") == 0) {
		len = au_read_rec(fp, &buf);
		ATF_REQUIRE(len > 0);
		ATF_REQUIRE_EQ(0, au_fetch_tok(&token, buf, len));
		ATF_REQUIRE_EQ(AUE_EXECVE, token.tt.hdr32.e_type);
		ATF_REQUIRE_EQ(0, au_fetch_tok(&token, buf + token.len,
		    len - token.len));
		ATF_REQUIRE_EQ(1, token.tt.ret32.status);
		free(buf);
	}
	ATF_REQUIRE_EQ(-1, au_read_rec(fp, &buf));
	ATF_REQUIRE_EQ(0, fclose(fp));
}

ATF_TC(class_selection);
ATF_TC_HEAD(class_selection, tc)
{
	atf_tc_set_md_var(tc, "descr", "Select audit classes in capability mode");
}

ATF_TC_BODY(class_selection, tc)
{
	FILE *fp;

	fp = fopen("trail", "w");
	ATF_REQUIRE(fp != NULL);
	write_record(fp, AUE_EXECVE, 0);
	write_record(fp, AUE_EXECVE, 1);
	write_record(fp, AUE_OPEN, 0);
	ATF_REQUIRE_EQ(0, fclose(fp));
	check_selection(tc, "ex", false, 0);
	check_selection(tc, "ex", true, 0);
	check_selection(tc, "+ex", false, 0);
	check_selection(tc, "-ex", false, 1);
	check_selection(tc, "+ex", true, 0);
	check_selection(tc, "-ex", true, 1);
}

ATF_TP_ADD_TCS(tp)
{
	ATF_TP_ADD_TC(tp, class_selection);
	return (atf_no_error());
}
