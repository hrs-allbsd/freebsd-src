/* SPDX-License-Identifier: BSD-2-Clause */
/* Copyright 2026 Hiroki Sato <hrs@FreeBSD.org> */

#include <sys/types.h>
#include <sys/event.h>
#include <sys/param.h>
#include <sys/ioctl.h>

#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <netgraph.h>
#include <signal.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define MAX_PACKET 65540

static const char hook[] = "h4";
static int control_socket = -1;
static int uart_fd = -1;
static struct termios saved_settings;
static volatile sig_atomic_t stopping;

static void
on_signal(int signal_number)
{
	(void)signal_number;
	stopping = 1;
}

static void
cleanup(void)
{
	if (control_socket != -1) {
		(void)NgSendMsg(control_socket, "h4.acl", NGM_GENERIC_COOKIE,
		    NGM_SHUTDOWN, NULL, 0);
		(void)NgSendMsg(control_socket, hook, NGM_GENERIC_COOKIE,
		    NGM_SHUTDOWN, NULL, 0);
	}
	if (uart_fd != -1) {
		(void)tcsetattr(uart_fd, TCSANOW, &saved_settings);
		(void)ioctl(uart_fd, TIOCNXCL);
		close(uart_fd);
	}
}

static size_t
packet_length(const uint8_t *packet, size_t available)
{
	switch (packet[0]) {
	case 2: /* ACL */
		return (available >= 5 ?
		    5 + packet[3] + ((unsigned)packet[4] << 8) : 0);
	case 3: /* SCO */
		return (available >= 4 ? 4 + packet[3] : 0);
	case 4: /* Event */
		return (available >= 3 ? 3 + packet[2] : 0);
	default:
		errx(1, "unsupported controller H4 type %#x", packet[0]);
	}
}

static int64_t
monotonic_ms(void)
{
	struct timespec now;

	if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
		err(1, "clock_gettime");
	return ((int64_t)now.tv_sec * 1000 + now.tv_nsec / 1000000);
}

static void
watch_fd(int queue, int fd, short filter)
{
	struct kevent change;

	EV_SET(&change, fd, filter, EV_ADD, 0, 0, NULL);
	if (kevent(queue, &change, 1, NULL, 0, NULL) == -1)
		err(1, "register kevent");
}

static int
wait_events(int queue, struct kevent *events, int count, int64_t deadline)
{
	struct timespec timeout;
	int64_t left;
	int n;

	while (!stopping) {
		left = deadline - monotonic_ms();
		if (left <= 0)
			break;
		timeout.tv_sec = left / 1000;
		timeout.tv_nsec = (left % 1000) * 1000000;
		n = kevent(queue, NULL, 0, events, count, &timeout);
		if (n >= 0)
			return (n);
		if (errno != EINTR)
			err(1, "kevent");
	}
	return (0);
}

static void
write_packet(int queue, int fd, const uint8_t *packet, size_t length)
{
	struct kevent event;
	int64_t deadline;
	ssize_t transferred;

	deadline = monotonic_ms() + 2000;
	while (length != 0 && !stopping) {
		if (wait_events(queue, &event, 1, deadline) == 0) {
			if (stopping)
				return;
			errx(1, "UART transmit timeout");
		}
		if ((event.flags & (EV_EOF | EV_ERROR)) != 0)
			errx(1, "UART unavailable for transmit");
		transferred = write(fd, packet, length);
		if (transferred < 0 && (errno == EAGAIN || errno == EINTR))
			continue;
		if (transferred <= 0)
			err(1, "UART transmit");
		packet += transferred;
		length -= (size_t)transferred;
	}
}

static void
wait_for_controller(int read_queue, int write_queue, int fd)
{
	static const uint8_t reset[] = { 1, 3, 12, 0 };
	static uint8_t packet[MAX_PACKET];
	struct kevent event;
	int64_t deadline;
	ssize_t n;
	size_t length, used = 0;

	write_packet(write_queue, fd, reset, sizeof(reset));
	deadline = monotonic_ms() + 5000;
	for (;;) {
		if (wait_events(read_queue, &event, 1, deadline) == 0) {
			if (stopping)
				return;
			errx(1, "HCI Reset timed out");
		}
		if ((event.flags & (EV_EOF | EV_ERROR)) != 0)
			errx(1, "UART closed during HCI Reset");
		n = read(fd, packet + used, 1);
		if (n < 0 && (errno == EAGAIN || errno == EINTR))
			continue;
		if (n != 1)
			errx(1, "UART read during HCI Reset failed");
		length = packet_length(packet, ++used);
		if (length == 0 || used < length)
			continue;
		if (packet[0] == 4 && packet[1] == 0x0e && length >= 7 &&
		    packet[4] == 3 && packet[5] == 12) {
			if (packet[6] != 0)
				errx(1, "HCI Reset failed, status %#x", packet[6]);
			return;
		}
		used = 0;
	}
}

int
main(int argc, char **argv)
{
	struct termios settings;
	struct sigaction action = { .sa_handler = on_signal };
	struct kevent events[2];
	static uint8_t packet[MAX_PACKET], output[MAX_PACKET];
	size_t used = 0;
	unsigned long speed;
	char *end;
	int cs, ds, tty, read_queue, write_queue;

	if (argc != 4 || strncmp(argv[1], "bth4", 4) != 0 ||
	    argv[1][4] == '\0' ||
	    argv[1][4 + strspn(argv[1] + 4, "0123456789")] != '\0' ||
	    strlen(argv[1]) + sizeof("l2cap") > NG_NODESIZ)
		errx(1, "usage: bth4 bth4<unit> tty baud");
	errno = 0;
	speed = strtoul(argv[3], &end, 10);
	if (errno != 0 || *end != '\0' || speed == 0 || argv[3][0] == '-' ||
	    (speed_t)speed != speed)
		errx(1, "invalid baud rate");

	if (atexit(cleanup) != 0 || sigemptyset(&action.sa_mask) != 0 ||
	    sigaction(SIGTERM, &action, NULL) != 0 ||
	    sigaction(SIGINT, &action, NULL) != 0)
		err(1, "register shutdown");
	tty = open(argv[2], O_RDWR | O_NONBLOCK | O_NOCTTY | O_EXLOCK);
	if (tty < 0 || tcgetattr(tty, &saved_settings) != 0 ||
	    ioctl(tty, TIOCEXCL) == -1)
		err(1, "%s", argv[2]);
	uart_fd = tty;
	settings = saved_settings;
	cfmakeraw(&settings);
	settings.c_cflag |= CRTSCTS | CLOCAL | CREAD;
	if (cfsetspeed(&settings, (speed_t)speed) != 0 ||
	    tcsetattr(tty, TCSANOW, &settings) != 0 ||
	    tcflush(tty, TCIOFLUSH) != 0)
		err(1, "configure UART");
	read_queue = kqueue();
	write_queue = kqueue();
	if (read_queue == -1 || write_queue == -1)
		err(1, "kqueue");
	watch_fd(read_queue, tty, EVFILT_READ);
	/* A blocked UART write must leave pending read events alone. */
	watch_fd(write_queue, tty, EVFILT_WRITE);
	wait_for_controller(read_queue, write_queue, tty);
	if (stopping)
		return (0);

	if (NgMkSockNode(argv[1], &cs, &ds) != 0)
		err(1, "create Netgraph transport node");
	control_socket = cs;
	puts("H4 transport ready");
	fflush(stdout);

	watch_fd(read_queue, ds, EVFILT_READ);
	while (!stopping) {
		ssize_t transferred;
		int ready;

		ready = wait_events(read_queue, events, nitems(events),
		    monotonic_ms() + 1000);
		for (int i = 0; i < ready && !stopping; i++) {
			if ((events[i].flags & (EV_EOF | EV_ERROR)) != 0)
				errx(1, "transport closed");
			if (events[i].ident == (uintptr_t)ds) {
				transferred = NgRecvData(ds, output,
				    sizeof(output), NULL);
				if (transferred <= 0)
					errx(1, "Netgraph packet missing");
				write_packet(write_queue, tty, output,
				    (size_t)transferred);
				continue;
			}
			transferred = read(tty, packet + used, sizeof(packet) - used);
			if (transferred < 0 && (errno == EAGAIN || errno == EINTR))
				continue;
			if (transferred <= 0)
				errx(1, "UART packet missing");
			used += (size_t)transferred;
			while (used != 0) {
				size_t length = packet_length(packet, used);
				if (length == 0 || length > used)
					break;
				/* The stack can attach or detach independently. */
				if (NgSendData(ds, hook, packet, length) < 0 &&
				    errno != EHOSTUNREACH)
					err(1, "send packet to Netgraph");
				used -= length;
				memmove(packet, packet + length, used);
			}
		}
	}
	return (0);
}
