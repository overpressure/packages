// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Read lens separation and control the panel backlight from the GD32 MCU (see pico4_ipd.h).
 * @ingroup drv_pico4
 */

#include "pico4_ipd.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/file.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

const uint8_t pico4_ipd_get_position[6] = {0xA0, 0x08, 0x00, 0x00, 0x00, 0xA0 ^ 0x08};

bool
pico4_ipd_parse_position(const uint8_t *reply, size_t size, double *out_ipd_m)
{
	if (size < 6 || reply[0] != 0x79) {
		return false;
	}
	uint8_t x = 0;
	for (int i = 0; i < 5; i++) {
		x ^= reply[i];
	}
	if (x != reply[5]) {
		return false;
	}
	unsigned v[2] = {reply[1] | (unsigned)reply[2] << 8, reply[3] | (unsigned)reply[4] << 8};
	for (int i = 0; i < 2; i++) {
		if (v[i] >= 5700 && v[i] <= 7300) {
			*out_ipd_m = v[i] / 100000.0;
			return true;
		}
	}
	return false;
}

static int
transact(const char *device, const uint8_t request[6], uint8_t *reply, size_t length)
{
	int fd = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
	if (fd < 0) {
		return -errno;
	}
	int ret = 0;
	// pico4-fan sends the fan's frames on the same port (docs/cooling.md). Each side
	// holds an exclusive lock for its transaction, about 0.1 s; wait for it up to 1 s.
	for (int i = 0; flock(fd, LOCK_EX | LOCK_NB) != 0; i++) {
		if (errno != EWOULDBLOCK || i == 200) {
			ret = errno == EWOULDBLOCK ? -EBUSY : -errno;
			goto out;
		}
		const struct timespec wait = {0, 5 * 1000 * 1000};
		nanosleep(&wait, NULL);
	}
	struct termios t;
	if (tcgetattr(fd, &t) != 0) {
		ret = -errno;
		goto out;
	}
	cfmakeraw(&t);
	cfsetispeed(&t, B115200);
	cfsetospeed(&t, B115200);
	t.c_cflag |= CLOCAL | CREAD;
	t.c_cc[VMIN] = 0;
	t.c_cc[VTIME] = 0;
	if (tcsetattr(fd, TCSANOW, &t) != 0) {
		ret = -errno;
		goto out;
	}
	tcflush(fd, TCIOFLUSH);
	if (write(fd, request, 6) != 6) {
		ret = -EIO;
		goto out;
	}

	size_t n = 0;
	ret = -ETIMEDOUT;
	for (int i = 0; i < 200 && ret == -ETIMEDOUT; i++) {
		const struct timespec ms = {0, 1000 * 1000};
		nanosleep(&ms, NULL);
		ssize_t r = read(fd, reply + n, length - n);
		if (r > 0) {
			n += (size_t)r;
		}
		// Skip anything before the reply marker.
		while (n > 0 && reply[0] != 0x79) {
			memmove(reply, reply + 1, --n);
		}
		if (n == length) {
			ret = 0;
		}
	}
out:
	close(fd);
	return ret;
}

int
pico4_ipd_read(const char *device, double *out_ipd_m)
{
	uint8_t reply[6];
	int ret = transact(device, pico4_ipd_get_position, reply, sizeof(reply));
	if (ret != 0) {
		return ret;
	}
	return pico4_ipd_parse_position(reply, sizeof(reply), out_ipd_m) ? 0 : -EPROTO;
}

int
pico4_brightness_read(const char *device, int *out_level)
{
	const uint8_t request[] = {0xA0, 0x06, 0, 0, 0, 0xA6};
	uint8_t reply[4];
	int ret = transact(device, request, reply, sizeof(reply));
	if (ret != 0) {
		return ret;
	}
	if ((reply[0] ^ reply[1] ^ reply[2]) != reply[3] || reply[2] != 0 || reply[1] > 100) {
		return -EPROTO;
	}
	*out_level = reply[1];
	return 0;
}

int
pico4_brightness_write(const char *device, int level)
{
	if (level < PICO4_MIN_BRIGHTNESS || level > 100) {
		return -EINVAL;
	}
	const uint8_t request[] = {0xA0, 0x05, 0, (uint8_t)level, 0, (uint8_t)(0xA5 ^ level)};
	uint8_t ack;
	return transact(device, request, &ack, sizeof(ack));
}
