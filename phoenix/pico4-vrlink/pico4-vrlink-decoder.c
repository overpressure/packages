// SPDX-License-Identifier: BSL-1.0
/*
 * Keeps vrlink from locking up when it flushes the video decoder.
 *
 * vrlink opens the decoder in blocking mode. Its media thread waits for a finished OUTPUT buffer
 * with epoll, then takes a mutex and dequeues it. Its receive thread flushes the decoder after a
 * stream error (STREAMOFF, STREAMON) under the same mutex. When the flush comes between the media
 * thread's epoll and its mutex, the buffer is gone, and VIDIOC_DQBUF waits for the next one with the
 * mutex held, which the receive thread needs to queue it: the stream stops for good.
 *
 * Here the decoder is non-blocking, and that dequeue returns at once with a buffer the flush already
 * gave back, as vrlink's own bookkeeping has it after a flush. Every other call passes through.
 */
#define _GNU_SOURCE

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define EXPORT __attribute__((visibility("default")))

//! How long a dequeue of a picture still waits (milliseconds): after a source change the next one comes.
#define CAPTURE_WAIT_MS 500

static int (*real_ioctl)(int, unsigned long, void *);

//! The decoder's OUTPUT queue. vrlink runs one decoder at a time and uses this queue under one mutex.
static struct
{
	int fd;
	unsigned count;
	bool queued[VIDEO_MAX_FRAME]; // held by the driver
} g_output = {.fd = -1};

__attribute__((constructor)) static void
find_ioctl(void)
{
	real_ioctl = (int (*)(int, unsigned long, void *))dlsym(RTLD_NEXT, "ioctl");
}

static int
dequeue_output(int fd, struct v4l2_buffer *buffer)
{
	int result = real_ioctl(fd, VIDIOC_DQBUF, buffer);
	if (fd != g_output.fd || (result != 0 && errno != EAGAIN)) {
		return result;
	}
	if (result == 0) {
		if (buffer->index < VIDEO_MAX_FRAME) {
			g_output.queued[buffer->index] = false;
		}
		return 0;
	}
	// The last free one: vrlink fills the first free buffer, so this is the least likely to be in use.
	for (unsigned i = g_output.count; i-- > 0;) {
		if (!g_output.queued[i]) {
			buffer->index = i;
			fprintf(stderr, "pico4-vrlink-decoder: a flush took the finished buffer\n");
			return 0;
		}
	}
	errno = EAGAIN;
	return -1;
}

static int
dequeue_capture(int fd, struct v4l2_buffer *buffer)
{
	for (int ms = 0;; ms += 2) {
		int result = real_ioctl(fd, VIDIOC_DQBUF, buffer);
		if (result == 0 || errno != EAGAIN || ms >= CAPTURE_WAIT_MS) {
			return result;
		}
		usleep(2000);
	}
}

EXPORT int
ioctl(int fd, unsigned long request, ...)
{
	va_list args;
	va_start(args, request);
	void *arg = va_arg(args, void *);
	va_end(args);
	if (real_ioctl == NULL) {
		find_ioctl();
	}

	if (request == VIDIOC_DQBUF) {
		struct v4l2_buffer *buffer = arg;
		if (buffer->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			return dequeue_output(fd, buffer);
		}
		if (buffer->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) {
			return dequeue_capture(fd, buffer);
		}
	} else if (request == VIDIOC_STREAMON) {
		int flags = fcntl(fd, F_GETFL);
		if (flags >= 0 && !(flags & O_NONBLOCK)) {
			fcntl(fd, F_SETFL, flags | O_NONBLOCK);
		}
	}

	int result = real_ioctl(fd, request, arg);
	if (result != 0) {
		return result;
	}
	if (request == VIDIOC_QBUF) {
		const struct v4l2_buffer *buffer = arg;
		if (buffer->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE && fd == g_output.fd && buffer->index < VIDEO_MAX_FRAME) {
			g_output.queued[buffer->index] = true;
		}
	} else if (request == VIDIOC_REQBUFS) {
		const struct v4l2_requestbuffers *buffers = arg;
		if (buffers->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
			memset(g_output.queued, 0, sizeof(g_output.queued));
			g_output.fd = fd;
			g_output.count = buffers->count < VIDEO_MAX_FRAME ? buffers->count : VIDEO_MAX_FRAME;
		}
	} else if (request == VIDIOC_STREAMOFF && *(const int *)arg == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE && fd == g_output.fd) {
		memset(g_output.queued, 0, sizeof(g_output.queued));
	}
	return result;
}
