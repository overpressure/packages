// SPDX-License-Identifier: BSL-1.0
/*
 * pico4-vrlink-decoder against a fake decoder: built once with -DFAKE_DECODER as the library the
 * layer finds behind it (RTLD_NEXT, as libc's ioctl), with the queue rules of the kernel's videobuf2,
 * once as the test, linked to the layer first. The test runs vrlink's two threads around one flush,
 * in the order that locks them up; without the layer it fails.
 */
#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define OUTPUT V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
#define CAPTURE V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE

//! The hardware finishes a buffer of the queue @p type.
void fake_finish(int type, int index);

#ifdef FAKE_DECODER

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_changed = PTHREAD_COND_INITIALIZER;
//! Finished buffers, oldest first: 0 CAPTURE, 1 OUTPUT.
static struct
{
	int finished[64];
	int count;
	bool on;
} g_queues[2];

void
fake_finish(int type, int index)
{
	pthread_mutex_lock(&g_lock);
	g_queues[type == OUTPUT].finished[g_queues[type == OUTPUT].count++] = index;
	pthread_cond_broadcast(&g_changed);
	pthread_mutex_unlock(&g_lock);
}

int
ioctl(int fd, unsigned long request, ...)
{
	va_list args;
	va_start(args, request);
	void *arg = va_arg(args, void *);
	va_end(args);
	int error = 0;
	pthread_mutex_lock(&g_lock);
	if (request == VIDIOC_STREAMON || request == VIDIOC_STREAMOFF) {
		int k = *(int *)arg == OUTPUT;
		g_queues[k].on = request == VIDIOC_STREAMON;
		if (!g_queues[k].on) {
			g_queues[k].count = 0;
		}
		pthread_cond_broadcast(&g_changed);
	} else if (request == VIDIOC_DQBUF) {
		struct v4l2_buffer *buffer = arg;
		int k = buffer->type == OUTPUT;
		while (g_queues[k].count == 0 && g_queues[k].on && !(fcntl(fd, F_GETFL) & O_NONBLOCK)) {
			pthread_cond_wait(&g_changed, &g_lock);
		}
		if (g_queues[k].count == 0) {
			error = g_queues[k].on ? EAGAIN : EINVAL;
		} else {
			buffer->index = (unsigned)g_queues[k].finished[0];
			g_queues[k].count--;
			memmove(g_queues[k].finished, g_queues[k].finished + 1, (size_t)g_queues[k].count * sizeof(int));
		}
	}
	pthread_mutex_unlock(&g_lock);
	errno = error;
	return error == 0 ? 0 : -1;
}

#else

#define BUFFERS 16

static int g_fd;
static pthread_mutex_t g_codec = PTHREAD_MUTEX_INITIALIZER; // vrlink's
static sem_t g_polled, g_flushing;
static int g_dequeued = -1;

static void
check(const char *what, bool ok)
{
	if (!ok) {
		fprintf(stderr, "FAIL %s\n", what);
		_exit(1); // a locked-up thread may still hold the mutex
	}
}

//! VIDIOC_QBUF or VIDIOC_DQBUF: the buffer's index, or -1.
static int
buffer(unsigned long request, int type, int index)
{
	struct v4l2_plane plane = {0};
	struct v4l2_buffer b = {.type = (unsigned)type, .index = (unsigned)index, .length = 1};
	b.m.planes = &plane;
	return ioctl(g_fd, request, &b) == 0 ? (int)b.index : -1;
}

static void
stream(unsigned long request, int type)
{
	check("stream on or off", ioctl(g_fd, request, &type) == 0);
}

static void *
media_thread(void *arg)
{
	(void)arg;
	sem_post(&g_polled); // epoll saw the finished buffer
	sem_wait(&g_flushing);
	pthread_mutex_lock(&g_codec); // until the flush is over
	g_dequeued = buffer(VIDIOC_DQBUF, OUTPUT, 0);
	pthread_mutex_unlock(&g_codec);
	return NULL;
}

int
main(void)
{
	struct v4l2_requestbuffers request = {.count = BUFFERS, .type = OUTPUT};
	g_fd = open("/dev/null", O_RDWR);
	sem_init(&g_polled, 0, 0);
	sem_init(&g_flushing, 0, 0);
	check("buffers", ioctl(g_fd, VIDIOC_REQBUFS, &request) == 0);
	stream(VIDIOC_STREAMON, OUTPUT);
	stream(VIDIOC_STREAMON, CAPTURE);

	// Decoding as usual: each queue returns the buffer the hardware finished.
	for (int i = 0; i < BUFFERS; i++) {
		buffer(VIDIOC_QBUF, OUTPUT, i);
	}
	fake_finish(OUTPUT, 1);
	check("finished OUTPUT buffer", buffer(VIDIOC_DQBUF, OUTPUT, 0) == 1);
	fake_finish(CAPTURE, 7);
	check("finished CAPTURE buffer", buffer(VIDIOC_DQBUF, CAPTURE, 0) == 7);
	buffer(VIDIOC_QBUF, OUTPUT, 1);
	check("no buffer free", buffer(VIDIOC_DQBUF, OUTPUT, 0) == -1);

	// A flush between the media thread's epoll and its mutex.
	pthread_t media;
	fake_finish(OUTPUT, 0);
	pthread_mutex_lock(&g_codec);
	pthread_create(&media, NULL, media_thread, NULL);
	sem_wait(&g_polled);
	stream(VIDIOC_STREAMOFF, OUTPUT);
	stream(VIDIOC_STREAMON, OUTPUT);
	sem_post(&g_flushing);
	pthread_mutex_unlock(&g_codec);
	struct timespec until;
	clock_gettime(CLOCK_REALTIME, &until);
	until.tv_sec += 2;
	check("the dequeue returns after a flush", pthread_timedjoin_np(media, NULL, &until) == 0);
	check("it returns a free buffer", g_dequeued == BUFFERS - 1);
	printf("pico4-vrlink-decoder: ok\n");
	return 0;
}

#endif
