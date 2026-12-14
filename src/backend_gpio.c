/*
 * gpio backend: 4-phase half-step steppers driven from user space through
 * the GPIO character device (uAPI v2).
 *
 * One SCHED_FIFO thread drives both axes. A late wake-up is never made up:
 * the next step is scheduled one period after the step actually happened,
 * because a stepper loses steps on pulses that come too close, not on a
 * late one. Coils are all low whenever an axis is idle.
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#include "motors.h"

#define MAX_GROUPS 4

/* bit 3 = phase 1 ... bit 0 = phase 4, as the vendor driver */
static const unsigned char step8[8] = { 0x8, 0xc, 0x4, 0x6, 0x2, 0x3, 0x1, 0x9 };

struct group {
	int fd;
	int n;
	int phase[4]; /* which of the 4 phases each line carries */
};

struct gaxis {
	struct group grp[MAX_GROUPS];
	int ngrp;
	bool have;
	int idx;	  /* position in the half-step table */
	int pos;	  /* raw steps */
	int remaining;	  /* steps still to go, >= 0 */
	int dir;	  /* +1 / -1 */
	int done;	  /* steps of the current move already taken */
	int total;
	int speed;
	int accel;
	bool active;
	struct timespec next;
};

static struct gaxis ax[NAXES];
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t wake = PTHREAD_COND_INITIALIZER;
static pthread_t thread;
static bool running, started;
static struct motor_cfg cfg;

static void ts_add_ns(struct timespec *t, long ns)
{
	t->tv_nsec += ns;
	while (t->tv_nsec >= 1000000000L) {
		t->tv_nsec -= 1000000000L;
		t->tv_sec++;
	}
}

static long ts_diff_ns(const struct timespec *a, const struct timespec *b)
{
	return (a->tv_sec - b->tv_sec) * 1000000000L + (a->tv_nsec - b->tv_nsec);
}

static void write_phases(struct gaxis *a, unsigned bits)
{
	struct gpio_v2_line_values v;
	int g, i;

	for (g = 0; g < a->ngrp; g++) {
		memset(&v, 0, sizeof(v));
		for (i = 0; i < a->grp[g].n; i++) {
			v.mask |= 1ULL << i;
			if (bits & (1u << a->grp[g].phase[i]))
				v.bits |= 1ULL << i;
		}
		if (ioctl(a->grp[g].fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v))
			syslog(LOG_ERR, "gpio set: %s", strerror(errno));
	}
}

static long period_ns(struct gaxis *a)
{
	double v = a->speed;

	if (a->accel > 0 && a->total > 0) {
		double v0 = 100.0;
		int left = a->total - a->done;
		int n = a->done < left ? a->done : left;
		double ramp = sqrt(v0 * v0 + 2.0 * a->accel * n);

		if (ramp < v)
			v = ramp;
	}
	if (v < 1)
		v = 1;
	return (long)(1e9 / v);
}

static void *thread_fn(void *arg)
{
	struct sched_param sp = { .sched_priority = 80 };

	(void)arg;
	if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp))
		syslog(LOG_WARNING, "gpio: no SCHED_FIFO, stepping may jitter");

	pthread_mutex_lock(&lock);
	while (running) {
		struct timespec now, earliest;
		bool any = false;
		int i;

		for (i = 0; i < NAXES; i++) {
			if (!ax[i].active)
				continue;
			if (!any || ts_diff_ns(&ax[i].next, &earliest) < 0)
				earliest = ax[i].next;
			any = true;
		}
		if (!any) {
			pthread_cond_wait(&wake, &lock);
			continue;
		}
		pthread_mutex_unlock(&lock);
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &earliest, NULL);
		pthread_mutex_lock(&lock);

		clock_gettime(CLOCK_MONOTONIC, &now);
		for (i = 0; i < NAXES; i++) {
			struct gaxis *a = &ax[i];

			if (!a->active || ts_diff_ns(&a->next, &now) > 0)
				continue;
			a->idx = (a->idx + a->dir + 8) & 7;
			a->pos += a->dir;
			a->remaining--;
			a->done++;
			write_phases(a, step8[a->idx]);
			if (a->remaining <= 0) {
				a->active = false;
				write_phases(a, 0);
			} else {
				clock_gettime(CLOCK_MONOTONIC, &a->next);
				ts_add_ns(&a->next, period_ns(a));
			}
		}
	}
	pthread_mutex_unlock(&lock);
	return NULL;
}

static int open_axis(int idx, const struct motor_cfg *c)
{
	struct gaxis *a = &ax[idx];
	int chips[4], ph, i, g;

	a->have = c->have_gpio[idx];
	if (!a->have)
		return 0;
	for (ph = 0; ph < 4; ph++) {
		int pin = c->gpio[idx][ph];
		bool placed = false;

		if (pin < 0)
			continue;
		chips[ph] = pin / 32;
		for (g = 0; g < a->ngrp; g++)
			if (a->grp[g].n < 4 && chips[ph] == (int)a->grp[g].fd) {
				placed = true;
				break;
			}
		if (!placed) {
			if (a->ngrp >= MAX_GROUPS)
				return -E2BIG;
			g = a->ngrp++;
			a->grp[g].fd = chips[ph]; /* chip number until requested */
			a->grp[g].n = 0;
		}
		a->grp[g].phase[a->grp[g].n++] = ph;
	}
	for (g = 0; g < a->ngrp; g++) {
		struct gpio_v2_line_request req;
		char path[32];
		int chip = a->grp[g].fd, cfd;

		memset(&req, 0, sizeof(req));
		snprintf(path, sizeof(path), "/dev/gpiochip%d", chip);
		cfd = open(path, O_RDWR | O_CLOEXEC);
		if (cfd < 0) {
			syslog(LOG_ERR, "gpio: %s: %s", path, strerror(errno));
			return -errno;
		}
		for (i = 0; i < a->grp[g].n; i++)
			req.offsets[i] = c->gpio[idx][a->grp[g].phase[i]] % 32;
		req.num_lines = a->grp[g].n;
		req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT |
				   (c->gpio_invert ? GPIO_V2_LINE_FLAG_ACTIVE_LOW : 0);
		snprintf(req.consumer, sizeof(req.consumer), "motors-%s",
			 idx == AX_PAN ? "pan" : "tilt");
		if (ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req)) {
			syslog(LOG_ERR, "gpio: %s lines: %s", path, strerror(errno));
			close(cfd);
			return -errno;
		}
		close(cfd);
		a->grp[g].fd = req.fd;
	}
	a->pos = c->max[idx] / 2;
	write_phases(a, 0);
	return 0;
}

static int g_open(const struct motor_cfg *c)
{
	int i, ret;

	if (c->gpio_switch >= 0) {
		syslog(LOG_ERR, "gpio: a shared pulse channel (gpio_switch) is not supported");
		return -ENOTSUP;
	}
	cfg = *c;
	memset(ax, 0, sizeof(ax));
	for (i = 0; i < NAXES; i++) {
		ret = open_axis(i, c);
		if (ret)
			return ret;
		ax[i].accel = c->accel[i];
	}
	if (!ax[AX_PAN].have && !ax[AX_TILT].have)
		return -ENODEV;
	mlockall(MCL_CURRENT | MCL_FUTURE);
	running = true;
	if (pthread_create(&thread, NULL, thread_fn, NULL))
		return -EAGAIN;
	started = true;
	return 0;
}

static void g_close(void)
{
	int i, g;

	if (started) {
		pthread_mutex_lock(&lock);
		running = false;
		pthread_cond_signal(&wake);
		pthread_mutex_unlock(&lock);
		pthread_join(thread, NULL);
		started = false;
	}
	for (i = 0; i < NAXES; i++) {
		if (ax[i].have)
			write_phases(&ax[i], 0);
		for (g = 0; g < ax[i].ngrp; g++)
			close(ax[i].grp[g].fd);
		ax[i].ngrp = 0;
	}
}

static int g_move(int axis, int steps, int speed)
{
	struct gaxis *a = &ax[axis];

	if (!a->have)
		return -ENODEV;
	if (!steps)
		return 0;
	pthread_mutex_lock(&lock);
	a->dir = steps > 0 ? 1 : -1;
	a->remaining = steps > 0 ? steps : -steps;
	a->total = a->remaining;
	a->done = 0;
	a->speed = speed;
	clock_gettime(CLOCK_MONOTONIC, &a->next);
	ts_add_ns(&a->next, period_ns(a));
	a->active = true;
	pthread_cond_signal(&wake);
	pthread_mutex_unlock(&lock);
	return 0;
}

static int g_stop(int axis)
{
	struct gaxis *a = &ax[axis];

	if (!a->have)
		return 0;
	pthread_mutex_lock(&lock);
	if (a->active) {
		a->active = false;
		write_phases(a, 0);
	}
	pthread_mutex_unlock(&lock);
	return 0;
}

static int g_position(int axis, int *raw)
{
	pthread_mutex_lock(&lock);
	*raw = ax[axis].pos;
	pthread_mutex_unlock(&lock);
	return 0;
}

static int g_set_position(int axis, int raw)
{
	pthread_mutex_lock(&lock);
	ax[axis].pos = raw;
	pthread_mutex_unlock(&lock);
	return 0;
}

static int g_busy(int axis)
{
	int b;

	pthread_mutex_lock(&lock);
	b = ax[axis].active;
	pthread_mutex_unlock(&lock);
	return b;
}

const struct motor_backend backend_gpio = {
	.name = "gpio",
	.caps = MOTOR_CAP_SPEED | MOTOR_CAP_POSITION | MOTOR_CAP_HOMING,
	.min_move = 1,
	.open = g_open,
	.close = g_close,
	.move = g_move,
	.stop = g_stop,
	.position = g_position,
	.set_position = g_set_position,
	.busy = g_busy,
};
