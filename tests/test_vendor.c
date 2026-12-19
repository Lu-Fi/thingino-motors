/*
 * vendor backend against a fake /dev/motor that follows the ingenic-sdk
 * motor.c ioctl semantics (moves complete at once, MOTOR_RESET sets the
 * counter and then drives to max/2).
 */
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <syslog.h>
#include <unistd.h>

#include "motors.h"

static struct {
	int x, y, xmax, ymax, speed;
	long moved; /* steps the head really drove */
	int resets;
	int running; /* STATUS reads that still say running (the timer tick lag) */
	int speeds[8]; /* MOTOR_SPEED values seen */
	int nspeeds;
	bool pp; /* behave like motors-pp: 1..2000 steps/s */
} k;

static int fake_open(const char *p, int fl, ...)
{
	(void)fl;
	if (!strcmp(p, "/dev/motor"))
		return 42;
	errno = ENOENT;
	return -1;
}

static int fake_close(int fd)
{
	(void)fd;
	return 0;
}

static int fake_access(const char *p, int m)
{
	(void)m;
	return strstr(p, "nolimits") ? 0 : -1;
}

static int mod8(int v)
{
	return ((v % 8) + 8) % 8;
}

static void drive(int dx, int dy)
{
	k.x += dx;
	k.y += dy;
	k.moved += labs(dx) + labs(dy);
}

static int fake_ioctl(int fd, unsigned long req, ...)
{
	va_list ap;
	void *arg;

	(void)fd;
	va_start(ap, req);
	arg = va_arg(ap, void *);
	va_end(ap);
	switch (req) {
	case 0x1: /* STOP */
		return 0;
	case 0x2: { /* RESET */
		unsigned *r = arg; /* x_max, y_max, x_cur, y_cur */

		k.resets++;
		if (r[0] && r[1] && r[0] >= r[2] && r[1] >= r[3]) {
			k.xmax = (int)r[0];
			k.ymax = (int)r[1];
			k.x = (int)r[2];
			k.y = (int)r[3];
		}
		drive((k.xmax >> 1) - k.x, (k.ymax >> 1) - k.y); /* motor_ops_goback */
		return 0;
	}
	case 0x3: { /* MOVE */
		int *s = arg;

		drive(s[0], s[1]);
		return 0;
	}
	case 0x4: { /* STATUS */
		int *m = arg;

		memset(m, 0, 6 * sizeof(int));
		m[0] = k.x;
		m[1] = k.y;
		if (k.running > 0) {
			m[2] = 1;
			k.running--;
		}
		m[3] = k.speed;
		return 0;
	}
	case 0x5: /* SPEED: motor.c keeps 100..900 only, motors-pp 1..2000 */
		if (k.nspeeds < 8)
			k.speeds[k.nspeeds++] = *(int *)arg;
		if (*(int *)arg >= (k.pp ? 1 : 100) && *(int *)arg <= (k.pp ? 2000 : 900))
			k.speed = *(int *)arg;
		return 0;
	default: /* no MOTOR_SPEED_AXIS in the SDK driver */
		errno = EINVAL;
		return -1;
	}
}

#define open(...) fake_open(__VA_ARGS__)
#define close(f) fake_close(f)
#define access(p, m) fake_access(p, m)
#define ioctl(...) fake_ioctl(__VA_ARGS__)
#include "../src/backend_vendor.c"
#undef open
#undef close
#undef access
#undef ioctl

static int fails;
#define CHECK(c, ...)                                              \
	do {                                                       \
		if (!(c)) {                                        \
			printf("FAIL %s:%d: ", __FILE__, __LINE__); \
			printf(__VA_ARGS__);                       \
			printf("\n");                              \
			fails++;                                   \
		}                                                  \
	} while (0)

static int pos(int ax)
{
	int p = -99999;

	backend_vendor.position(ax, &p);
	return p;
}

static void cfg_t41(struct motor_cfg *c, bool limitless)
{
	memset(c, 0, sizeof(*c));
	c->max[AX_PAN] = 3650;
	c->max[AX_TILT] = 1200;
	c->speed[AX_PAN] = c->speed[AX_TILT] = 900;
	c->limitless = limitless;
	c->gpio_switch = -1;
}

/* calibrate on a limitless kernel: SLAM, zero, restart */
static void test_calibrate_survives_restart(void)
{
	struct motor_cfg c;
	int ax;

	cfg_t41(&c, true);
	memset(&k, 0, sizeof(k));
	k.x = 1825;
	k.y = 603;
	CHECK(backend_vendor.open(&c) == 0, "open");
	CHECK(pos(AX_PAN) == 1825 && pos(AX_TILT) == 603, "start keeps the kernel counter");
	/* the engine's SLAM: a full range down, the head stalls on the stop */
	for (ax = 0; ax < NAXES; ax++)
		backend_vendor.move(ax, -c.max[ax], 900);
	backend_vendor.poll();
	CHECK(k.x == -1825 && k.y == -597, "kernel counted through the stop (%d,%d)", k.x, k.y);
	CHECK(!backend_vendor.busy(AX_PAN) && !backend_vendor.busy(AX_TILT), "idle");
	k.moved = 0;
	backend_vendor.set_position(AX_PAN, 0);
	backend_vendor.set_position(AX_TILT, 0);
	CHECK(pos(AX_PAN) == 0 && pos(AX_TILT) == 0, "zero after calibrate (%d,%d)", pos(AX_PAN), pos(AX_TILT));
	CHECK(k.moved == 0, "re-anchoring drove %ld steps", k.moved);
	CHECK(k.x >= 0 && k.x <= 7 && k.y >= 0 && k.y <= 7, "kernel counter holds the zero (%d,%d)", k.x, k.y);
	CHECK(mod8(k.x) == mod8(-1825) && mod8(k.y) == mod8(-597), "coil phase kept");
	/* drive to 1000,500 and restart the daemon */
	backend_vendor.move(AX_PAN, 1000, 900);
	backend_vendor.move(AX_TILT, 500, 900);
	backend_vendor.poll();
	CHECK(pos(AX_PAN) == 1000 && pos(AX_TILT) == 500, "moved (%d,%d)", pos(AX_PAN), pos(AX_TILT));
	backend_vendor.close();
	CHECK(backend_vendor.open(&c) == 0, "reopen");
	CHECK(abs(pos(AX_PAN) - 1000) <= 7 && abs(pos(AX_TILT) - 500) <= 7,
	      "position survives a restart (%d,%d)", pos(AX_PAN), pos(AX_TILT));
	backend_vendor.close();
}

/* the kernel still says running right after the last step: rebase waits */
static void test_rebase_waits_for_idle(void)
{
	struct motor_cfg c;
	int ax;

	cfg_t41(&c, true);
	memset(&k, 0, sizeof(k));
	k.x = 1825;
	k.y = 600;
	CHECK(backend_vendor.open(&c) == 0, "open");
	for (ax = 0; ax < NAXES; ax++)
		backend_vendor.move(ax, -c.max[ax], 900);
	backend_vendor.poll();
	CHECK(!backend_vendor.busy(AX_PAN) && !backend_vendor.busy(AX_TILT), "idle");
	k.running = 3; /* the two set_position reads and the rebase read */
	backend_vendor.set_position(AX_PAN, 0);
	backend_vendor.set_position(AX_TILT, 0);
	CHECK(k.resets == 0 && pos(AX_PAN) == 0 && pos(AX_TILT) == 0, "zero at once, rebase deferred");
	/* the engine's home move starts in the same tick */
	backend_vendor.move(AX_PAN, 1825, 900);
	backend_vendor.move(AX_TILT, 600, 900);
	backend_vendor.poll();
	CHECK(pos(AX_PAN) == 1825 && pos(AX_TILT) == 600, "home (%d,%d)", pos(AX_PAN), pos(AX_TILT));
	/* the daemon's last tick of the move: the kernel still says running */
	k.moved = 0;
	k.running = 1;
	CHECK(backend_vendor.busy(AX_PAN) == 1, "busy until the kernel is idle");
	CHECK(k.resets == 0, "no rebase while running");
	/* the next tick, with no poll() in between */
	CHECK(backend_vendor.busy(AX_PAN) == 0 && backend_vendor.busy(AX_TILT) == 0, "idle");
	CHECK(k.resets == 1 && k.moved == 0, "rebase once idle, no drive (%d, %ld)", k.resets, k.moved);
	CHECK(abs(k.x - 1825) <= 7 && abs(k.y - 600) <= 7, "kernel holds the position (%d,%d)", k.x, k.y);
	backend_vendor.close();
	CHECK(backend_vendor.open(&c) == 0, "reopen");
	CHECK(abs(pos(AX_PAN) - 1825) <= 7 && abs(pos(AX_TILT) - 600) <= 7, "restart keeps it (%d,%d)",
	      pos(AX_PAN), pos(AX_TILT));
	backend_vendor.close();
}

/* a daemon stop while the zero still waits keeps it */
static void test_close_keeps_due_rebase(void)
{
	struct motor_cfg c;
	int ax;

	cfg_t41(&c, true);
	memset(&k, 0, sizeof(k));
	k.x = 1825;
	k.y = 600;
	CHECK(backend_vendor.open(&c) == 0, "open");
	for (ax = 0; ax < NAXES; ax++)
		backend_vendor.move(ax, -c.max[ax], 900);
	backend_vendor.poll();
	backend_vendor.busy(AX_PAN);
	backend_vendor.busy(AX_TILT);
	k.running = 3;
	backend_vendor.set_position(AX_PAN, 0);
	backend_vendor.set_position(AX_TILT, 0);
	CHECK(k.resets == 0, "rebase deferred");
	backend_vendor.close();
	CHECK(k.resets == 1, "close runs the due rebase");
	CHECK(backend_vendor.open(&c) == 0, "reopen");
	CHECK(abs(pos(AX_PAN)) <= 7 && abs(pos(AX_TILT)) <= 7, "zero kept (%d,%d)", pos(AX_PAN), pos(AX_TILT));
	backend_vendor.close();
}

/* a 3.10 kernel without nolimits keeps its MOTOR_RESET anchor (drives home) */
static void test_anchor_mode_unchanged(void)
{
	struct motor_cfg c;

	cfg_t41(&c, false);
	memset(&k, 0, sizeof(k));
	k.x = 100;
	k.y = 100;
	CHECK(backend_vendor.open(&c) == 0, "open");
	backend_vendor.set_position(AX_PAN, 0);
	backend_vendor.set_position(AX_TILT, 0);
	CHECK(k.resets == 1 && k.x == 1825 && k.y == 600, "anchor reset (%d,%d)", k.x, k.y);
	backend_vendor.close();
}

/* one kernel speed: only the moving axis picks it */
static void test_single_speed(void)
{
	struct motor_cfg c;

	cfg_t41(&c, true);
	memset(&k, 0, sizeof(k));
	k.x = 1000;
	k.y = 500;
	CHECK(backend_vendor.open(&c) == 0, "open");
	{
		int lo, hi;

		backend_vendor.speed_range(&lo, &hi);
		CHECK(lo == 100 && hi == 900, "motor.c takes 100..900 (%d..%d)", lo, hi);
	}
	k.nspeeds = 0;
	backend_vendor.move(AX_PAN, 10, 300);
	backend_vendor.poll();
	backend_vendor.move(AX_TILT, 10, 900);
	backend_vendor.poll();
	CHECK(k.nspeeds == 2 && k.speeds[0] == 300 && k.speeds[1] == 900,
	      "tilt-only move runs at the tilt speed (%d, %d)", k.speeds[0], k.speeds[1]);
	backend_vendor.move(AX_PAN, 10, 300);
	backend_vendor.move(AX_TILT, 10, 900);
	backend_vendor.poll();
	CHECK(k.nspeeds == 3 && k.speeds[2] == 300, "both axes share the slower speed");
	backend_vendor.close();
}

/* motors-pp takes 1..2000: the probe finds it, and the old speed comes back */
static void test_speed_probe_pp(void)
{
	struct motor_cfg c;
	int lo, hi;

	cfg_t41(&c, true);
	memset(&k, 0, sizeof(k));
	k.pp = true;
	k.speed = 600;
	CHECK(backend_vendor.open(&c) == 0, "open");
	backend_vendor.speed_range(&lo, &hi);
	CHECK(lo == 1 && hi == 2000, "motors-pp 1..2000 (%d..%d)", lo, hi);
	CHECK(k.speed == 600, "speed restored (%d)", k.speed);
	backend_vendor.close();
}

int main(void)
{
	openlog("test_vendor", LOG_PERROR, LOG_USER);
	test_calibrate_survives_restart();
	test_rebase_waits_for_idle();
	test_close_keeps_due_rebase();
	test_anchor_mode_unchanged();
	test_single_speed();
	test_speed_probe_pp();
	if (fails)
		printf("vendor: %d failed\n", fails);
	else
		printf("vendor: all passed\n");
	return fails != 0;
}
