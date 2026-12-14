/* A simulated two-axis motor for host runs of the whole daemon (make sim). */
#include <string.h>
#include <time.h>

#include "motors.h"

static struct {
	int pos, max;
	int remaining, dir, speed;
	long t0;
	int steps0;
	bool active;
} s[NAXES];
static int ircut_last = -1;

static long now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1000L + t.tv_nsec / 1000000L;
}

/* position follows the clock, so a stop lands mid-move */
static void advance(int a)
{
	long el;
	int n;

	if (!s[a].active)
		return;
	el = now_ms() - s[a].t0;
	n = (int)(el * s[a].speed / 1000);
	if (n >= s[a].steps0) {
		n = s[a].steps0;
		s[a].active = false;
	}
	s[a].pos += s[a].dir * (n - (s[a].steps0 - s[a].remaining));
	s[a].remaining = s[a].steps0 - n;
}

static int o(const struct motor_cfg *c)
{
	int i;

	memset(s, 0, sizeof(s));
	for (i = 0; i < NAXES; i++) {
		s[i].max = c->max[i];
		s[i].pos = c->max[i] / 2;
	}
	return 0;
}
static void cl(void) {}
static int mv(int a, int st, int sp)
{
	advance(a);
	s[a].dir = st > 0 ? 1 : -1;
	s[a].steps0 = s[a].remaining = st > 0 ? st : -st;
	s[a].speed = sp;
	s[a].t0 = now_ms();
	s[a].active = true;
	return 0;
}
static int st(int a)
{
	advance(a);
	s[a].active = false;
	return 0;
}
static int ps(int a, int *p)
{
	advance(a);
	*p = s[a].pos;
	return 0;
}
static int sp_(int a, int p) { s[a].pos = p; return 0; }
static int bz(int a)
{
	advance(a);
	return s[a].active;
}
static int ir(int day)
{
	ircut_last = day;
	return 0;
}

const struct motor_backend backend_sim = {
	.name = "sim", .caps = MOTOR_CAP_SPEED | MOTOR_CAP_POSITION | MOTOR_CAP_HOMING | MOTOR_CAP_IRCUT,
	.min_move = 1, .open = o, .close = cl, .move = mv, .stop = st, .position = ps,
	.set_position = sp_, .busy = bz, .ircut = ir,
};
