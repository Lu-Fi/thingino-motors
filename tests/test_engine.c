/* Host test of the motion engine against a fake backend. */
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <string.h>

#include "engine.h"

static int fails;
#define CHECK(c)                                                                  \
	do {                                                                      \
		if (!(c)) {                                                       \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);       \
			fails++;                                                  \
		}                                                                 \
	} while (0)

/* ---- fake backend: steps at `speed` steps/s of fake time ---- */
static long clk;
static struct {
	int pos, remaining, dir, speed;
	double frac;
	bool active, coil;
} fa[NAXES];
static long last;
static int stops[NAXES], set_pos_calls;

static void f_poll(void)
{
	long dt = clk - last;
	int i;

	last = clk;
	for (i = 0; i < NAXES; i++) {
		int n;

		if (!fa[i].active)
			continue;
		fa[i].frac += fa[i].speed * dt / 1000.0;
		n = (int)fa[i].frac;
		fa[i].frac -= n;
		if (n >= fa[i].remaining)
			n = fa[i].remaining;
		fa[i].pos += fa[i].dir * n;
		fa[i].remaining -= n;
		if (!fa[i].remaining) {
			fa[i].active = false;
			fa[i].coil = false;
		}
	}
}

static int f_open(const struct motor_cfg *c) { (void)c; return 0; }
static void f_close(void) {}
static int f_move(int a, int s, int sp)
{
	fa[a].dir = s > 0 ? 1 : -1;
	fa[a].remaining = s > 0 ? s : -s;
	fa[a].speed = sp;
	fa[a].frac = 0;
	fa[a].active = fa[a].coil = true;
	return 0;
}
static int f_stop(int a)
{
	if (fa[a].active)
		stops[a]++;
	fa[a].active = fa[a].coil = false;
	return 0;
}
static int f_position(int a, int *p) { *p = fa[a].pos; return 0; }
static int f_setpos(int a, int p) { fa[a].pos = p; set_pos_calls++; return 0; }
static int range_seen[NAXES];
static void f_set_range(int a, int max) { range_seen[a] = max; }
static int f_busy(int a) { return fa[a].active; }

static int fb_lo, fb_hi;
static void f_speed_range(int *lo, int *hi) { *lo = fb_lo; *hi = fb_hi; }
static struct motor_backend fb = {
	.name = "fake", .caps = MOTOR_CAP_SPEED | MOTOR_CAP_POSITION | MOTOR_CAP_HOMING,
	.min_move = 1, .open = f_open, .close = f_close, .move = f_move, .stop = f_stop,
	.position = f_position, .set_position = f_setpos, .busy = f_busy, .poll = f_poll, .set_range = f_set_range,
};

static int ir_calls, ir_present;
static int f_ircut(int day) { (void)day; ir_calls++; return 0; }
static int f_ir_present(void) { return ir_present; }

static struct engine e;

static void setup(bool ix, bool iy)
{
	struct motor_cfg c;

	memset(&c, 0, sizeof(c));
	memset(fa, 0, sizeof(fa));
	memset(stops, 0, sizeof(stops));
	set_pos_calls = 0;
	c.max[AX_PAN] = 1000;
	c.max[AX_TILT] = 400;
	c.speed[AX_PAN] = c.speed[AX_TILT] = 500;
	fa[AX_PAN].pos = 500;
	fa[AX_TILT].pos = 200;
	clk = last = 0;
	engine_init(&e, &fb, &c, ix, iy);
	engine_set_home(&e, true, 300, 100);
}

static void run(long ms)
{
	long end = clk + ms;

	while (clk < end) {
		clk += 20;
		engine_tick(&e, clk);
		CHECK(!(fa[AX_PAN].coil && !fa[AX_PAN].active));
	}
}

static void test_goto_and_clamp(void)
{
	struct motor_status s;

	setup(false, false);
	CHECK(engine_goto(&e, true, 700, true, 100, 0) == 0);
	run(2000);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 700 && s.pos[AX_TILT] == 100 && !s.busy);
	CHECK(engine_goto(&e, true, 5000, true, -50, 0) == 0);
	run(4000);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 1000 && s.pos[AX_TILT] == 0);
	/* absent axis stays */
	CHECK(engine_goto(&e, true, 10, false, 0, 0) == 0);
	run(4000);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 10 && s.pos[AX_TILT] == 0);
}

static void test_inversion(void)
{
	struct motor_status s;

	setup(true, false);
	/* raw 500 -> logical 500; logical goto 700 means raw 300 */
	CHECK(engine_goto(&e, true, 700, false, 0, 0) == 0);
	run(2000);
	CHECK(fa[AX_PAN].pos == 300);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 700);
	/* relative +50 logical is raw -50 */
	CHECK(engine_move(&e, 50, 0, 0) == 0);
	run(1000);
	CHECK(fa[AX_PAN].pos == 250);
}

static void test_relative_accumulates(void)
{
	setup(false, false);
	CHECK(engine_move(&e, 100, 0, 0) == 0);
	run(60);
	CHECK(fa[AX_PAN].active);
	CHECK(engine_move(&e, 100, 0, 0) == 0); /* from the target, not the position */
	run(2000);
	CHECK(fa[AX_PAN].pos == 700);
}

static void test_speed_limit(void)
{
	setup(false, false);
	CHECK(engine_goto(&e, true, 900, false, 0, 9999) == 0);
	CHECK(fa[AX_PAN].speed == 500);
	CHECK(engine_set_speed(&e, AX_PAN, 100) == 0);
	CHECK(engine_goto(&e, true, 100, false, 0, 0) == 0);
	CHECK(fa[AX_PAN].speed == 100);
	CHECK(engine_set_speed(&e, -1, 0) < 0);
	/* a backend with a narrower range: limits and status follow it */
	fb_lo = 100;
	fb_hi = 400;
	fb.speed_range = f_speed_range;
	setup(false, false);
	CHECK(engine_goto(&e, true, 900, false, 0, 0) == 0);
	CHECK(fa[AX_PAN].speed == 400);
	CHECK(engine_goto(&e, true, 100, false, 0, 20) == 0);
	CHECK(fa[AX_PAN].speed == 100);
	CHECK(engine_set_speed(&e, AX_PAN, 50) < 0 && strstr(e.err, "100..400"));
	CHECK(engine_set_speed(&e, AX_PAN, 500) < 0);
	fb.speed_range = NULL;
}

static void test_stop(void)
{
	struct motor_status s;

	setup(false, false);
	CHECK(engine_goto(&e, true, 1000, false, 0, 0) == 0);
	run(500);
	engine_stop(&e);
	engine_status(&e, &s);
	CHECK(!s.busy && s.pos[AX_PAN] > 500 && s.pos[AX_PAN] < 1000);
}

static void test_continuous_lease(void)
{
	struct motor_status s;
	long t0;

	setup(false, false);
	CHECK(engine_continuous(&e, 1.0, 0, 500, clk) == 0);
	run(200);
	CHECK(fa[AX_PAN].active && fa[AX_PAN].speed == 500);
	/* renewals keep it going past the first lease */
	for (t0 = 0; t0 < 1500; t0 += 200) {
		run(200);
		CHECK(engine_continuous(&e, 1.0, 0, 500, clk) == 0);
	}
	CHECK(stops[AX_PAN] == 0);
	/* travel ends at the limit by itself */
	run(1500);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 1000 && !s.busy);

	/* a dropped renewal stops within the lease */
	setup(false, false);
	CHECK(engine_continuous(&e, -1.0, 0, 500, clk) == 0);
	run(300);
	CHECK(fa[AX_PAN].active);
	run(300);
	CHECK(!fa[AX_PAN].active);
	engine_status(&e, &s);
	CHECK(!s.continuous && s.pos[AX_PAN] < 500 && s.pos[AX_PAN] > 100);

	/* explicit stop */
	setup(true, false);
	CHECK(engine_continuous(&e, 0.5, 0, 5000, clk) == 0);
	CHECK(fa[AX_PAN].speed == 250 && fa[AX_PAN].dir == -1); /* inverted: logical + is raw - */
	run(200);
	engine_stop(&e);
	CHECK(!fa[AX_PAN].active);
}

static void test_calibrate(void)
{
	struct motor_status s;

	setup(false, false);
	fa[AX_PAN].pos = 123; /* the counter is wrong on purpose */
	CHECK(engine_calibrate(&e, clk) == 0);
	CHECK(engine_goto(&e, true, 1, false, 0, 0) < 0); /* refused while calibrating */
	run(10);
	engine_status(&e, &s);
	CHECK(s.calibrating && s.busy);
	run(20000);
	engine_status(&e, &s);
	CHECK(!s.calibrating && !s.busy);
	CHECK(set_pos_calls == 2);
	CHECK(s.pos[AX_PAN] == 300 && s.pos[AX_TILT] == 100); /* the home preset */
	/* a slam from 123 over a 1000 range overshoots: counter was re-anchored */
	fb.caps &= ~MOTOR_CAP_HOMING;
	CHECK(engine_calibrate(&e, clk) < 0);
	fb.caps |= MOTOR_CAP_HOMING;
}

static void test_view_flip(void)
{
	struct motor_status s;

	setup(false, false);
	engine_set_view(&e, true, false);
	/* screen-relative: a mirrored picture reverses the pan, tilt is untouched */
	CHECK(engine_move(&e, 100, 50, 0) == 0);
	run(2000);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 400 && s.pos[AX_TILT] == 250);
	/* absolute commands stay mechanical */
	CHECK(engine_goto(&e, true, 700, true, 100, 0) == 0);
	run(2000);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 700 && s.pos[AX_TILT] == 100);
	CHECK(engine_home(&e) == 0);
	run(2000);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 300 && s.pos[AX_TILT] == 100);
	/* continuous follows the picture too */
	CHECK(engine_continuous(&e, 1.0, 0, 500, clk) == 0);
	CHECK(fa[AX_PAN].dir == -1);
	engine_stop(&e);
	engine_set_view(&e, false, true);
	CHECK(engine_continuous(&e, 0, 1.0, 500, clk) == 0);
	CHECK(fa[AX_TILT].dir == -1);
	engine_stop(&e);
	/* flipping both with an inverted mount composes */
	setup(true, false);
	engine_set_view(&e, true, false);
	CHECK(engine_move(&e, 100, 0, 0) == 0);
	run(1000);
	CHECK(fa[AX_PAN].pos == 600); /* logical -100 on a mirrored mount: raw +100 */
}

static void test_status_changes(void)
{
	setup(false, false);
	CHECK(!engine_tick(&e, clk + 20));
	engine_goto(&e, true, 600, false, 0, 0);
	CHECK(engine_tick(&e, clk + 40));
}

static void test_ircut_caps(void)
{
	const char *msg;

	setup(false, false);
	/* no ircut op: no cap, and the command is refused clearly */
	CHECK(!(engine_caps(&e) & MOTOR_CAP_IRCUT));
	CHECK(engine_ircut(&e, 1) == -ENOTSUP);
	msg = e.err;
	CHECK(msg && strstr(msg, "not supported by this backend"));
	/* an op the camera has no path for (vendor without a node) */
	fb.ircut = f_ircut;
	fb.caps |= MOTOR_CAP_IRCUT;
	fb.ircut_present = f_ir_present;
	ir_present = 0;
	ir_calls = 0;
	CHECK(!(engine_caps(&e) & MOTOR_CAP_IRCUT));
	CHECK(engine_ircut(&e, 0) == -ENOTSUP && ir_calls == 0);
	/* the node appears */
	ir_present = 1;
	CHECK(engine_caps(&e) & MOTOR_CAP_IRCUT);
	CHECK(engine_ircut(&e, 0) == 0 && ir_calls == 1);
	/* own registers (no presence hook) */
	fb.ircut_present = NULL;
	CHECK(engine_caps(&e) & MOTOR_CAP_IRCUT);
	CHECK(engine_caps(&e) & MOTOR_CAP_SPEED);
	fb.ircut = NULL;
	fb.caps &= ~MOTOR_CAP_IRCUT;
}

/* a goto or move that leaves a continuous axis alone stops it: it has no lease any more */
static void test_goto_ends_other_continuous(void)
{
	setup(false, false);
	CHECK(engine_continuous(&e, 0, 1.0, 300, clk) == 0);
	run(100);
	CHECK(fa[AX_TILT].active);
	CHECK(engine_goto(&e, true, 600, false, 0, 0) == 0);
	run(60);
	CHECK(!fa[AX_TILT].active); /* stopped, not running on to the end */
	run(1500);
	CHECK(fa[AX_TILT].pos < 300 && fa[AX_PAN].pos == 600);

	setup(false, false);
	CHECK(engine_continuous(&e, 0, -1.0, 300, clk) == 0);
	run(100);
	CHECK(engine_move(&e, 0, 0, 0) == 0);
	run(60);
	CHECK(!fa[AX_TILT].active);
	run(1000);
	CHECK(fa[AX_TILT].pos > 100);
}

/* reload with a new travel reaches the backend too */
static void test_set_range(void)
{
	int max[NAXES] = { 1200, 400 };
	struct motor_status s;

	setup(false, false);
	range_seen[AX_PAN] = range_seen[AX_TILT] = 0;
	engine_set_range(&e, max);
	CHECK(range_seen[AX_PAN] == 1200 && range_seen[AX_TILT] == 0);
	CHECK(engine_goto(&e, true, 1200, false, 0, 0) == 0);
	run(3000);
	engine_status(&e, &s);
	CHECK(s.pos[AX_PAN] == 1200 && s.max[AX_PAN] == 1200);
}

int main(void)
{
	test_goto_and_clamp();
	test_inversion();
	test_relative_accumulates();
	test_speed_limit();
	test_stop();
	test_continuous_lease();
	test_calibrate();
	test_view_flip();
	test_status_changes();
	test_ircut_caps();
	test_goto_ends_other_continuous();
	test_set_range();
	printf(fails ? "engine: %d FAILED\n" : "engine: all passed\n", fails);
	return fails != 0;
}
