#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "engine.h"

static int clampi(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

static int mirror(const struct engine *e, int ax, int v)
{
	return e->inv[ax] && e->cfg.max[ax] > 0 ? e->cfg.max[ax] - v : v;
}

static int raw_pos(struct engine *e, int ax)
{
	int p = 0;

	if (e->be->position(ax, &p))
		p = e->cfg.max[ax] / 2;
	return clampi(p, 0, e->cfg.max[ax]);
}

/* the range the backend's hardware really runs */
static int be_min(const struct engine *e)
{
	return e->speed_lo;
}

static int be_max(const struct engine *e)
{
	return e->speed_hi;
}

static int axis_limit(const struct engine *e, int ax)
{
	int lim = e->cfg.speed[ax] > 0 ? e->cfg.speed[ax] : MOTOR_SPEED_DEFAULT;

	return clampi(lim, be_min(e), be_max(e));
}

/* req > 0 is a request in steps/s, never above the axis limit */
static int eff_speed(const struct engine *e, int ax, int req)
{
	int lim = axis_limit(e, ax);

	if (req <= 0)
		req = e->speed_ov[ax] > 0 ? e->speed_ov[ax] : lim;
	return clampi(req, be_min(e), lim);
}

static int fail(struct engine *e, int err, const char *msg)
{
	e->err = msg;
	return -err;
}

void engine_init(struct engine *e, const struct motor_backend *be,
		 const struct motor_cfg *cfg, bool inv_x, bool inv_y)
{
	memset(e, 0, sizeof(*e));
	e->be = be;
	e->cfg = *cfg;
	e->inv[AX_PAN] = inv_x;
	e->inv[AX_TILT] = inv_y;
	e->target[AX_PAN] = e->target[AX_TILT] = -1;
	e->speed_lo = MOTOR_SPEED_MIN;
	e->speed_hi = MOTOR_SPEED_MAX;
	if (be->speed_range)
		be->speed_range(&e->speed_lo, &e->speed_hi);
	engine_status(e, &e->last);
}

void engine_set_view(struct engine *e, bool hflip, bool vflip)
{
	e->view[AX_PAN] = hflip;
	e->view[AX_TILT] = vflip;
}

void engine_set_home(struct engine *e, bool have, int x, int y)
{
	e->have_home = have;
	e->home[AX_PAN] = x;
	e->home[AX_TILT] = y;
}

void engine_set_range(struct engine *e, const int max[NAXES])
{
	int ax;

	for (ax = 0; ax < NAXES; ax++) {
		if (max[ax] <= 0 || max[ax] == e->cfg.max[ax])
			continue;
		if (e->be->busy(ax) > 0)
			e->be->stop(ax);
		e->cont[ax] = false;
		e->target[ax] = -1;
		e->cfg.max[ax] = max[ax];
		if (e->be->set_range)
			e->be->set_range(ax, max[ax]);
	}
}

/* raw target, no calibration check */
static int axis_goto_raw(struct engine *e, int ax, int traw, int speed)
{
	int cur, delta, ret;

	traw = clampi(traw, 0, e->cfg.max[ax]);
	if (e->be->busy(ax) > 0)
		e->be->stop(ax);
	cur = raw_pos(e, ax);
	delta = traw - cur;
	e->target[ax] = delta ? traw : -1;
	if (!delta)
		return 0;
	ret = e->be->move(ax, delta, eff_speed(e, ax, speed));
	if (ret) {
		e->target[ax] = -1;
		return fail(e, -ret, "backend move failed");
	}
	return 0;
}

static void cont_clear(struct engine *e)
{
	e->cont[AX_PAN] = e->cont[AX_TILT] = false;
	e->lease_deadline = 0;
}

static int goto_logical(struct engine *e, bool hx, int x, bool hy, int y, int speed)
{
	int ret = 0, ax;
	bool h[NAXES] = { hx, hy };

	/* a continuous axis this command does not retarget has no lease any more */
	for (ax = 0; ax < NAXES; ax++)
		if (e->cont[ax] && !h[ax]) {
			e->be->stop(ax);
			e->target[ax] = -1;
		}
	cont_clear(e);
	if (hx)
		ret = axis_goto_raw(e, AX_PAN, mirror(e, AX_PAN, clampi(x, 0, e->cfg.max[AX_PAN])), speed);
	if (!ret && hy)
		ret = axis_goto_raw(e, AX_TILT, mirror(e, AX_TILT, clampi(y, 0, e->cfg.max[AX_TILT])), speed);
	return ret;
}

int engine_goto(struct engine *e, bool hx, int x, bool hy, int y, int speed)
{
	if (e->cal)
		return fail(e, EBUSY, "calibrating");
	return goto_logical(e, hx, x, hy, y, speed);
}

/* logical position the axis is heading for, or sits at */
static int logical_base(struct engine *e, int ax)
{
	int raw = e->target[ax] >= 0 && e->be->busy(ax) > 0 ? e->target[ax] : raw_pos(e, ax);

	return mirror(e, ax, raw);
}

int engine_move(struct engine *e, int dx, int dy, int speed)
{
	bool hx = dx != 0, hy = dy != 0;
	int tx = 0, ty = 0;

	if (e->cal)
		return fail(e, EBUSY, "calibrating");
	/* relative moves are what the viewer sees: a mirrored picture flips them */
	if (e->view[AX_PAN])
		dx = -dx;
	if (e->view[AX_TILT])
		dy = -dy;
	if (hx)
		tx = logical_base(e, AX_PAN) + dx;
	if (hy)
		ty = logical_base(e, AX_TILT) + dy;
	return goto_logical(e, hx, tx, hy, ty, speed);
}

int engine_continuous(struct engine *e, double vx, double vy, int lease_ms,
		      long now)
{
	double v[NAXES] = { vx, vy };
	int ax;

	if (e->cal)
		return fail(e, EBUSY, "calibrating");
	if (lease_ms <= 0)
		lease_ms = 500;
	for (ax = 0; ax < NAXES; ax++)
		if (e->view[ax])
			v[ax] = -v[ax];
	for (ax = 0; ax < NAXES; ax++) {
		double a = v[ax] < 0 ? -v[ax] : v[ax];
		int dir = v[ax] > 0 ? 1 : v[ax] < 0 ? -1 : 0;
		int speed = 0, traw;
		bool same;

		if (!dir) {
			if (e->cont[ax]) {
				e->be->stop(ax);
				e->cont[ax] = false;
				e->target[ax] = -1;
			}
			continue;
		}
		speed = a <= 1.0 ? (int)(a * axis_limit(e, ax) + 0.5) : (int)a;
		speed = eff_speed(e, ax, speed < 1 ? 1 : speed);
		same = e->cont[ax] && e->cont_dir[ax] == dir && e->cont_speed[ax] == speed;
		e->cont[ax] = true;
		e->cont_dir[ax] = dir;
		e->cont_speed[ax] = speed;
		if (same && e->be->busy(ax) > 0)
			continue; /* a renewal: only the lease moves */
		/* logical + is raw - on an inverted axis */
		traw = (dir > 0) != e->inv[ax] ? e->cfg.max[ax] : 0;
		if (axis_goto_raw(e, ax, traw, speed)) {
			e->cont[ax] = false;
			return -EIO;
		}
	}
	e->lease_deadline = e->cont[AX_PAN] || e->cont[AX_TILT] ? now + lease_ms : 0;
	return 0;
}

int engine_stop(struct engine *e)
{
	int ax;

	e->cal = CAL_NONE;
	cont_clear(e);
	for (ax = 0; ax < NAXES; ax++) {
		e->be->stop(ax);
		e->target[ax] = -1;
	}
	return 0;
}

static int home_goto(struct engine *e)
{
	int x = e->have_home ? e->home[AX_PAN] : e->cfg.max[AX_PAN] / 2;
	int y = e->have_home ? e->home[AX_TILT] : e->cfg.max[AX_TILT] / 2;

	return goto_logical(e, true, x, true, y, 0);
}

int engine_home(struct engine *e)
{
	if (e->cal)
		return fail(e, EBUSY, "calibrating");
	return home_goto(e);
}

int engine_calibrate(struct engine *e, long now)
{
	int ax, ret;
	long ms = 0;

	if (!(e->be->caps & MOTOR_CAP_HOMING))
		return fail(e, ENOTSUP, "backend cannot calibrate");
	if (e->cal)
		return fail(e, EBUSY, "already calibrating");
	cont_clear(e);
	for (ax = 0; ax < NAXES; ax++) {
		int sp = eff_speed(e, ax, 0);
		long t = (long)e->cfg.max[ax] * 1000 / sp;

		if (t > ms)
			ms = t;
		if (e->be->busy(ax) > 0)
			e->be->stop(ax);
		/* a full range from wherever it is reaches the 0 end stop */
		ret = e->be->move(ax, -e->cfg.max[ax], sp);
		if (ret) {
			engine_stop(e);
			return fail(e, -ret, "backend move failed");
		}
		e->target[ax] = 0;
	}
	e->cal = CAL_SLAM;
	e->cal_deadline = now + ms * 3 / 2 + 10000;
	return 0;
}

int engine_set_speed(struct engine *e, int axis, int speed)
{
	int ax;

	if (speed < be_min(e) || speed > be_max(e)) {
		snprintf(e->errbuf, sizeof(e->errbuf), "speed out of range (%d..%d)", be_min(e), be_max(e));
		return fail(e, EINVAL, e->errbuf);
	}
	for (ax = 0; ax < NAXES; ax++)
		if (axis < 0 || axis == ax)
			e->speed_ov[ax] = speed;
	return 0;
}

unsigned engine_caps(const struct engine *e)
{
	unsigned caps = e->be->caps;

	if (!e->be->ircut || (e->be->ircut_present && !e->be->ircut_present()))
		caps &= ~MOTOR_CAP_IRCUT;
	return caps;
}

int engine_ircut(struct engine *e, int day)
{
	if (!(engine_caps(e) & MOTOR_CAP_IRCUT))
		return fail(e, ENOTSUP, "ircut not supported by this backend");
	return e->be->ircut(day) ? fail(e, EIO, "ir-cut drive failed") : 0;
}

static bool any_busy(struct engine *e)
{
	return e->be->busy(AX_PAN) > 0 || e->be->busy(AX_TILT) > 0;
}

bool engine_tick(struct engine *e, long now)
{
	struct motor_status st;
	int ax;

	if (e->be->poll)
		e->be->poll();

	if (e->lease_deadline && now >= e->lease_deadline) {
		for (ax = 0; ax < NAXES; ax++)
			if (e->cont[ax]) {
				e->be->stop(ax);
				e->target[ax] = -1;
			}
		cont_clear(e);
	}

	if (e->cal == CAL_SLAM) {
		if (!any_busy(e)) {
			/* both axes sit on the end stop: that is zero */
			for (ax = 0; ax < NAXES; ax++)
				e->be->set_position(ax, 0);
			e->cal = CAL_HOME;
			e->cal_deadline = now + 120000;
			home_goto(e);
		} else if (now >= e->cal_deadline) {
			engine_stop(e);
		}
	} else if (e->cal == CAL_HOME) {
		if (!any_busy(e) || now >= e->cal_deadline)
			e->cal = CAL_NONE;
	}

	for (ax = 0; ax < NAXES; ax++)
		if (e->target[ax] >= 0 && e->be->busy(ax) <= 0)
			e->target[ax] = -1;

	engine_status(e, &st);
	if (memcmp(&st, &e->last, sizeof(st)) == 0)
		return false;
	e->last = st;
	return true;
}

void engine_status(struct engine *e, struct motor_status *st)
{
	int ax;

	memset(st, 0, sizeof(*st));
	for (ax = 0; ax < NAXES; ax++) {
		st->max[ax] = e->cfg.max[ax];
		st->speed[ax] = eff_speed(e, ax, 0);
		st->pos[ax] = mirror(e, ax, raw_pos(e, ax));
		st->moving[ax] = e->be->busy(ax) > 0;
	}
	st->calibrating = e->cal != CAL_NONE;
	st->continuous = e->cont[AX_PAN] || e->cont[AX_TILT];
	st->busy = st->moving[AX_PAN] || st->moving[AX_TILT] || st->calibrating;
}
