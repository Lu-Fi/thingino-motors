/*
 * vendor backend: the SDK's /dev/motor ioctl ABI (motor.ko on 3.10 / 4.4, and
 * the chip modules that fake it). The kernel counts steps and ramps; one
 * MOTOR_MOVE carries both axes, so moves are collected and sent together
 * from poll(), with the remaining steps of an axis that is already running.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <syslog.h>
#include <unistd.h>

#include "motors.h"

#define IOC_STOP 0x1
#define IOC_RESET 0x2
#define IOC_MOVE 0x3
#define IOC_STATUS 0x4
#define IOC_SPEED 0x5
#define IOC_SPEED_AXIS 0x8

struct motor_message {
	int x, y;
	int status; /* 1 running */
	int speed;
	unsigned int x_max_steps, y_max_steps;
};

struct steps2 {
	int x, y;
};

struct reset_data {
	unsigned int x_max, y_max, x_cur, y_cur;
};

struct axis_speed {
	int x, y;
};

struct vaxis {
	int offset;	/* raw = kernel counter + offset */
	int tgt;	/* kernel counter the running move ends at */
	bool active;	/* sent to the kernel, not yet done */
	bool pending;	/* waiting for the next flush */
	int pend_steps;
	int speed;
};

static int fd = -1;
static struct vaxis va[NAXES];
static bool shared;
static struct motor_cfg cfg;
/*
 * A kernel without `nolimits` (3.10) refuses a move toward a limit its own
 * counter says is reached, so its counter has to stay true. Then a new zero
 * is set with MOTOR_RESET, which also drives both axes to the centre before
 * it returns, instead of a user-space offset.
 */
static bool anchor_mode;
static int want[NAXES];
static bool want_set[NAXES];

static void sysfs_write(const char *path, const char *v)
{
	int f = open(path, O_WRONLY);

	if (f < 0)
		return;
	if (write(f, v, strlen(v)) < 0)
		syslog(LOG_DEBUG, "%s: %s", path, strerror(errno));
	close(f);
}

static int status(struct motor_message *m)
{
	memset(m, 0, sizeof(*m));
	return ioctl(fd, IOC_STATUS, m) ? -errno : 0;
}

static int cnt(struct motor_message *m, int axis)
{
	return axis == AX_PAN ? m->x : m->y;
}

static int v_open(const struct motor_cfg *c)
{
	struct motor_message m;
	int i;

	cfg = *c;
	fd = open("/dev/motor", O_RDWR);
	if (fd < 0) {
		syslog(LOG_ERR, "vendor: /dev/motor: %s", strerror(errno));
		return -errno;
	}
	sysfs_write("/sys/module/motor/parameters/debug", "0");
	sysfs_write("/sys/module/motor/parameters/nolimits", c->limitless ? "1" : "0");
	anchor_mode = !c->limitless || access("/sys/module/motor/parameters/nolimits", F_OK) != 0;
	shared = c->gpio_switch >= 0;
	if (status(&m))
		return -EIO;
	memset(va, 0, sizeof(va));
	for (i = 0; i < NAXES; i++) {
		int k = cnt(&m, i);

		/* a counter the kernel already holds survives a daemon restart */
		va[i].offset = k >= 0 && k <= c->max[i] ? 0 : c->max[i] / 2 - k;
		va[i].speed = c->speed[i] > 0 ? c->speed[i] : MOTOR_SPEED_DEFAULT;
	}
	return 0;
}

static void v_close(void)
{
	if (fd >= 0) {
		ioctl(fd, IOC_STOP, NULL);
		close(fd);
	}
	fd = -1;
}


static void flush(void)
{
	struct motor_message m;
	struct steps2 s = { 0, 0 };
	struct axis_speed sp;
	int i, n[NAXES] = { 0, 0 };
	bool any = false;

	for (i = 0; i < NAXES; i++)
		any |= va[i].pending;
	if (!any || status(&m))
		return;
	/* a shared pulse channel serves one axis at a time */
	if (shared && m.status == 1)
		return;
	for (i = 0; i < NAXES; i++) {
		if (va[i].pending) {
			n[i] = va[i].pend_steps;
			va[i].pending = false;
			va[i].tgt = cnt(&m, i) + n[i];
		} else if (va[i].active && m.status == 1) {
			n[i] = va[i].tgt - cnt(&m, i);
		}
		va[i].active = n[i] != 0;
	}
	s.x = n[AX_PAN];
	s.y = n[AX_TILT];
	sp.x = va[AX_PAN].speed;
	sp.y = va[AX_TILT].speed;
	if (ioctl(fd, IOC_SPEED_AXIS, &sp) && (errno == EINVAL || errno == ENOTTY || errno == ENOSYS)) {
		int slow = sp.x < sp.y ? sp.x : sp.y;

		ioctl(fd, IOC_SPEED, &slow);
	}
	if (ioctl(fd, IOC_MOVE, &s))
		syslog(LOG_ERR, "vendor: move: %s", strerror(errno));
}

static int v_move(int axis, int steps, int speed)
{
	struct vaxis *a = &va[axis];

	if (steps == 0)
		return 0;
	a->pending = true;
	a->pend_steps = steps;
	a->speed = speed;
	return 0;
}

static int v_stop(int axis)
{
	struct motor_message m;
	int o = 1 - axis;

	va[axis].pending = false;
	if (!va[axis].active || status(&m))
		return 0;
	va[axis].active = false;
	ioctl(fd, IOC_STOP, NULL);
	/* STOP halts both axes: send the other one on its way again */
	if (va[o].active) {
		if (status(&m) == 0 && cnt(&m, o) != va[o].tgt) {
			va[o].pending = true;
			va[o].pend_steps = va[o].tgt - cnt(&m, o);
			va[o].active = false;
		} else {
			va[o].active = false;
		}
	}
	return 0;
}

static int v_position(int axis, int *raw)
{
	struct motor_message m;
	int r = status(&m);

	if (r)
		return r;
	*raw = cnt(&m, axis) + va[axis].offset;
	return 0;
}

static int v_set_position(int axis, int raw)
{
	struct motor_message m;
	struct reset_data r;

	if (status(&m))
		return -EIO;
	if (!anchor_mode) {
		va[axis].offset = raw - cnt(&m, axis);
		return 0;
	}
	/* both axes are anchored together: the second call sends it */
	want[axis] = raw;
	want_set[axis] = true;
	if (!want_set[AX_PAN] || !want_set[AX_TILT])
		return 0;
	want_set[AX_PAN] = want_set[AX_TILT] = false;
	r.x_max = cfg.max[AX_PAN];
	r.y_max = cfg.max[AX_TILT];
	r.x_cur = want[AX_PAN];
	r.y_cur = want[AX_TILT];
	va[AX_PAN].active = va[AX_TILT].active = false;
	va[AX_PAN].offset = va[AX_TILT].offset = 0;
	if (ioctl(fd, IOC_RESET, &r)) {
		syslog(LOG_ERR, "vendor: reset: %s", strerror(errno));
		return -errno;
	}
	return 0;
}

static void v_set_range(int axis, int max)
{
	cfg.max[axis] = max;
}

static int v_busy(int axis)
{
	struct motor_message m;

	if (va[axis].pending)
		return 1;
	if (!va[axis].active)
		return 0;
	if (status(&m) || m.status != 1) {
		va[axis].active = false;
		return 0;
	}
	if (cnt(&m, axis) == va[axis].tgt) {
		va[axis].active = false;
		return 0;
	}
	return 1;
}

static void v_poll(void)
{
	flush();
}

static const char *const ir_nodes[] = { "/dev/gc6153_ir_cut", "/dev/tmi8152_ir_cut", "/dev/ms32007_ir_cut" };

/* Only motor drivers that carry the IR-cut expose a node; on other cameras it is plain GPIOs. */
static int v_ircut_present(void)
{
	size_t i;

	for (i = 0; i < sizeof(ir_nodes) / sizeof(ir_nodes[0]); i++)
		if (access(ir_nodes[i], W_OK) == 0)
			return 1;
	return 0;
}

static int v_ircut(int day)
{
	const char *const *nodes = ir_nodes;
	size_t i;

	for (i = 0; i < sizeof(ir_nodes) / sizeof(ir_nodes[0]); i++) {
		int f = open(nodes[i], O_WRONLY);
		int r;

		if (f < 0)
			continue;
		r = write(f, day ? "1" : "0", 1) == 1 ? 0 : -errno;
		close(f);
		return r;
	}
	return -ENOTSUP;
}

const struct motor_backend backend_vendor = {
	.name = "vendor",
	.caps = MOTOR_CAP_SPEED | MOTOR_CAP_POSITION | MOTOR_CAP_HOMING | MOTOR_CAP_IRCUT,
	.min_move = 1,
	.open = v_open,
	.close = v_close,
	.move = v_move,
	.stop = v_stop,
	.position = v_position,
	.set_position = v_set_position,
	.busy = v_busy,
	.poll = v_poll,
	.ircut = v_ircut,
	.ircut_present = v_ircut_present,
	.set_range = v_set_range,
};
