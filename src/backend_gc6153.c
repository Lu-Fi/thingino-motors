/*
 * gc6153 backend: the GC6153 I2C dual stepper + IR-cut driver (okam QC5
 * and other Veepai T23N PTZ cameras), spoken to through i2c-dev.
 *
 * Register sequences are those of gtxaspec/gc6153-motor (recovered from the
 * vendor motor_iic.ko, see its README). The chip sequences the steps itself:
 * a move is programmed once (ramp periods, group count, remainder) and the
 * position counter is polled for completion. Coils are released (drive
 * current 0) whenever an axis halts and once at start-up.
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#include "motors.h"

#define REG_BANK_Y 0x00
#define REG_BANK_X 0x09
#define BANK_CURRENT 1
#define BANK_MODE 6
#define BANK_PORT_HI 7
#define BANK_PORT_LO 8
#define MODE_RUN 2
#define MODE_STOP 7
#define PORT_FIRST 0x08
#define PORT_CCW 0x04
#define REG_IRCUT_CUR 0x15
#define REG_IRCUT_STATE 0x16
#define REG_POS_Y_HI 0x18
#define REG_POS_X_HI 0x1a
#define POLL_MS 100

struct gaxis {
	unsigned char bank, pos_reg;
	int pos;	  /* raw steps, at the start of the running move */
	int max;
	bool busy;
	int sign;
	int steps;
	int speed;
	int base;	  /* counter value the run's count starts from */
	unsigned last_raw;
	int stable;
	int chip_dir;
	int last_code;	  /* direction of the previous run: the counter restarts when it changes */
};

static int fd = -1;
static int addr = 0x10;
static struct gaxis ax[NAXES];
static struct motor_cfg cfg;
static long last_poll_ms;

static long now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1000L + t.tv_nsec / 1000000L;
}

static int gc_write(unsigned char reg, unsigned char val)
{
	unsigned char buf[2] = { reg, val };
	struct i2c_msg m = { .addr = addr, .flags = 0, .len = 2, .buf = buf };
	struct i2c_rdwr_ioctl_data d = { .msgs = &m, .nmsgs = 1 };

	return ioctl(fd, I2C_RDWR, &d) == 1 ? 0 : -(errno ? errno : EIO);
}

static int gc_read(unsigned char reg, unsigned char *val)
{
	struct i2c_msg m[2] = {
		{ .addr = addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	struct i2c_rdwr_ioctl_data d = { .msgs = m, .nmsgs = 2 };

	return ioctl(fd, I2C_RDWR, &d) == 2 ? 0 : -(errno ? errno : EIO);
}

/* 16-bit counter, high byte first, shifted left by one as the vendor does */
static int read_count(struct gaxis *a, unsigned *out)
{
	unsigned char hi, lo;
	int ret = gc_read(a->pos_reg, &hi);

	if (ret)
		return ret;
	usleep(10);
	ret = gc_read(a->pos_reg + 1, &lo);
	if (ret)
		return ret;
	*out = ((((unsigned)hi << 8) | lo) << 1) & 0xffff;
	return 0;
}

static int gc_word(struct gaxis *a, unsigned char hi, unsigned char lo)
{
	int ret = gc_write(a->bank + BANK_PORT_HI, hi);

	return ret ? ret : gc_write(a->bank + BANK_PORT_LO, lo);
}

static unsigned char torque_current(void)
{
	return cfg.torque == 2 ? 0x40 : cfg.torque == 1 ? 0x60 : 0x7f;
}

static int halt(struct gaxis *a)
{
	static const unsigned char ramp[] = { 0x44, 0xd8, 0x90, 0x60, 0x40, 0, 0, 0 };
	unsigned char dir = a->chip_dir == 2 ? PORT_CCW : 0;
	size_t i;
	int ret = gc_write(a->bank + BANK_MODE, MODE_STOP);

	if (!ret)
		ret = gc_write(a->bank + BANK_CURRENT, 0);
	for (i = 0; !ret && i < sizeof(ramp); i++)
		ret = gc_word(a, dir | (i == 0 ? 0x09 : 0), ramp[i]);
	return ret;
}

/* one run: 5 ramp periods, a group count and a remainder */
static int start(struct gaxis *a, int code, int n, int speed)
{
	int mult = 1 + (MOTOR_SPEED_MAX - speed) * 9 / (MOTOR_SPEED_MAX - 1);
	int s4, s2, s1, i, ret;
	unsigned char dir = code == 2 ? PORT_CCW : 0;
	unsigned w[6];

	/* the chip runs 8 * s4 + s2 steps; the module's "remainder above 4 adds
	 * 8 groups" rule overran by 64 steps on silicon, so ask for n exactly */
	s4 = n > 256 ? 32 : n >> 3;
	s2 = n - 8 * s4;
	s1 = 30 * mult + 220;
	w[0] = s1;
	w[1] = s1 * 9 / 10;
	w[2] = s1 * 8 / 10;
	w[3] = s1 * 6 / 10;
	w[4] = s1 * 5 / 10;
	w[5] = s4;

	a->chip_dir = code;
	ret = gc_write(a->bank + BANK_MODE, MODE_RUN);
	if (!ret)
		ret = gc_write(a->bank + BANK_CURRENT, torque_current());
	for (i = 0; !ret && i < 6; i++) {
		unsigned char hi = dir | ((w[i] >> 8) & 3);
		unsigned char lo = w[i] & 0xff;

		if (i == 0) {
			hi |= PORT_FIRST;
			lo &= 0xfe;
		}
		ret = gc_word(a, hi, lo);
		usleep(10);
	}
	if (!ret)
		ret = gc_word(a, (s2 >> 8) & 3, s2 & 0xff);
	usleep(10);
	if (!ret)
		ret = gc_word(a, dir, (s2 >> 10) & 0xff);
	usleep(10);
	return ret;
}

static int clampi(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

/* steps the chip counted since the run was programmed, capped to the run */
static int counted(struct gaxis *a)
{
	unsigned raw;

	if (read_count(a, &raw))
		return 0;
	return clampi((int)raw - a->base, 0, a->steps + 80);
}

/* @natural: the run ended by itself, trust the commanded count */
static void finish(struct gaxis *a, bool natural)
{
	int moved;

	halt(a);
	usleep(5000); /* the counter may still run for the last few steps */
	/* the counter is the truth where it can be read, the run length where not */
	moved = counted(a);
	/* the counter has half-step resolution: a run that ended by itself and
	 * counted its length (within that) is exactly the commanded length */
	if (natural && (moved == 0 || (moved >= a->steps - 3 && moved <= a->steps + 3)))
		moved = a->steps;
	a->pos = clampi(a->pos + a->sign * moved, 0, a->max);
	a->busy = false;
	a->last_raw = 0xffffffff;
	a->stable = 0;
}

static int c_move(int axis, int delta, int speed)
{
	struct gaxis *a = &ax[axis];
	int n = delta < 0 ? -delta : delta, ret, code = delta > 0 ? 2 : 1;
	unsigned raw;

	if (n < 10)
		return 0; /* the chip table rejects shorter runs */
	if (n > a->max)
		n = a->max;
	if (a->busy)
		finish(a, false);
	a->sign = delta > 0 ? 1 : -1;
	a->steps = n;
	a->last_raw = 0xffffffff;
	a->stable = 0;
	a->speed = speed;
	/* the counter keeps counting while the direction stays and restarts when
	 * it changes (silicon: 5068 -> 5368 for +300, then 300 for -300) */
	a->base = !read_count(a, &raw) && a->last_code == code ? (int)raw : 0;
	a->last_code = code;
	/* increasing position is chip direction 2 */
	ret = start(a, code, n, speed);
	if (ret) {
		halt(a);
		return ret;
	}
	a->busy = true;
	return 0;
}

static int c_stop(int axis)
{
	if (ax[axis].busy)
		finish(&ax[axis], false);
	return 0;
}

static int c_position(int axis, int *raw)
{
	struct gaxis *a = &ax[axis];

	*raw = a->busy ? clampi(a->pos + a->sign * counted(a), 0, a->max) : a->pos;
	return 0;
}

static int c_set_position(int axis, int raw)
{
	ax[axis].pos = raw;
	return 0;
}

static int c_busy(int axis)
{
	return ax[axis].busy;
}

static void c_poll(void)
{
	long t = now_ms();
	int i;

	if (t - last_poll_ms < POLL_MS)
		return;
	last_poll_ms = t;
	for (i = 0; i < NAXES; i++) {
		struct gaxis *a = &ax[i];
		unsigned raw;

		if (!a->busy)
			continue;
		if (read_count(a, &raw)) {
			finish(a, false);
			continue;
		}
		if (raw != a->last_raw) {
			a->last_raw = raw;
			a->stable = 0;
		} else if (++a->stable >= 2) {
			finish(a, true);
		}
	}
}

static int ircut_pulse(int val)
{
	int ret = gc_write(REG_IRCUT_CUR, 0x7f);

	if (!ret)
		ret = gc_write(REG_IRCUT_STATE, val);
	if (!ret) {
		usleep(200 * 1000);
		ret = gc_write(REG_IRCUT_STATE, 0);
	}
	return ret;
}

static int c_ircut(int day)
{
	return ircut_pulse(day ? cfg.ircut_day : cfg.ircut_night);
}

static int chip_init(void)
{
	static const unsigned char seq[][2] = {
		{ 0x17, 0x00 }, { 0x17, 0x13 }, { 0x12, 0xc0 }, { 0x13, 0x03 },
		{ 0x14, 0x08 }, { 0x00, 0x10 }, { 0x01, 0x7f }, { 0x09, 0x10 },
		{ 0x0a, 0x3f }, { 0x03, 0x00 }, { 0x0c, 0x00 }, { 0x02, 0x04 },
		{ 0x0b, 0x04 }, { 0x05, 0x11 }, { 0x0e, 0x11 }, { 0x06, 0x22 },
		{ 0x0f, 0x22 },
	};
	size_t i;
	int ret;

	for (i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
		ret = gc_write(seq[i][0], seq[i][1]);
		if (ret)
			return ret;
		usleep(50);
	}
	return 0;
}

static int c_open(const struct motor_cfg *c)
{
	char path[32];
	int i, ret;

	cfg = *c;
	if (cfg.bus < 0)
		cfg.bus = 2;
	if (cfg.addr < 0)
		cfg.addr = 0x10;
	if (cfg.ircut_day < 0)
		cfg.ircut_day = 2;
	if (cfg.ircut_night < 0)
		cfg.ircut_night = 1;
	addr = cfg.addr;
	snprintf(path, sizeof(path), "/dev/i2c-%d", cfg.bus);
	fd = open(path, O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		syslog(LOG_ERR, "gc6153: %s: %s", path, strerror(errno));
		return -errno;
	}
	memset(ax, 0, sizeof(ax));
	ax[AX_PAN].bank = REG_BANK_X;
	ax[AX_PAN].pos_reg = REG_POS_X_HI;
	ax[AX_TILT].bank = REG_BANK_Y;
	ax[AX_TILT].pos_reg = REG_POS_Y_HI;
	for (i = 0; i < NAXES; i++) {
		ax[i].max = c->max[i];
		ax[i].pos = c->max[i] / 2;
		ax[i].chip_dir = 1;
		ax[i].last_raw = 0xffffffff;
	}
	ret = chip_init();
	if (ret) {
		syslog(LOG_ERR, "gc6153: no answer at %d-%04x: %s", cfg.bus, cfg.addr, strerror(-ret));
		close(fd);
		fd = -1;
		return -ENODEV;
	}
	/* init leaves the drive current on: release the coils */
	for (i = 0; i < NAXES; i++)
		halt(&ax[i]);
	return 0;
}

static void c_close(void)
{
	int i;

	if (fd < 0)
		return;
	for (i = 0; i < NAXES; i++)
		halt(&ax[i]);
	close(fd);
	fd = -1;
}

static void c_set_range(int axis, int max)
{
	ax[axis].max = max;
	ax[axis].pos = clampi(ax[axis].pos, 0, max);
}

const struct motor_backend backend_gc6153 = {
	.name = "gc6153",
	.caps = MOTOR_CAP_SPEED | MOTOR_CAP_POSITION | MOTOR_CAP_IRCUT | MOTOR_CAP_HOMING,
	.min_move = 10,
	.open = c_open,
	.close = c_close,
	.move = c_move,
	.stop = c_stop,
	.position = c_position,
	.set_position = c_set_position,
	.busy = c_busy,
	.poll = c_poll,
	.set_range = c_set_range,
	.ircut = c_ircut,
};
