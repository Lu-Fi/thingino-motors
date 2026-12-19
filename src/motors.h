/* thingino-motors v2: shared definitions */
#ifndef MOTORS_H
#define MOTORS_H

#include <stdbool.h>
#include <stddef.h>

#ifndef MOTORS_VERSION
#define MOTORS_VERSION "2.0.0"
#endif

#define MOTORS_SOCK_DEFAULT "/dev/md"
#define MOTORS_ACTIVE_FLAG "/run/motors-active"
#define MOTORS_CONFIG_FILE "/etc/thingino.json"

enum { AX_PAN = 0, AX_TILT = 1, NAXES = 2 };

/* backend capabilities */
#define MOTOR_CAP_SPEED 0x01	/* honours the per-move speed */
#define MOTOR_CAP_POSITION 0x02 /* counts steps itself */
#define MOTOR_CAP_IRCUT 0x04	/* drives an IR-cut filter */
#define MOTOR_CAP_HOMING 0x08	/* calibrate: drive into the end stop */

#define MOTOR_SPEED_MIN 1
#define MOTOR_SPEED_MAX 2000
#define MOTOR_SPEED_DEFAULT 900

struct motor_cfg {
	int max[NAXES];	  /* travel in steps (steps_pan / steps_tilt) */
	int speed[NAXES]; /* speed limit in steps/s */
	int accel[NAXES]; /* steps/s^2, 0 = none (gpio backend only) */
	int gpio[NAXES][4];
	bool have_gpio[NAXES];
	bool limitless;	  /* no limit switches: the kernel must not pre-clamp */
	bool gpio_invert; /* coil lines are active low */
	int gpio_switch;  /* -1 = none */
	int gpio_power;	  /* -1 = none */
	int bus;	  /* chip backends: adapter number, -1 = backend default */
	int addr;	  /* chip backends: 7-bit address, -1 = backend default */
	int torque;	  /* gc6153: 0 high, 1 medium, 2 low */
	int ircut_day;	  /* gc6153: 0x16 values */
	int ircut_night;
};

/*
 * A backend moves the hardware and counts steps. Positions are in the raw
 * frame: 0..max, increasing with positive move steps. The engine owns
 * inversion, limits, presets and speed policy. Coils must be off whenever an
 * axis is idle.
 */
struct motor_backend {
	const char *name;
	unsigned caps;
	int min_move; /* shorter moves are accepted and ignored */
	/* optional, after open(): the steps/s the hardware takes
	 * (default MOTOR_SPEED_MIN..MOTOR_SPEED_MAX) */
	void (*speed_range)(int *lo, int *hi);
	int (*open)(const struct motor_cfg *cfg);
	void (*close)(void);
	/* start a relative move, return at once; 0 or -errno */
	int (*move)(int axis, int steps, int speed);
	int (*stop)(int axis);
	int (*position)(int axis, int *raw);
	int (*set_position)(int axis, int raw);
	int (*busy)(int axis);
	void (*poll)(void); /* optional, every engine tick */
	int (*ircut)(int day);
	int (*ircut_present)(void); /* optional: 0 when this camera has no IR-cut path */
	void (*set_range)(int axis, int max); /* optional: new travel, idle axes only */
};

extern const struct motor_backend backend_gpio;
extern const struct motor_backend backend_vendor;
extern const struct motor_backend backend_gc6153;

const struct motor_backend *backend_by_name(const char *name);
const char *motor_caps_str(unsigned caps, char *buf, size_t len);

#endif
