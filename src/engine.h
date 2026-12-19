/* Motion logic: logical frame, limits, speed policy, homing, leases. */
#ifndef ENGINE_H
#define ENGINE_H

#include "motors.h"

enum cal_state { CAL_NONE = 0, CAL_SLAM, CAL_HOME };

struct motor_status {
	int pos[NAXES]; /* logical frame */
	int max[NAXES];
	int speed[NAXES];
	bool moving[NAXES];
	bool busy;
	bool calibrating;
	bool continuous;
};

struct engine {
	const struct motor_backend *be;
	struct motor_cfg cfg;
	bool inv[NAXES];
	bool view[NAXES]; /* the picture is mirrored: screen-relative commands follow it */
	int home[NAXES]; /* logical */
	bool have_home;
	int speed_ov[NAXES]; /* runtime `speed`, 0 = configured */
	int target[NAXES];   /* raw, -1 = none */
	enum cal_state cal;
	long cal_deadline;
	bool cont[NAXES];
	int cont_dir[NAXES];
	int cont_speed[NAXES];
	long lease_deadline;
	struct motor_status last;
	const char *err;
	char errbuf[48];
	int speed_lo, speed_hi; /* what the backend takes */
};

/* The backend must already be open. */
void engine_init(struct engine *e, const struct motor_backend *be,
		 const struct motor_cfg *cfg, bool inv_x, bool inv_y);
void engine_set_view(struct engine *e, bool hflip, bool vflip);
void engine_set_home(struct engine *e, bool have, int x, int y);
/* new travel in steps (reload): engine and backend; a running move is stopped */
void engine_set_range(struct engine *e, const int max[NAXES]);

/* All return 0 or a negative errno and set e->err. Coordinates are logical. */
int engine_goto(struct engine *e, bool hx, int x, bool hy, int y, int speed);
int engine_move(struct engine *e, int dx, int dy, int speed);
/* v: -1..1 = fraction of the axis speed limit, beyond that steps/s. */
int engine_continuous(struct engine *e, double vx, double vy, int lease_ms,
		      long now);
int engine_stop(struct engine *e);
int engine_home(struct engine *e);
int engine_calibrate(struct engine *e, long now);
int engine_set_speed(struct engine *e, int axis, int speed); /* axis -1 = both */
int engine_ircut(struct engine *e, int day);
/* the backend caps, with IRCUT only when an IR-cut path exists */
unsigned engine_caps(const struct engine *e);

/* Returns true when the status changed since the previous call. */
bool engine_tick(struct engine *e, long now);
void engine_status(struct engine *e, struct motor_status *st);

#endif
