/*
 * motors-daemon: owns the motor hardware. One poll loop serves the Unix
 * socket (one JSON object per line), steps the motion engine and pushes
 * status lines to `watch` clients.
 */
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#include <json_config.h>

#include "engine.h"
#include "motors.h"
#include "proto.h"
#ifdef MOTORS_WS
#include "motors_ws.h"
#endif

#define MAX_CLIENTS 16
#ifdef MOTORS_WS
#define MWS_FDS MWS_MAX_FDS
#else
#define MWS_FDS 0
#endif
#define TICK_MS 20
#define RVD_TRIES 15 /* every 2 s while raptor's rvd is not up yet */
#define REPLY_MAX 65536 /* one reply line */
#define HEARTBEAT_MS 10000 /* idle watchers get a status line, so a gone reader is noticed */

struct client {
	int fd;
	char buf[REQ_LINE_MAX];
	size_t len;
	bool watch;
	bool hold; /* owns a continuous move: dropped connection stops it */
};

struct daemon_cfg {
	char driver[16];
	struct motor_cfg hw;
	bool inv[NAXES];
	bool have_home;
	int home[NAXES];
	bool flip_from_config; /* picture flips from the streamer's config file */
};

static struct engine eng;
static struct daemon_cfg dcfg;
static const struct motor_backend *be;
static struct client clients[MAX_CLIENTS];
static const char *sock_path = MOTORS_SOCK_DEFAULT;
static const char *conf_path = MOTORS_CONFIG_FILE;
static volatile sig_atomic_t quit;
static int ir_fifo = -1;
static bool view_pushed; /* rvd or a view command set the flips */
static char ir_fifo_path[64];

static long now_ms(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1000L + t.tv_nsec / 1000000L;
}

/* ---- config ---- */

static bool jbool(JsonValue *o, const char *key, bool *out)
{
	JsonValue *v = get_object_item(o, key);

	if (!v)
		return false;
	if (v->type == JSON_BOOL)
		*out = v->value.boolean;
	else if (v->type == JSON_NUMBER)
		*out = json_number_get_double(v) != 0;
	else if (v->type == JSON_STRING && v->value.string)
		*out = !strcasecmp(v->value.string, "true") || !strcmp(v->value.string, "1");
	else
		return false;
	return true;
}

static bool jint(JsonValue *o, const char *key, int *out)
{
	JsonValue *v = get_object_item(o, key);

	if (!v)
		return false;
	if (v->type == JSON_NUMBER) {
		*out = (int)json_number_get_double(v);
		return true;
	}
	if (v->type == JSON_STRING && v->value.string && v->value.string[0]) {
		char *end;
		long l = strtol(v->value.string, &end, 10);

		if (*end == 0) {
			*out = (int)l;
			return true;
		}
	}
	return false;
}

static const char *jstr(JsonValue *o, const char *key)
{
	JsonValue *v = get_object_item(o, key);

	return v && v->type == JSON_STRING ? v->value.string : NULL;
}

/* "52 53 57 51": phase pins, -1 or missing = no line */
static bool parse_pins(const char *s, int pins[4])
{
	int i = 0, found = 0;

	for (i = 0; i < 4; i++)
		pins[i] = -1;
	i = 0;
	while (s && *s && i < 4) {
		char *end;
		long v = strtol(s, &end, 10);

		if (end == s)
			break;
		pins[i++] = (int)v;
		if (v >= 0)
			found++;
		s = end;
		while (*s == ' ' || *s == ',')
			s++;
	}
	return found > 0;
}

static void cfg_defaults(struct daemon_cfg *c)
{
	memset(c, 0, sizeof(*c));
	c->hw.max[AX_PAN] = 4000;
	c->hw.max[AX_TILT] = 2000;
	c->hw.speed[AX_PAN] = c->hw.speed[AX_TILT] = MOTOR_SPEED_DEFAULT;
	c->hw.gpio_switch = -1;
	c->hw.gpio_power = -1;
	c->hw.bus = c->hw.addr = -1;
	c->hw.ircut_day = c->hw.ircut_night = -1;
}

static bool read_config(struct daemon_cfg *c)
{
	JsonValue *root = parse_json_file(conf_path), *m, *pre;
	const char *s;
	bool b, is_spi = false;
	int v;

	cfg_defaults(c);
	if (!root)
		return false;
	m = get_object_item(root, "motors");
	if (!m || m->type != JSON_OBJECT) {
		free_json_value(root);
		return false;
	}
	if ((s = jstr(m, "driver")))
		snprintf(c->driver, sizeof(c->driver), "%s", s);
	if (jbool(m, "is_spi", &b))
		is_spi = b;
	if (jint(m, "steps_pan", &v) && v > 0)
		c->hw.max[AX_PAN] = v;
	if (jint(m, "steps_tilt", &v) && v > 0)
		c->hw.max[AX_TILT] = v;
	if (jint(m, "speed_pan", &v) && v > 0)
		c->hw.speed[AX_PAN] = v;
	if (jint(m, "speed_tilt", &v) && v > 0)
		c->hw.speed[AX_TILT] = v;
	if (jint(m, "accel_pan", &v) && v > 0)
		c->hw.accel[AX_PAN] = v;
	if (jint(m, "accel_tilt", &v) && v > 0)
		c->hw.accel[AX_TILT] = v;
	if ((s = jstr(m, "gpio_pan")))
		c->hw.have_gpio[AX_PAN] = parse_pins(s, c->hw.gpio[AX_PAN]);
	if ((s = jstr(m, "gpio_tilt")))
		c->hw.have_gpio[AX_TILT] = parse_pins(s, c->hw.gpio[AX_TILT]);
	if (jbool(m, "gpio_invert", &b))
		c->hw.gpio_invert = b;
	if (jint(m, "gpio_switch", &v))
		c->hw.gpio_switch = v;
	if (jint(m, "gpio_power", &v))
		c->hw.gpio_power = v;
	if (jbool(m, "limitless", &b) || jbool(m, "nolimits", &b))
		c->hw.limitless = b;
	if (jint(m, "bus", &v))
		c->hw.bus = v;
	if (jint(m, "addr", &v))
		c->hw.addr = v;
	if (jint(m, "torque", &v))
		c->hw.torque = v;
	if (jint(m, "ircut_day", &v))
		c->hw.ircut_day = v;
	if (jint(m, "ircut_night", &v))
		c->hw.ircut_night = v;
	if (jbool(m, "invert_x", &b))
		c->inv[AX_PAN] = b;
	if (jbool(m, "invert_y", &b))
		c->inv[AX_TILT] = b;
	if (jbool(m, "flip_from_config", &b))
		c->flip_from_config = b;

	pre = get_object_item(m, "presets");
	if (pre && pre->type == JSON_ARRAY && get_array_size(pre) > 0) {
		JsonValue *f = get_array_item(pre, 0);
		int x, y;

		if (f && f->type == JSON_OBJECT && jint(f, "x", &x) && jint(f, "y", &y)) {
			c->have_home = true;
			c->home[AX_PAN] = x;
			c->home[AX_TILT] = y;
		}
	}
	if (!c->driver[0] && is_spi)
		snprintf(c->driver, sizeof(c->driver), "vendor");
	free_json_value(root);
	return true;
}

static const char *pick_driver(const struct daemon_cfg *c)
{
	if (c->driver[0])
		return c->driver;
	if (access("/dev/motor", F_OK) == 0 && backend_by_name("vendor"))
		return "vendor";
	if ((c->hw.have_gpio[AX_PAN] || c->hw.have_gpio[AX_TILT]) && backend_by_name("gpio"))
		return "gpio";
	return "vendor";
}

/* ---- presets (motors.presets in the config file) ---- */


/*
 * Write the config back. A temp file beside it and a rename keeps a power
 * cut from leaving half a file, but a bind-mounted config (the camera's
 * /etc/thingino.json) cannot be renamed over: then write in place.
 */
static bool config_save(JsonValue *root)
{
	char *text = json_to_string(root, 1), tmp[300];
	size_t len;
	bool ok = false;
	int fd;

	if (!text)
		return false;
	len = strlen(text);
	snprintf(tmp, sizeof(tmp), "%s.motors.%ld", conf_path, (long)getpid());
	fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	if (fd >= 0) {
		ok = write(fd, text, len) == (ssize_t)len && write(fd, "\n", 1) == 1 && fsync(fd) == 0;
		close(fd);
		if (ok && rename(tmp, conf_path) == 0) {
			free(text);
			return true;
		}
		unlink(tmp);
	}
	fd = open(conf_path, O_WRONLY | O_TRUNC);
	if (fd >= 0) {
		ok = write(fd, text, len) == (ssize_t)len && write(fd, "\n", 1) == 1 && fsync(fd) == 0;
		close(fd);
	} else {
		ok = false;
	}
	free(text);
	return ok;
}

static JsonValue *presets_root(JsonValue **cfgroot, bool create)
{
	JsonValue *m, *p;

	*cfgroot = parse_json_file(conf_path);
	if (!*cfgroot)
		return NULL;
	m = get_object_item(*cfgroot, "motors");
	if (!m || m->type != JSON_OBJECT)
		return NULL;
	p = get_object_item(m, "presets");
	if (!p && create) {
		p = create_json_value(JSON_ARRAY);
		if (p)
			add_to_object(m, "presets", p);
	}
	return p && p->type == JSON_ARRAY ? p : NULL;
}

static JsonValue *preset_by_id(JsonValue *arr, int id)
{
	int i, n = get_array_size(arr), v;

	for (i = 0; i < n; i++) {
		JsonValue *p = get_array_item(arr, i);

		if (p && p->type == JSON_OBJECT && jint(p, "id", &v) && v == id)
			return p;
	}
	return NULL;
}

static void preset_json(struct sb *b, JsonValue *p)
{
	int id = 0, x = 0, y = 0;
	const char *d = jstr(p, "description");

	jint(p, "id", &id);
	jint(p, "x", &x);
	jint(p, "y", &y);
	if (!d)
		d = jstr(p, "name");
	sb_printf(b, "{\"id\":%d,\"x\":%d,\"y\":%d,\"description\":", id, x, y);
	sb_str(b, d ? d : "");
	sb_printf(b, "}");
}

static JsonValue *new_preset(int id, const char *desc, int x, int y)
{
	JsonValue *o = create_json_value(JSON_OBJECT);

	add_to_object(o, "id", create_json_integer_value(id));
	add_to_object(o, "description", json_object_new_string(desc));
	add_to_object(o, "x", create_json_integer_value(x));
	add_to_object(o, "y", create_json_integer_value(y));
	return o;
}

static void sync_home(void)
{
	struct daemon_cfg c;

	if (read_config(&c))
		engine_set_home(&eng, c.have_home, c.home[AX_PAN], c.home[AX_TILT]);
}

/* ---- responses ---- */

static void status_body(struct sb *b)
{
	struct motor_status st;
	char caps[64];

	engine_status(&eng, &st);
	sb_printf(b, "\"x\":%d,\"y\":%d,\"busy\":%s,\"calibrating\":%s,\"continuous\":%s,"
		     "\"pan_moving\":%s,\"tilt_moving\":%s,"
		     "\"steps_pan\":%d,\"steps_tilt\":%d,\"speed_pan\":%d,\"speed_tilt\":%d,"
		     "\"invert_x\":%s,\"invert_y\":%s,\"hflip\":%s,\"vflip\":%s,\"backend\":\"%s\",\"caps\":[%s],\"version\":\"%s\"",
		  st.pos[AX_PAN], st.pos[AX_TILT], st.busy ? "true" : "false",
		  st.calibrating ? "true" : "false", st.continuous ? "true" : "false",
		  st.moving[AX_PAN] ? "true" : "false", st.moving[AX_TILT] ? "true" : "false",
		  st.max[AX_PAN], st.max[AX_TILT], st.speed[AX_PAN], st.speed[AX_TILT],
		  eng.inv[AX_PAN] ? "true" : "false", eng.inv[AX_TILT] ? "true" : "false",
		  eng.view[AX_PAN] ? "true" : "false", eng.view[AX_TILT] ? "true" : "false",
		  be->name, motor_caps_str(engine_caps(&eng), caps, sizeof(caps)), MOTORS_VERSION);
}

static void reply_status(struct sb *b)
{
	sb_printf(b, "{\"status\":\"ok\",");
	status_body(b);
	sb_printf(b, "}\n");
}

static void reply_err(struct sb *b, const char *msg)
{
	sb_printf(b, "{\"status\":\"error\",\"error\":");
	sb_str(b, msg);
	sb_printf(b, "}\n");
}

static void reply_rc(struct sb *b, int rc)
{
	if (rc)
		reply_err(b, eng.err ? eng.err : strerror(-rc));
	else
		sb_printf(b, "{\"status\":\"ok\"}\n");
}

/* ---- commands ---- */

/*
 * A command that drives the axes takes them over: an earlier held
 * continuous move is gone, so its connection must not stop the new one
 * when it closes. keep = the client that keeps (or gets) a hold.
 */
static void take_over(struct client *keep)
{
	int i;

	for (i = 0; i < MAX_CLIENTS; i++)
		if (&clients[i] != keep)
			clients[i].hold = false;
#ifdef MOTORS_WS
	mws_drop_owner();
#endif
}

#ifdef MOTORS_WS
static void ws_take_over(void)
{
	take_over(NULL);
}
#endif

/* a refused command takes nothing over */
static int took(struct client *keep, int rc)
{
	if (!rc)
		take_over(keep);
	return rc;
}

static void cmd_preset(const struct req *r, struct sb *b)
{
	const char *op = req_str(r, "op");
	JsonValue *root = NULL, *arr;
	int id = -1, i, n;

	if (!op) {
		reply_err(b, "missing op");
		return;
	}
	req_int(r, "id", &id);
	arr = presets_root(&root, !strcmp(op, "save"));
	if (!strcmp(op, "list")) {
		sb_printf(b, "{\"status\":\"ok\",\"presets\":[");
		n = arr ? get_array_size(arr) : 0;
		for (i = 0; i < n; i++) {
			if (i)
				sb_printf(b, ",");
			preset_json(b, get_array_item(arr, i));
		}
		sb_printf(b, "]}\n");
	} else if (!strcmp(op, "goto")) {
		JsonValue *p = arr ? preset_by_id(arr, id) : NULL;
		int x, y;

		if (!p || !jint(p, "x", &x) || !jint(p, "y", &y))
			reply_err(b, "no such preset");
		else
			reply_rc(b, took(NULL, engine_goto(&eng, true, x, true, y, 0)));
	} else if (!strcmp(op, "save")) {
		struct motor_status st;
		const char *desc = req_str(r, "description");
		JsonValue *p;
		char dbuf[64];
		int x, y;

		if (!arr) {
			reply_err(b, "config not writable");
			goto out;
		}
		if (!desc)
			desc = req_str(r, "name");
		engine_status(&eng, &st);
		x = st.pos[AX_PAN];
		y = st.pos[AX_TILT];
		req_int(r, "x", &x);
		req_int(r, "y", &y);
		if (id < 0) {
			id = 0;
			while (preset_by_id(arr, id))
				id++;
		}
		p = preset_by_id(arr, id);
		if (!desc || !*desc) {
			desc = p ? jstr(p, "description") : NULL;
			if (!desc || !*desc) {
				snprintf(dbuf, sizeof(dbuf), "Preset %d", id);
				desc = dbuf;
			}
		}
		if (p) {
			add_to_object(p, "description", json_object_new_string(desc));
			add_to_object(p, "x", create_json_integer_value(x));
			add_to_object(p, "y", create_json_integer_value(y));
		} else {
			add_to_array(arr, new_preset(id, desc, x, y));
		}
		if (!config_save(root)) {
			reply_err(b, "config write failed");
			goto out;
		}
		sync_home();
		sb_printf(b, "{\"status\":\"ok\",\"id\":%d,\"updated\":%s}\n", id, p ? "true" : "false");
	} else if (!strcmp(op, "delete") || !strcmp(op, "order")) {
		JsonValue *na = create_json_value(JSON_ARRAY), *m;
		bool found = false;
		const char *ord = req_str(r, "order");
		unsigned char seen[512] = { 0 };

		if (!arr || !na) {
			reply_err(b, "config not writable");
			goto out;
		}
		n = get_array_size(arr);
		if (!strcmp(op, "delete")) {
			for (i = 0; i < n; i++) {
				JsonValue *p = get_array_item(arr, i);
				int pid = -1;

				jint(p, "id", &pid);
				if (pid == id)
					found = true;
				else
					add_to_array(na, clone_json_value(p));
			}
		} else {
			found = ord != NULL;
			while (ord && *ord) {
				char *end;
				long v = strtol(ord, &end, 10);
				JsonValue *p;

				if (end == ord) {
					ord++;
					continue;
				}
				ord = end;
				if (v >= 0 && v < (long)sizeof(seen) * 8 && !(seen[v / 8] & (1 << (v % 8))) &&
				    (p = preset_by_id(arr, (int)v))) {
					seen[v / 8] |= 1 << (v % 8);
					add_to_array(na, clone_json_value(p));
				}
			}
			for (i = 0; i < n; i++) {
				JsonValue *p = get_array_item(arr, i);
				int pid = -1;

				jint(p, "id", &pid);
				if (pid < 0 || pid >= (int)sizeof(seen) * 8 || !(seen[pid / 8] & (1 << (pid % 8))))
					add_to_array(na, clone_json_value(p));
			}
		}
		if (!found) {
			free_json_value(na);
			reply_err(b, "no such preset");
			goto out;
		}
		m = get_object_item(root, "motors");
		add_to_object(m, "presets", na);
		if (!config_save(root)) {
			reply_err(b, "config write failed");
			goto out;
		}
		sync_home();
		sb_printf(b, "{\"status\":\"ok\"}\n");
	} else {
		reply_err(b, "unknown preset op");
	}
out:
	if (root)
		free_json_value(root);
}

/*
 * Picture flips where no raptor rvd answers: timps keeps them in
 * /etc/timps.conf ("image.hflip = 1"), prudynt in /etc/prudynt.json.
 * Opt-in (motors.flip_from_config); a flip pushed by rvd or `view` wins.
 */
static bool file_flip(bool *hf, bool *vf)
{
	/* the environment overrides are for the host tests */
	const char *tc = getenv("MOTORS_TIMPS_CONF"), *pj = getenv("MOTORS_PRUDYNT_JSON");
	FILE *f = fopen(tc ? tc : "/etc/timps.conf", "r");
	char line[160];
	int found = 0;
	JsonValue *root, *img;

	if (f) {
		while (fgets(line, sizeof(line), f)) {
			char *k = line, *v;
			bool *dst;

			while (*k == ' ' || *k == '\t')
				k++;
			if (!strncmp(k, "image.hflip", 11) && strchr(" \t=", k[11]))
				dst = hf;
			else if (!strncmp(k, "image.vflip", 11) && strchr(" \t=", k[11]))
				dst = vf;
			else
				continue;
			v = strchr(k, '=');
			if (!v)
				continue;
			v++;
			while (*v == ' ' || *v == '\t')
				v++;
			*dst = *v == '1' || !strncasecmp(v, "true", 4) || !strncasecmp(v, "yes", 3);
			found++;
		}
		fclose(f);
		if (found)
			return true;
	}
	root = parse_json_file(pj ? pj : "/etc/prudynt.json");
	if (!root)
		return false;
	img = get_object_item(root, "image");
	if (img && img->type == JSON_OBJECT) {
		found = jbool(img, "hflip", hf);
		found |= jbool(img, "vflip", vf);
	}
	free_json_value(root);
	return found;
}

static void view_from_config(const struct daemon_cfg *c)
{
	bool hf = false, vf = false;

	if (!c->flip_from_config || view_pushed || !file_flip(&hf, &vf))
		return;
	engine_set_view(&eng, hf, vf);
	syslog(LOG_INFO, "picture flip from config: hflip %d vflip %d", hf, vf);
}

static int apply_reload(void)
{
	struct daemon_cfg c;
	bool ok = read_config(&c);
	int ax;

	if (!ok)
		return -ENOENT;
	if (!eng.cal)
		engine_set_range(&eng, c.hw.max);
	for (ax = 0; ax < NAXES; ax++) {
		eng.cfg.speed[ax] = c.hw.speed[ax];
		eng.speed_ov[ax] = 0;
		eng.inv[ax] = c.inv[ax];
	}
	engine_set_home(&eng, c.have_home, c.home[AX_PAN], c.home[AX_TILT]);
	view_from_config(&c);
	return 0;
}

static void handle(struct client *cl, const char *line, struct sb *b)
{
	struct req r;
	const char *cmd;
	long now = now_ms();
	int x = 0, y = 0, sp = 0, rc;
	double dx, dy;

	eng.err = NULL; /* an error text belongs to this request only */
	if (proto_parse(line, &r)) {
		reply_err(b, "malformed request");
		return;
	}
	cmd = req_str(&r, "cmd");
	if (!cmd) {
		reply_err(b, "missing cmd");
		return;
	}
	req_int(&r, "speed", &sp);

	if (!strcmp(cmd, "status")) {
		reply_status(b);
	} else if (!strcmp(cmd, "version")) {
		sb_printf(b, "{\"status\":\"ok\",\"version\":\"%s\"}\n", MOTORS_VERSION);
	} else if (!strcmp(cmd, "goto")) {
		bool hx = req_int(&r, "x", &x), hy = req_int(&r, "y", &y);

		if (!hx && !hy)
			reply_err(b, "goto needs x or y");
		else
			reply_rc(b, took(NULL, engine_goto(&eng, hx, x, hy, y, sp)));
	} else if (!strcmp(cmd, "move")) {
		req_int(&r, "x", &x);
		req_int(&r, "y", &y);
		reply_rc(b, took(NULL, engine_move(&eng, x, y, sp)));
	} else if (!strcmp(cmd, "continuous")) {
		int lease = 0;

		dx = dy = 0;
		req_num(&r, "x", &dx);
		req_num(&r, "y", &dy);
		req_int(&r, "lease_ms", &lease);
		rc = took(cl, engine_continuous(&eng, dx, dy, lease, now));
		if (!rc)
			cl->hold = req_bool(&r, "hold", false);
		reply_rc(b, rc);
	} else if (!strcmp(cmd, "stop")) {
		reply_rc(b, took(NULL, engine_stop(&eng)));
	} else if (!strcmp(cmd, "home")) {
		reply_rc(b, took(NULL, engine_home(&eng)));
	} else if (!strcmp(cmd, "calibrate")) {
		reply_rc(b, took(NULL, engine_calibrate(&eng, now)));
	} else if (!strcmp(cmd, "speed")) {
		const char *axis = req_str(&r, "axis");
		int ax = !axis || !strcmp(axis, "both") ? -1 : !strcmp(axis, "pan") ? AX_PAN
			 : !strcmp(axis, "tilt") ? AX_TILT : -2;

		if (ax == -2)
			reply_err(b, "axis must be pan, tilt or both");
		else
			reply_rc(b, engine_set_speed(&eng, ax, sp));
	} else if (!strcmp(cmd, "preset")) {
		cmd_preset(&r, b);
	} else if (!strcmp(cmd, "ircut")) {
		const char *st = req_str(&r, "state");

		if (!st || (strcmp(st, "day") && strcmp(st, "night")))
			reply_err(b, "state must be day or night");
		else
			reply_rc(b, engine_ircut(&eng, !strcmp(st, "day")));
	} else if (!strcmp(cmd, "view")) {
		int hf = eng.view[AX_PAN], vf = eng.view[AX_TILT];

		/* only a set counts as pushed; a plain query does not */
		if (req_int(&r, "hflip", &hf) | req_int(&r, "vflip", &vf))
			view_pushed = true;
		engine_set_view(&eng, hf != 0, vf != 0);
		sb_printf(b, "{\"status\":\"ok\",\"hflip\":%s,\"vflip\":%s}\n", hf ? "true" : "false",
			  vf ? "true" : "false");
	} else if (!strcmp(cmd, "reload")) {
		int rc = apply_reload();

		if (rc)
			reply_err(b, "config missing or invalid");
		else
			reply_status(b);
	} else if (!strcmp(cmd, "watch")) {
		cl->watch = true;
		reply_status(b);
	} else {
		reply_err(b, "unknown command");
	}
}


/*
 * Raptor's video daemon knows the picture's flips: ask it once with the
 * control socket's framing (2-byte big-endian length, then JSON). It also
 * pushes {"cmd":"view",...} to this socket when a flip changes.
 */
static bool rvd_flip(bool *hf, bool *vf)
{
	const char *dir = getenv("RSS_RUN_DIR");
	static const char req[] = "{\"cmd\":\"get-isp\"}";
	struct sockaddr_un a;
	unsigned char hdr[2 + sizeof(req)];
	char body[4096];
	struct pollfd p;
	size_t n = 0, want = 0;
	char *s;
	int fd;
	bool ok = false;

	memset(&a, 0, sizeof(a));
	a.sun_family = AF_UNIX;
	snprintf(a.sun_path, sizeof(a.sun_path), "%s/rvd.sock", dir ? dir : "/var/run/rss");
	fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
	if (fd < 0)
		return false;
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)))
		goto out;
	hdr[0] = 0;
	hdr[1] = sizeof(req) - 1;
	memcpy(hdr + 2, req, sizeof(req) - 1);
	if (write(fd, hdr, 2 + sizeof(req) - 1) != (ssize_t)(2 + sizeof(req) - 1))
		goto out;
	p.fd = fd;
	p.events = POLLIN;
	while (poll(&p, 1, 1000) > 0) {
		ssize_t r = read(fd, body + n, sizeof(body) - 1 - n);

		if (r <= 0)
			break;
		n += (size_t)r;
		if (n >= 2 && !want)
			want = 2 + (((unsigned)(unsigned char)body[0] << 8) | (unsigned char)body[1]);
		if (want && n >= want)
			break;
	}
	if (!want || n < want || want > sizeof(body) - 1)
		goto out;
	body[want] = 0;
	s = strstr(body + 2, "\"hflip\":");
	if (s) {
		*hf = atoi(s + 8) != 0;
		s = strstr(body + 2, "\"vflip\":");
		if (s) {
			*vf = atoi(s + 8) != 0;
			ok = true;
		}
	}
out:
	close(fd);
	return ok;
}

/* ---- sockets ---- */

static void client_close(struct client *cl)
{
	if (cl->fd < 0)
		return;
	close(cl->fd);
	if (cl->hold && (eng.cont[AX_PAN] || eng.cont[AX_TILT]))
		engine_stop(&eng); /* a held move dies with its connection */
	memset(cl, 0, sizeof(*cl));
	cl->fd = -1;
}

static void client_send(struct client *cl, const char *s, size_t n)
{
	while (n) {
		ssize_t w = write(cl->fd, s, n);

		if (w < 0) {
			if (errno == EINTR)
				continue;
			client_close(cl); /* includes a watcher that does not read */
			return;
		}
		s += w;
		n -= (size_t)w;
	}
}

static void client_read(struct client *cl)
{
	ssize_t n = read(cl->fd, cl->buf + cl->len, sizeof(cl->buf) - cl->len - 1);
	char *nl;

	if (n <= 0) {
		if (n < 0 && (errno == EAGAIN || errno == EINTR))
			return;
		client_close(cl);
		return;
	}
	cl->len += (size_t)n;
	cl->buf[cl->len] = 0;
	while ((nl = memchr(cl->buf, '\n', cl->len))) {
		/* a long preset list must not be cut: room for every preset id */
		static char out[REPLY_MAX];
		struct sb b;
		size_t used = (size_t)(nl - cl->buf) + 1;

		*nl = 0;
		sb_init(&b, out, sizeof(out));
		handle(cl, cl->buf, &b);
		if (b.over) {
			sb_init(&b, out, sizeof(out));
			reply_err(&b, "reply too long");
		}
		memmove(cl->buf, cl->buf + used, cl->len - used);
		cl->len -= used;
		client_send(cl, out, b.len);
		if (cl->fd < 0)
			return;
	}
	if (cl->len >= sizeof(cl->buf) - 1) {
		const char *e = "{\"status\":\"error\",\"error\":\"request too long\"}\n";

		client_send(cl, e, strlen(e));
		client_close(cl);
	}
}

static int listen_socket(void)
{
	struct sockaddr_un a;
	int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);

	if (fd < 0)
		return -1;
	memset(&a, 0, sizeof(a));
	a.sun_family = AF_UNIX;
	snprintf(a.sun_path, sizeof(a.sun_path), "%s", sock_path);
	unlink(sock_path);
	if (bind(fd, (struct sockaddr *)&a, sizeof(a)) || listen(fd, 8)) {
		close(fd);
		return -1;
	}
	chmod(sock_path, 0666);
	return fd;
}

/* The IR-cut node of the module this backend replaces: a FIFO takes the same "1"/"0". */
static void ircut_fifo_open(void)
{
	struct stat st;

	if (!(engine_caps(&eng) & MOTOR_CAP_IRCUT) || !strcmp(be->name, "vendor"))
		return;
	snprintf(ir_fifo_path, sizeof(ir_fifo_path), "/dev/%s_ir_cut", be->name);
	if (stat(ir_fifo_path, &st) == 0 && !S_ISFIFO(st.st_mode))
		return;
	unlink(ir_fifo_path);
	if (mkfifo(ir_fifo_path, 0666) == 0) {
		chmod(ir_fifo_path, 0666);
		ir_fifo = open(ir_fifo_path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	}
}

static void ircut_fifo_read(void)
{
	char c[16];
	ssize_t n = read(ir_fifo, c, sizeof(c)), i;

	for (i = 0; i < n; i++)
		if (c[i] == '0' || c[i] == '1')
			engine_ircut(&eng, c[i] == '1');
}

static void write_active_flag(bool busy)
{
	static bool on;

	if (busy == on)
		return;
	on = busy;
	if (busy) {
		int fd = open(MOTORS_ACTIVE_FLAG, O_CREAT | O_WRONLY | O_TRUNC, 0644);

		if (fd >= 0)
			close(fd);
	} else {
		unlink(MOTORS_ACTIVE_FLAG);
	}
}

static void on_signal(int s)
{
	(void)s;
	quit = 1;
}

static int write_pid(const char *path)
{
	FILE *f = fopen(path, "w");

	if (!f)
		return -1;
	fprintf(f, "%ld\n", (long)getpid());
	fclose(f);
	return 0;
}

int main(int argc, char **argv)
{
	const char *pidfile = "/run/motors-daemon", *drv, *e;
	bool debug = false;
	int lfd, c, i, rc;
	long last_push = now_ms(), next_rvd = 0;
	int rvd_tries = 0;

	while ((c = getopt(argc, argv, "Dfhc:s:P:")) != -1) {
		switch (c) {
		case 'D': debug = true; break;
		case 'f': break; /* always foreground */
		case 'c': conf_path = optarg; break;
		case 's': sock_path = optarg; break;
		case 'P': pidfile = optarg; break;
		default:
			fprintf(stderr, "usage: motors-daemon [-D] [-c config] [-s socket] [-P pidfile]\n");
			return c == 'h' ? 0 : 2;
		}
	}
	if ((e = getenv("MOTORS_SOCK")))
		sock_path = e;
	openlog("motors-daemon", LOG_PID | (debug ? LOG_PERROR : 0), LOG_DAEMON);
	setlogmask(LOG_UPTO(debug ? LOG_DEBUG : LOG_INFO));

	if (!read_config(&dcfg))
		syslog(LOG_WARNING, "no usable motors section in %s, using defaults", conf_path);
	drv = pick_driver(&dcfg);
	be = backend_by_name(drv);
	if (!be) {
		syslog(LOG_ERR, "backend '%s' is not built into this daemon", drv);
		return 1;
	}
	rc = be->open(&dcfg.hw);
	if (rc) {
		syslog(LOG_ERR, "backend %s: open failed: %s", be->name, strerror(-rc));
		return 1;
	}
	engine_init(&eng, be, &dcfg.hw, dcfg.inv[AX_PAN], dcfg.inv[AX_TILT]);
	engine_set_home(&eng, dcfg.have_home, dcfg.home[AX_PAN], dcfg.home[AX_TILT]);

	lfd = listen_socket();
	if (lfd < 0) {
		syslog(LOG_ERR, "cannot listen on %s: %s", sock_path, strerror(errno));
		be->close();
		return 1;
	}
	ircut_fifo_open();
	view_from_config(&dcfg);
#ifdef MOTORS_WS
	if (mws_start(conf_path, &eng, ws_take_over))
		syslog(LOG_WARNING, "WebSocket listener not started, /dev/md still serves");
#endif
	write_pid(pidfile);
	for (i = 0; i < MAX_CLIENTS; i++)
		clients[i].fd = -1;
	signal(SIGTERM, on_signal);
	signal(SIGINT, on_signal);
	signal(SIGPIPE, SIG_IGN);
	syslog(LOG_INFO, "motors-daemon %s: backend %s, pan %d tilt %d steps", MOTORS_VERSION,
	       be->name, dcfg.hw.max[AX_PAN], dcfg.hw.max[AX_TILT]);

	while (!quit) {
		struct pollfd pfd[MAX_CLIENTS + 2 + MWS_FDS];
		int n = 0, map[MAX_CLIENTS + 2], timeout, k, nws = 0;
		struct motor_status st;

		engine_status(&eng, &st);
		timeout = st.busy ? TICK_MS : -1;
		if (rvd_tries < RVD_TRIES) {
			long left = next_rvd - now_ms();

			if (left < 0)
				left = 0;
			if (timeout < 0 || left < timeout)
				timeout = (int)left;
		}
		for (i = 0; i < MAX_CLIENTS; i++)
			if (clients[i].fd >= 0 && clients[i].watch) {
				long left = last_push + HEARTBEAT_MS - now_ms();

				if (left < 0)
					left = 0;
				if (timeout < 0 || left < timeout)
					timeout = (int)left;
				break;
			}
		pfd[n].fd = lfd;
		pfd[n].events = POLLIN;
		map[n++] = -1;
		if (ir_fifo >= 0) {
			pfd[n].fd = ir_fifo;
			pfd[n].events = POLLIN;
			map[n++] = -2;
		}
		for (i = 0; i < MAX_CLIENTS; i++)
			if (clients[i].fd >= 0) {
				pfd[n].fd = clients[i].fd;
				pfd[n].events = POLLIN;
				map[n++] = i;
			}
#ifdef MOTORS_WS
		{
			int wt = mws_timeout(now_ms());

			if (wt >= 0 && (timeout < 0 || wt < timeout))
				timeout = wt;
			nws = mws_pollfds(pfd + n);
		}
#endif
		rc = poll(pfd, n + nws, timeout);
		if (rc < 0 && errno != EINTR)
			break;
		for (k = 0; rc > 0 && k < n; k++) {
			if (!(pfd[k].revents & (POLLIN | POLLHUP | POLLERR)))
				continue;
			if (map[k] == -1) {
				int fd = accept(lfd, NULL, NULL);

				if (fd < 0)
					continue;
				for (i = 0; i < MAX_CLIENTS && clients[i].fd >= 0; i++)
					;
				if (i == MAX_CLIENTS) {
					close(fd);
					continue;
				}
				fcntl(fd, F_SETFL, O_NONBLOCK);
				fcntl(fd, F_SETFD, FD_CLOEXEC);
				memset(&clients[i], 0, sizeof(clients[i]));
				clients[i].fd = fd;
			} else if (map[k] == -2) {
				ircut_fifo_read();
			} else {
				client_read(&clients[map[k]]);
			}
		}
#ifdef MOTORS_WS
		if (rc > 0 && nws)
			mws_handle(pfd + n, nws, now_ms());
		mws_tick(now_ms());
#endif
		if (rvd_tries < RVD_TRIES && now_ms() >= next_rvd) {
			bool hf, vf;

			next_rvd = now_ms() + 2000;
			rvd_tries++;
			if (rvd_flip(&hf, &vf)) {
				engine_set_view(&eng, hf, vf);
				view_pushed = true;
				rvd_tries = RVD_TRIES;
				syslog(LOG_INFO, "picture flip from rvd: hflip %d vflip %d", hf, vf);
			}
		}
		if (engine_tick(&eng, now_ms()) || now_ms() - last_push >= HEARTBEAT_MS) {
			char out[1024];
			struct sb b;

			sb_init(&b, out, sizeof(out));
			reply_status(&b);
			for (i = 0; i < MAX_CLIENTS; i++)
				if (clients[i].fd >= 0 && clients[i].watch)
					client_send(&clients[i], out, b.len);
			last_push = now_ms();
		}
		engine_status(&eng, &st);
		write_active_flag(st.busy);
	}

#ifdef MOTORS_WS
	mws_stop();
#endif
	engine_stop(&eng);
	be->close();
	write_active_flag(false);
	unlink(sock_path);
	unlink(pidfile);
	if (ir_fifo >= 0)
		unlink(ir_fifo_path);
	syslog(LOG_INFO, "motors-daemon terminated");
	return 0;
}
