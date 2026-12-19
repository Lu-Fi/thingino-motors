/*
 * WebSocket control inside the daemon's poll loop (make WS=1).
 *
 * The listener and every client are plain non-blocking fds in the same poll
 * set as /dev/md; frames are parsed as bytes arrive and call engine_*()
 * directly, so a command costs no thread hand-off and the engine stays
 * single-threaded. The protocol:
 *
 *   ws[s]://<camera>:8089/ws?token=<token>   (or an X-Motors-Token header)
 *   -> {"type":"hello",x,y,x_max,y_max,speed,moving,inversion}
 *   <- move (rel|abs) / vector / stop / home / speed / status / subscribe / ping
 *
 * A vector (joystick) move is an engine continuous move with a lease that
 * this layer renews only while its client is alive, so a closed tab or a
 * silent client stops the head. A held button ("move rel" by a full travel,
 * then "stop") is the same kind of move. Homing is the engine's calibrate.
 *
 * Costs of the single loop: a write that blocks (a peer that does not read)
 * holds the loop up to WRITE_BUDGET_MS before the peer is dropped, and a TLS
 * handshake computes inside the loop, so only one runs at a time.
 */
#ifdef MOTORS_WS

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <syslog.h>
#include <unistd.h>

#include <json_config.h>

#include "engine.h"
#include "motors_ws.h"
#include "proto.h"
#include "ws.h"
#ifdef MOTORS_WS_TLS
#include "ws_tls.h"
#endif
#include "ws_token.h"

#define WS_PATH "/ws"
#define WS_DEFAULT_PORT 8089
#ifdef MOTORS_WS_TLS
#define WS_TLS_FLAG_FILE "/run/motors.tls"
#define TLS_HS_TIMEOUT_MS 15000
#endif
#define HS_TIMEOUT_MS 5000
#define PING_MS 20000
#define LIVENESS_MS (3 * PING_MS)
#define HEARTBEAT_MS 5000
#define WRITE_BUDGET_MS 250 /* one blocked write; a peer that stops reading is dropped */
#define MAX_PENDING 4	    /* handshakes on top of max_clients */
#define PENDING_MIN_AGE_MS 500
#define MAX_STRIKES 50
#define MSGS_PER_ROUND 16
#define MAX_ABS 100000
#define MAX_REL 100000
/* held moves: the engine lease, its renewal, and the client deadman */
#define LEASE_MS 500
#define RENEW_MS 150
#define DEADMAN_PING_MS 500
#define DEADMAN_MS 1500
/* joystick feel: dead zone with hysteresis, minimum speed, curve */
#define VEC_DEADZONE 40	   /* an axis that moves keeps going above this */
#define VEC_DEADZONE_ON 90 /* an idle axis has to clear this first */
#define VEC_MIN_PCT 12
#define VEC_CURVE_DEFAULT 2.0

enum cstate { C_FREE = 0, C_SNIFF, C_TLS, C_HTTP, C_OPEN };

struct wcl {
	enum cstate st;
	ws_io io;
	ws_conn ws;
	bool local;
	char peer[INET_ADDRSTRLEN];
	long since, deadline;
	short events;
	ws_handshake *hs; /* only while the HTTP head is read */
	unsigned char rx[2 * WS_MAX_PAYLOAD];
	size_t rxlen;
	int push_ms;
	long last_poll, last_sent, last_ping;
	long long tokens_milli;
	long bucket;
	int strikes;
	int last_x, last_y, last_moving;
	bool backlog;  /* complete messages wait in rx for the next round */
#ifdef MOTORS_WS_TLS
	bool tls_more; /* mbedTLS holds decrypted bytes poll() cannot see */
	long tls_since;
#endif
};

static struct {
	bool enabled;
	int port;
	char bind[48];
	char token[128];
	char token_file[128];
	char origins[256];
	int max_clients;
	int rate_limit;
	int push_ms;
	bool trust_loopback;
#ifdef MOTORS_WS_TLS
	bool tls;
	char tls_cert[128];
	char tls_key[128];
#endif
	double curve;
} cfg;

static struct engine *eng;
static void (*take_over_cb)(void);
static int lfd = -1;
static struct wcl *cls[MWS_MAX_FDS - 1];
static int nslots;
#ifdef MOTORS_WS_TLS
static ws_tls_ctx *tls_ctx;
#endif

/* the client whose move runs, and whether that move dies with it */
static int owner = -1;
static bool held;
static int vdir[NAXES];
static double vvel[NAXES]; /* steps/s, signed */
static long last_renew;

static int clampi(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

/* ---- config ---- */

static void jstr_copy(JsonValue *m, const char *k, char *out, size_t cap)
{
	JsonValue *v = get_object_item(m, k);

	if (v && v->type == JSON_STRING && v->value.string)
		snprintf(out, cap, "%s", v->value.string);
}

static bool jbool_get(JsonValue *m, const char *k, bool *out)
{
	JsonValue *v = get_object_item(m, k);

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

static bool jnum_get(JsonValue *m, const char *k, double *out)
{
	JsonValue *v = get_object_item(m, k);

	if (v && v->type == JSON_NUMBER) {
		*out = json_number_get_double(v);
		return true;
	}
	if (v && v->type == JSON_STRING && v->value.string && v->value.string[0]) {
		char *end;
		double d = strtod(v->value.string, &end);

		if (!*end) {
			*out = d;
			return true;
		}
	}
	return false;
}

static void jint_get(JsonValue *m, const char *k, int *out)
{
	double d;

	if (jnum_get(m, k, &d) && d > -1e6 && d < 1e6)
		*out = (int)d;
}

static void read_cfg(const char *conf)
{
	JsonValue *root = parse_json_file(conf), *m;
	double d;

	memset(&cfg, 0, sizeof(cfg));
	cfg.port = WS_DEFAULT_PORT;
	snprintf(cfg.bind, sizeof(cfg.bind), "0.0.0.0");
	snprintf(cfg.token_file, sizeof(cfg.token_file), "/run/motors.token");
	cfg.max_clients = 4;
	cfg.rate_limit = 25; /* the UI's hold loop sends ~11/s */
	cfg.push_ms = 150;
	cfg.trust_loopback = true;
#ifdef MOTORS_WS_TLS
	cfg.tls = true;
#endif
	cfg.curve = VEC_CURVE_DEFAULT;
	if (!root)
		return;
	m = get_object_item(root, "motors");
	if (m && m->type == JSON_OBJECT) {
		jbool_get(m, "ws_enabled", &cfg.enabled);
		jint_get(m, "ws_port", &cfg.port);
		jstr_copy(m, "ws_bind", cfg.bind, sizeof(cfg.bind));
		jstr_copy(m, "ws_token", cfg.token, sizeof(cfg.token));
		jstr_copy(m, "ws_token_file", cfg.token_file, sizeof(cfg.token_file));
		jstr_copy(m, "ws_origins", cfg.origins, sizeof(cfg.origins));
		jint_get(m, "ws_max_clients", &cfg.max_clients);
		jint_get(m, "ws_rate_limit", &cfg.rate_limit);
		jint_get(m, "ws_push_ms", &cfg.push_ms);
		jbool_get(m, "ws_trust_loopback", &cfg.trust_loopback);
#ifdef MOTORS_WS_TLS
		jbool_get(m, "ws_tls", &cfg.tls);
		jstr_copy(m, "ws_tls_cert", cfg.tls_cert, sizeof(cfg.tls_cert));
		jstr_copy(m, "ws_tls_key", cfg.tls_key, sizeof(cfg.tls_key));
#endif
		if (jnum_get(m, "joystick_sensitivity", &d) && !isnan(d) && d >= 0.05 && d <= 4.0)
			cfg.curve = d;
	}
	free_json_value(root);
	cfg.port = clampi(cfg.port, 1, 65535);
	cfg.max_clients = clampi(cfg.max_clients, 1, MWS_MAX_FDS - 1 - MAX_PENDING);
	cfg.rate_limit = clampi(cfg.rate_limit, 1, 500);
	cfg.push_ms = clampi(cfg.push_ms, 50, 5000);
}

#ifdef MOTORS_WS_TLS
/* ---- TLS ---- */

static const char *const tls_candidates[][2] = {
	{ "/etc/ssl/certs/timps.crt", "/etc/ssl/private/timps.key" },
	{ "/etc/ssl/certs/uhttpd.crt", "/etc/ssl/private/uhttpd.key" },
};

static bool usable_file(const char *p)
{
	struct stat st;

	return stat(p, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > 0;
}

static void tls_flag(bool on)
{
	if (on) {
		int fd = open(WS_TLS_FLAG_FILE, O_WRONLY | O_CREAT | O_TRUNC, 0644);

		if (fd >= 0)
			close(fd);
	} else {
		unlink(WS_TLS_FLAG_FILE);
	}
}

static void tls_init(void)
{
	const char *cert = NULL, *key = NULL;
	size_t i;

	tls_flag(false);
	if (!cfg.tls)
		return;
	if (cfg.tls_cert[0] && cfg.tls_key[0]) {
		cert = cfg.tls_cert;
		key = cfg.tls_key;
	}
	for (i = 0; !cert && i < sizeof(tls_candidates) / sizeof(tls_candidates[0]); i++)
		if (usable_file(tls_candidates[i][0]) && usable_file(tls_candidates[i][1])) {
			cert = tls_candidates[i][0];
			key = tls_candidates[i][1];
		}
	if (!cert) {
		syslog(LOG_INFO, "ws: no TLS certificate, plain ws:// only");
		return;
	}
	tls_ctx = ws_tls_ctx_new(cert, key);
	if (!tls_ctx) {
		syslog(LOG_WARNING, "ws: TLS setup failed, plain ws:// only");
		return;
	}
	syslog(LOG_INFO, "ws: wss:// on the same port, certificate %s", cert);
	tls_flag(true);
}
#endif

#ifdef MOTORS_WS_TLS
/* decrypted bytes waiting inside mbedTLS: read again next round */
static bool tls_more(const struct wcl *c)
{
	return c->tls_more;
}
#else
static bool tls_more(const struct wcl *c)
{
	(void)c;
	return false;
}
#endif

/* ---- byte I/O ---- */

static ssize_t cread(struct wcl *c, void *buf, size_t n)
{
#ifdef MOTORS_WS_TLS
	if (c->io.tls)
		return ws_tls_read((ws_tls_conn *)c->io.tls, buf, n);
#endif
	return recv(c->io.fd, buf, n, 0);
}

/* ---- frames out (all strings here are literals or numbers) ---- */

static void status_now(struct motor_status *st)
{
	engine_status(eng, st);
}

static unsigned inversion_bits(void)
{
	return (unsigned)(eng->inv[AX_PAN] != eng->view[AX_PAN]) |
	       (unsigned)(eng->inv[AX_TILT] != eng->view[AX_TILT]) << 1;
}

static int send_status(struct wcl *c, const char *type, const struct motor_status *st)
{
	char b[256];

	snprintf(b, sizeof(b),
		 "{\"type\":\"%s\",\"x\":%d,\"y\":%d,\"x_max\":%d,\"y_max\":%d,\"speed\":%d,"
		 "\"moving\":%s,\"inversion\":%u}",
		 type, st->pos[AX_PAN], st->pos[AX_TILT], st->max[AX_PAN], st->max[AX_TILT],
		 st->speed[AX_PAN], st->busy ? "true" : "false", inversion_bits());
	return ws_send_text(&c->io, b);
}

static int send_error(struct wcl *c, long id, const char *code, const char *msg)
{
	char b[256];

	if (id >= 0)
		snprintf(b, sizeof(b), "{\"type\":\"error\",\"id\":%ld,\"code\":\"%s\",\"msg\":\"%s\"}", id,
			 code, msg);
	else
		snprintf(b, sizeof(b), "{\"type\":\"error\",\"code\":\"%s\",\"msg\":\"%s\"}", code, msg);
	return ws_send_text(&c->io, b);
}

static int send_ack(struct wcl *c, long id, const char *cmd, bool xy, int x, int y)
{
	char b[160];

	if (xy)
		snprintf(b, sizeof(b), "{\"type\":\"ack\",\"id\":%ld,\"cmd\":\"%s\",\"x\":%d,\"y\":%d}", id,
			 cmd, x, y);
	else
		snprintf(b, sizeof(b), "{\"type\":\"ack\",\"id\":%ld,\"cmd\":\"%s\"}", id, cmd);
	return ws_send_text(&c->io, b);
}

/* ---- ownership of the running move ---- */

void mws_drop_owner(void)
{
	owner = -1;
	held = false;
	vdir[AX_PAN] = vdir[AX_TILT] = 0;
	vvel[AX_PAN] = vvel[AX_TILT] = 0;
}

/* idx drives the axes now; held = the move stops when idx goes away */
static void claim(int idx, bool h)
{
	if (take_over_cb)
		take_over_cb(); /* drops /dev/md holds and calls mws_drop_owner() */
	owner = idx;
	held = h;
}

static bool engine_continuous_on(void)
{
	return eng->cont[AX_PAN] || eng->cont[AX_TILT];
}

static void held_stop(const char *why, const struct wcl *c)
{
	if (engine_continuous_on() || eng->target[AX_PAN] >= 0 || eng->target[AX_TILT] >= 0)
		engine_stop(eng);
	syslog(LOG_INFO, "ws: %s %s, move stopped", c ? c->peer : "client", why);
	mws_drop_owner();
}

/* ---- commands ---- */

static int vec_dir(int v, int prev)
{
	int mag = v < 0 ? -v : v, sign = (v > 0) - (v < 0);
	int thr = prev && sign == prev ? VEC_DEADZONE : VEC_DEADZONE_ON;

	return mag > thr ? sign : 0;
}

static double vec_speed(int defl, int ref)
{
	int mag = defl < 0 ? -defl : defl;
	double r;

	if (mag > 1000)
		mag = 1000;
	r = pow((double)(mag - VEC_DEADZONE) / (1000 - VEC_DEADZONE), cfg.curve);
	r = ref * (VEC_MIN_PCT + (100 - VEC_MIN_PCT) * r) / 100.0;
	return r < 2 ? 2 : r; /* engine_continuous: |v| <= 1 is a fraction */
}

static bool num_in(const struct req *r, const char *k, double lo, double hi, double *out, bool *bad)
{
	if (!req_num(r, k, out))
		return false;
	if (isnan(*out) || *out < lo || *out > hi)
		*bad = true;
	return true;
}

static int start_held(struct wcl *c, int idx, long id, const char *cmd, double vx, double vy, long now)
{
	int rc;

	rc = engine_continuous(eng, vx, vy, LEASE_MS, now);
	if (rc == -EBUSY)
		return send_error(c, id, "busy", "calibrating");
	if (rc)
		return send_error(c, id, "internal", "move failed");
	claim(idx, true);
	vvel[AX_PAN] = vx;
	vvel[AX_TILT] = vy;
	last_renew = now;
	c->last_ping = 0; /* the deadman ping starts now */
	return send_ack(c, id, cmd, true, (int)vx, (int)vy);
}

static int handle_command(struct wcl *c, int idx, const char *text, long now)
{
	struct req r;
	struct motor_status st;
	const char *cmd;
	double v, sp = 0;
	long id = -1;
	int speed = 0;
	bool bad = false;

	if (proto_parse(text, &r))
		return send_error(c, -1, "bad_json", "not a flat JSON object");
	if (req_num(&r, "id", &v) && v >= 0 && v <= 2147483647.0)
		id = (long)v;
	cmd = req_str(&r, "cmd");
	if (!cmd)
		return send_error(c, id, "bad_request", "missing cmd");
	if (num_in(&r, "speed", 0, 2000, &sp, &bad) && bad)
		return send_error(c, id, "bad_speed", "speed out of range 0..2000");
	speed = (int)sp;
	if (eng->cal && strcmp(cmd, "stop") && strcmp(cmd, "ping") && strcmp(cmd, "status") &&
	    strcmp(cmd, "subscribe") && strcmp(cmd, "vector"))
		return send_error(c, id, "busy", "homing in progress");

	if (!strcmp(cmd, "move")) {
		const char *mode = req_str(&r, "mode");
		bool abs_mode = mode && !strcmp(mode, "abs");
		double x = 0, y = 0;
		bool hx, hy;
		int rc;

		if (mode && !abs_mode && strcmp(mode, "rel"))
			return send_error(c, id, "bad_request", "mode must be rel or abs");
		hx = num_in(&r, "x", abs_mode ? 0 : -MAX_REL, abs_mode ? MAX_ABS : MAX_REL, &x, &bad);
		hy = num_in(&r, "y", abs_mode ? 0 : -MAX_REL, abs_mode ? MAX_ABS : MAX_REL, &y, &bad);
		if (!hx && !hy)
			return send_error(c, id, "bad_request", "move needs x and/or y");
		if (bad)
			return send_error(c, id, "out_of_range",
					  abs_mode ? "absolute target out of range" : "relative delta out of range");
		status_now(&st);
		if (!abs_mode) {
			int dx = (int)lround(x), dy = (int)lround(y);
			bool full_x = !dx || (st.max[AX_PAN] > 0 && abs(dx) >= st.max[AX_PAN]);
			bool full_y = !dy || (st.max[AX_TILT] > 0 && abs(dy) >= st.max[AX_TILT]);

			/* a held button asks for a full travel and sends stop on release */
			if ((dx || dy) && full_x && full_y)
				return start_held(c, idx, id, "move",
						  dx ? (dx > 0 ? 1 : -1) * (double)(speed > 0 ? speed : st.speed[AX_PAN]) : 0,
						  dy ? (dy > 0 ? 1 : -1) * (double)(speed > 0 ? speed : st.speed[AX_TILT]) : 0,
						  now);
			rc = engine_move(eng, dx, dy, speed);
			x = clampi(st.pos[AX_PAN] + dx, 0, st.max[AX_PAN]);
			y = clampi(st.pos[AX_TILT] + dy, 0, st.max[AX_TILT]);
		} else {
			rc = engine_goto(eng, hx, (int)lround(x), hy, (int)lround(y), speed);
			x = hx ? clampi((int)lround(x), 0, st.max[AX_PAN]) : st.pos[AX_PAN];
			y = hy ? clampi((int)lround(y), 0, st.max[AX_TILT]) : st.pos[AX_TILT];
		}
		if (rc == -EBUSY)
			return send_error(c, id, "busy", "homing in progress");
		if (rc)
			return send_error(c, id, "internal", "move failed");
		claim(idx, false); /* only a command that ran takes the axes over */
		return send_ack(c, id, "move", true, (int)x, (int)y);
	}
	if (!strcmp(cmd, "vector")) {
		double x = 0, y = 0;
		bool hx = num_in(&r, "x", -1e9, 1e9, &x, &bad), hy = num_in(&r, "y", -1e9, 1e9, &y, &bad);
		int ix, iy, dx, dy;

		if (!hx && !hy)
			return send_error(c, id, "bad_request", "vector needs x and/or y");
		ix = (int)(x < -1000 ? -1000 : x > 1000 ? 1000 : x);
		iy = (int)(y < -1000 ? -1000 : y > 1000 ? 1000 : y);
		dx = vec_dir(ix, owner == idx ? vdir[AX_PAN] : 0);
		dy = vec_dir(iy, owner == idx ? vdir[AX_TILT] : 0);
		if (!dx && !dy) {
			/* release; during calibrate there is nothing of ours to stop */
			if (!eng->cal && owner == idx && held)
				engine_stop(eng);
			if (owner == idx)
				mws_drop_owner();
			return send_ack(c, id, "vector", true, 0, 0);
		}
		if (eng->cal)
			return send_error(c, id, "busy", "homing in progress");
		status_now(&st);
		{
			double vx = dx ? dx * vec_speed(ix, speed > 0 ? speed : st.speed[AX_PAN]) : 0;
			double vy = dy ? dy * vec_speed(iy, speed > 0 ? speed : st.speed[AX_TILT]) : 0;
			int rc = start_held(c, idx, id, "vector", vx, vy, now);

			vdir[AX_PAN] = dx;
			vdir[AX_TILT] = dy;
			return rc;
		}
	}
	if (!strcmp(cmd, "stop")) {
		claim(idx, false);
		engine_stop(eng);
		mws_drop_owner();
		return send_ack(c, id, "stop", false, 0, 0);
	}
	if (!strcmp(cmd, "home")) {
		int rc;

		rc = engine_caps(eng) & MOTOR_CAP_HOMING ? engine_calibrate(eng, now) : engine_home(eng);
		if (rc)
			return send_error(c, id, rc == -EBUSY ? "busy" : "internal",
					  rc == -EBUSY ? "homing already in progress" : "cannot home");
		claim(idx, false);
		return send_ack(c, id, "home", false, 0, 0);
	}
	if (!strcmp(cmd, "speed")) {
		if (speed <= 0)
			return send_error(c, id, "bad_request", "speed must be > 0");
		if (engine_set_speed(eng, -1, speed))
			return send_error(c, id, "bad_speed", eng->err ? eng->err : "speed out of range");
		return send_ack(c, id, "speed", false, 0, 0);
	}
	if (!strcmp(cmd, "status")) {
		status_now(&st);
		return send_status(c, "status", &st);
	}
	if (!strcmp(cmd, "subscribe")) {
		int rc;

		if (req_num(&r, "interval_ms", &v) && !isnan(v))
			c->push_ms = v <= 0 ? 0 : clampi(v > 5000 ? 5000 : (int)v, 50, 5000);
		else
			c->push_ms = cfg.push_ms;
		rc = send_ack(c, id, "subscribe", false, 0, 0);
		if (rc == WS_OK && c->push_ms) {
			status_now(&st);
			rc = send_status(c, "status", &st);
			c->last_poll = c->last_sent = now;
			c->last_x = st.pos[AX_PAN];
			c->last_y = st.pos[AX_TILT];
			c->last_moving = st.busy;
		}
		return rc;
	}
	if (!strcmp(cmd, "ping"))
		return send_ack(c, id, "ping", false, 0, 0);
	return send_error(c, id, "unknown_cmd", "unsupported cmd");
}

static bool rate_ok(struct wcl *c, long now)
{
	long long cap = (long long)cfg.rate_limit * 1000;

	c->tokens_milli += (now - c->bucket) * (long long)cfg.rate_limit;
	c->bucket = now;
	if (c->tokens_milli > cap)
		c->tokens_milli = cap;
	if (c->tokens_milli < 1000)
		return false;
	c->tokens_milli -= 1000;
	return true;
}

/* ---- handshake policy ---- */

/* host part of an Origin or Host value, lower case; "[v6]" kept whole */
static void origin_host(const char *in, char *out, size_t cap)
{
	const char *p = strstr(in, "://");
	size_t i = 0;

	p = p ? p + 3 : in;
	if (*p == '[') {
		while (*p && *p != ']' && i + 2 < cap)
			out[i++] = (char)tolower((unsigned char)*p++);
		if (*p == ']')
			out[i++] = ']';
		out[i] = 0;
		return;
	}
	while (*p && *p != ':' && *p != '/' && i + 1 < cap)
		out[i++] = (char)tolower((unsigned char)*p++);
	out[i] = 0;
}

/* Same host as the page, or listed in motors.ws_origins; no Origin = not a browser */
static bool origin_allowed(const ws_handshake *hs)
{
	char oh[128], hh[128];
	const char *p = cfg.origins;

	if (!hs->has_origin)
		return true;
	if (!hs->origin[0])
		return false;
	origin_host(hs->origin, oh, sizeof(oh));
	if (!oh[0])
		return false;
	origin_host(hs->host, hh, sizeof(hh));
	if (hh[0] && !strcmp(oh, hh))
		return true;
	while (*p) {
		char e[128], eh[128];
		size_t i = 0;

		while (*p == ' ' || *p == ',')
			p++;
		while (*p && *p != ',' && i + 1 < sizeof(e))
			e[i++] = *p++;
		while (*p && *p != ',')
			p++;
		while (i && e[i - 1] == ' ')
			i--;
		e[i] = 0;
		if (!e[0])
			continue;
		origin_host(e, eh, sizeof(eh));
		if (eh[0] && !strcmp(oh, eh))
			return true;
	}
	return false;
}

static bool authorized(const ws_handshake *hs, bool local)
{
	char tok[160];
	bool ok = false;

	if (local)
		return true;
	if (ws_header(hs, "X-Motors-Token", tok, sizeof(tok)) && tok[0])
		ok = ws_token_check(tok);
	if (!ok && ws_query_param(hs->query, "token", tok, sizeof(tok)))
		ok = ws_token_check(tok);
	memset(tok, 0, sizeof(tok));
	return ok;
}

static int open_clients(void)
{
	int i, n = 0;

	for (i = 0; i < nslots; i++)
		if (cls[i] && cls[i]->st == C_OPEN)
			n++;
	return n;
}

/* ---- client life cycle ---- */

static void client_close(int i, const char *why)
{
	struct wcl *c = cls[i];

	if (!c)
		return;
	if (owner == i) {
		if (held)
			held_stop(why, c);
		else
			mws_drop_owner();
	}
	if (c->st == C_OPEN)
		syslog(LOG_INFO, "ws: client %s disconnected (%s)", c->peer, why);
#ifdef MOTORS_WS_TLS
	if (c->io.tls) {
		if (c->st == C_TLS)
			ws_tls_abort((ws_tls_conn *)c->io.tls);
		else
			ws_tls_close((ws_tls_conn *)c->io.tls);
	}
#endif
	shutdown(c->io.fd, SHUT_RDWR);
	close(c->io.fd);
	free(c->hs);
	free(c);
	cls[i] = NULL;
}

static void close_with(int i, int code, const char *reason)
{
	if (cls[i]->st == C_OPEN)
		ws_send_close(&cls[i]->io, code, reason);
	client_close(i, reason);
}

static void handshake_done(int i, long now)
{
	struct wcl *c = cls[i];
	ws_handshake *hs = c->hs;
	struct motor_status st;

	if (ws_handshake_parse(hs) != WS_OK) {
		client_close(i, "bad request line");
		return;
	}
	if (strcmp(hs->path, WS_PATH)) {
		ws_handshake_reject(&c->io, 404, "Not Found", "not found\n");
		client_close(i, "wrong path");
		return;
	}
	if (!ws_handshake_is_upgrade(hs)) {
		ws_handshake_reject(&c->io, 400, "Bad Request", "expected a WebSocket version 13 upgrade\n");
		client_close(i, "not an upgrade");
		return;
	}
	if (!origin_allowed(hs)) {
		syslog(LOG_WARNING, "ws: rejected an Origin from %s", c->peer);
		ws_handshake_reject(&c->io, 403, "Forbidden", "origin not allowed\n");
		client_close(i, "origin");
		return;
	}
	if (!authorized(hs, c->local)) {
		syslog(LOG_WARNING, "ws: unauthorized connection from %s", c->peer);
		ws_handshake_reject(&c->io, 401, "Unauthorized", "token required\n");
		client_close(i, "token");
		return;
	}
	if (open_clients() >= cfg.max_clients) {
		syslog(LOG_WARNING, "ws: connection limit (%d) reached, rejecting %s", cfg.max_clients, c->peer);
		ws_handshake_reject(&c->io, 503, "Service Unavailable", "too many clients\n");
		client_close(i, "limit");
		return;
	}
	if (ws_handshake_accept(&c->io, hs) != WS_OK) {
		client_close(i, "write");
		return;
	}
	free(c->hs);
	c->hs = NULL;
	c->st = C_OPEN;
	ws_conn_init(&c->ws, &c->io, now);
	c->tokens_milli = (long long)cfg.rate_limit * 1000;
	c->bucket = c->last_ping = c->last_poll = c->last_sent = now;
	c->last_x = c->last_y = c->last_moving = -1;
	syslog(LOG_INFO, "ws: client connected from %s%s", c->peer, c->local ? " (loopback)" : "");
	status_now(&st);
	if (send_status(c, "hello", &st) != WS_OK)
		client_close(i, "write");
}

static void read_http(int i, long now)
{
	struct wcl *c = cls[i];
	ws_handshake *hs = c->hs;

	for (;;) {
		ssize_t r = cread(c, hs->head + hs->head_len, WS_MAX_HANDSHAKE - hs->head_len);

		if (r == 0) {
			client_close(i, "eof");
			return;
		}
		if (r < 0) {
			if (errno == EINTR)
				continue;
			if (errno != EAGAIN && errno != EWOULDBLOCK)
				client_close(i, "read");
			return;
		}
		hs->head_len += (size_t)r;
		hs->head[hs->head_len] = 0;
		if (strstr(hs->head, "\r\n\r\n") || strstr(hs->head, "\n\n")) {
			handshake_done(i, now);
			return;
		}
		if (hs->head_len >= WS_MAX_HANDSHAKE) {
			client_close(i, "head too long");
			return;
		}
	}
}

/*
 * Handle the complete messages in the receive buffer, at most
 * MSGS_PER_ROUND per loop round so one client cannot hold the loop; the
 * rest waits as a backlog for the next round.
 */
static void parse_frames(int i, long now)
{
	struct wcl *c = cls[i];
	int msgs = 0;

	c->backlog = false;
	for (;;) {
		unsigned char msg[WS_MAX_PAYLOAD + 1];
		size_t used = 0, len = 0;
		int op = 0, rc;

		if (msgs == MSGS_PER_ROUND) {
			c->backlog = c->rxlen > 0;
			return;
		}
		rc = ws_frame_feed(&c->ws, c->rx, c->rxlen, &used, &op, msg, sizeof(msg), &len, now);
		if (used) {
			memmove(c->rx, c->rx + used, c->rxlen - used);
			c->rxlen -= used;
		}
		if (rc == WS_AGAIN)
			return;
		if (rc == WS_CLOSED) {
			close_with(i, WS_CLOSE_NORMAL, "bye");
			return;
		}
		if (rc == WS_EIO) { /* a pong did not go out: no close frame either */
			client_close(i, "write");
			return;
		}
		if (rc != WS_OK) {
			close_with(i, rc == WS_ETOOBIG ? WS_CLOSE_TOO_BIG : WS_CLOSE_PROTOCOL,
				   rc == WS_ETOOBIG ? "frame too large" : "protocol error");
			return;
		}
		if (op != WS_OP_TEXT) {
			close_with(i, WS_CLOSE_UNSUPPORTED, "text frames only");
			return;
		}
		msgs++;
		if (!rate_ok(c, now)) {
			if (++c->strikes > MAX_STRIKES) {
				syslog(LOG_WARNING, "ws: %s exceeded the command rate, closing", c->peer);
				close_with(i, WS_CLOSE_POLICY, "rate limit exceeded");
				return;
			}
			if (send_error(c, -1, "rate_limited", "too many commands") != WS_OK) {
				client_close(i, "write");
				return;
			}
			continue;
		}
		c->strikes = 0;
		if (handle_command(c, i, (const char *)msg, now) != WS_OK) {
			client_close(i, "write");
			return;
		}
		c->last_poll = 0; /* the next tick pushes the effect */
	}
}

/* one read per loop round: level-triggered poll brings the rest */
static void read_frames(int i, long now)
{
	struct wcl *c = cls[i];
	ssize_t r;

	if (c->backlog)
		return; /* the backlog first; poll asks again */
#ifdef MOTORS_WS_TLS
	c->tls_more = false;
#endif
	do
		r = cread(c, c->rx + c->rxlen, sizeof(c->rx) - c->rxlen);
	while (r < 0 && errno == EINTR);
	if (r == 0) {
		client_close(i, "closed");
		return;
	}
	if (r < 0) {
		if (errno != EAGAIN && errno != EWOULDBLOCK)
			client_close(i, "read error");
		return;
	}
	c->rxlen += (size_t)r;
#ifdef MOTORS_WS_TLS
	c->tls_more = c->io.tls && ws_tls_pending((ws_tls_conn *)c->io.tls) > 0;
#endif
	parse_frames(i, now);
	if (cls[i] && c->rxlen == sizeof(c->rx) && !c->backlog)
		close_with(i, WS_CLOSE_TOO_BIG, "frame too large");
}

#ifdef MOTORS_WS_TLS
static void tls_step(int i, long now)
{
	struct wcl *c = cls[i];
	int r = ws_tls_step((ws_tls_conn *)c->io.tls, &c->events);

	if (r < 0) {
		client_close(i, "tls handshake");
		return;
	}
	if (r == 0) {
		c->st = C_HTTP;
		c->deadline = now + HS_TIMEOUT_MS;
		c->events = POLLIN;
		read_http(i, now); /* the request may already sit in the TLS buffer */
	}
}
#endif

static void sniff(int i, long now)
{
	struct wcl *c = cls[i];
	unsigned char b = 0;
	ssize_t r = recv(c->io.fd, &b, 1, MSG_PEEK);

	if (r == 0 || (r < 0 && errno != EAGAIN && errno != EINTR)) {
		client_close(i, "eof");
		return;
	}
	if (r < 0)
		return;
#ifdef MOTORS_WS_TLS
	if (b == 0x16 && tls_ctx) { /* a TLS ClientHello record */
		int k;

		/*
		 * The handshake computes inside the loop: one at a time. A new
		 * ClientHello takes the slot from one that has waited for its
		 * peer longer than PENDING_MIN_AGE_MS, so a stalled peer cannot
		 * hold wss:// for the whole handshake deadline.
		 */
		for (k = 0; k < nslots; k++)
			if (k != i && cls[k] && cls[k]->st == C_TLS) {
				if (now - cls[k]->tls_since < PENDING_MIN_AGE_MS) {
					client_close(i, "another TLS handshake runs");
					return;
				}
				client_close(k, "TLS handshake slot taken over");
			}
		c->io.tls = ws_tls_begin(tls_ctx, c->io.fd);
		if (!c->io.tls) {
			client_close(i, "tls setup");
			return;
		}
		c->st = C_TLS;
		c->tls_since = now;
		c->deadline = now + TLS_HS_TIMEOUT_MS;
		tls_step(i, now);
		return;
	}
#endif
	c->st = C_HTTP;
	read_http(i, now);
}

static void accept_one(long now)
{
	struct sockaddr_in a;
	socklen_t al = sizeof(a);
	int fd = accept4(lfd, (struct sockaddr *)&a, &al, SOCK_NONBLOCK | SOCK_CLOEXEC), i, one = 1;
	int oldest = -1;
	struct wcl *c;

	if (fd < 0)
		return;
	for (i = 0; i < nslots && cls[i]; i++)
		;
	if (i == nslots) {
		/* full: a handshake that has had its chance makes room */
		for (i = 0; i < nslots; i++)
			if (cls[i]->st != C_OPEN && now - cls[i]->since >= PENDING_MIN_AGE_MS &&
			    (oldest < 0 || cls[i]->since < cls[oldest]->since))
				oldest = i;
		if (oldest < 0) {
			close(fd);
			return;
		}
		client_close(oldest, "evicted");
		i = oldest;
	}
	c = calloc(1, sizeof(*c));
	if (c && !(c->hs = calloc(1, sizeof(*c->hs)))) {
		free(c);
		c = NULL;
	}
	if (!c) {
		close(fd);
		return;
	}
	setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
	setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
	c->io.fd = fd;
	c->local = cfg.trust_loopback && (ntohl(a.sin_addr.s_addr) >> 24) == 127;
	inet_ntop(AF_INET, &a.sin_addr, c->peer, sizeof(c->peer));
	c->since = now;
	c->deadline = now + HS_TIMEOUT_MS;
	c->events = POLLIN;
#ifdef MOTORS_WS_TLS
	c->st = tls_ctx ? C_SNIFF : C_HTTP;
#else
	c->st = C_HTTP;
#endif
	cls[i] = c;
}

/* ---- loop interface ---- */

int mws_start(const char *conf, struct engine *e, void (*take_over)(void))
{
	struct sockaddr_in a;
	int one = 1;

	eng = e;
	take_over_cb = take_over;
	read_cfg(conf);
	if (!cfg.enabled) {
		memset(cfg.token, 0, sizeof(cfg.token));
		return 0;
	}
	if (!ws_token_init(cfg.token, cfg.token_file)) {
		syslog(LOG_ERR, "ws: no usable credential, listener not started");
		memset(cfg.token, 0, sizeof(cfg.token));
		return -1;
	}
	memset(cfg.token, 0, sizeof(cfg.token));
	nslots = cfg.max_clients + MAX_PENDING;
	if (nslots > MWS_MAX_FDS - 1)
		nslots = MWS_MAX_FDS - 1;
	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons((unsigned short)cfg.port);
	if (inet_pton(AF_INET, cfg.bind, &a.sin_addr) != 1) {
		syslog(LOG_WARNING, "ws: bad ws_bind '%s', using 0.0.0.0", cfg.bind);
		a.sin_addr.s_addr = htonl(INADDR_ANY);
	}
	lfd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
	if (lfd < 0)
		return -1;
	setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	if (bind(lfd, (struct sockaddr *)&a, sizeof(a)) || listen(lfd, 8)) {
		syslog(LOG_ERR, "ws: cannot listen on %s:%d: %s", cfg.bind, cfg.port, strerror(errno));
		close(lfd);
		lfd = -1;
		return -1;
	}
	ws_set_write_timeout(WRITE_BUDGET_MS);
#ifdef MOTORS_WS_TLS
	tls_init();
#endif
	syslog(LOG_INFO, "ws: listening on %s:%d/ws", cfg.bind, cfg.port);
	return 0;
}

void mws_stop(void)
{
	int i;

	for (i = 0; i < nslots; i++)
		if (cls[i])
			close_with(i, WS_CLOSE_GOING_AWAY, "daemon stops");
	if (lfd >= 0)
		close(lfd);
	lfd = -1;
#ifdef MOTORS_WS_TLS
	if (tls_ctx) {
		ws_tls_ctx_free(tls_ctx);
		tls_ctx = NULL;
		unlink(WS_TLS_FLAG_FILE);
	}
#endif
}

int mws_pollfds(struct pollfd *p)
{
	int i, n = 0;

	if (lfd < 0)
		return 0;
	p[n].fd = lfd;
	p[n].events = POLLIN;
	p[n++].revents = 0;
	for (i = 0; i < nslots; i++) {
		if (!cls[i])
			continue;
		p[n].fd = cls[i]->io.fd;
		p[n].events = cls[i]->st == C_TLS ? cls[i]->events : POLLIN;
		p[n++].revents = 0;
	}
	return n;
}

void mws_handle(const struct pollfd *p, int n, long now)
{
	int k, i;

	for (k = 1; k < n; k++) {
		if (!p[k].revents)
			continue;
		for (i = 0; i < nslots && !(cls[i] && cls[i]->io.fd == p[k].fd); i++)
			;
		if (i == nslots)
			continue;
		if (p[k].revents & (POLLERR | POLLNVAL)) {
			client_close(i, "socket error");
			continue;
		}
		switch (cls[i]->st) {
		case C_SNIFF:
			sniff(i, now);
			break;
#ifdef MOTORS_WS_TLS
		case C_TLS:
			tls_step(i, now);
			break;
#endif
		case C_HTTP:
			read_http(i, now);
			break;
		case C_OPEN:
			read_frames(i, now);
			break;
		default:
			break;
		}
	}
	if (n > 0 && (p[0].revents & POLLIN))
		accept_one(now);
}

static void push_status(int i, long now, struct motor_status *st, bool *have)
{
	struct wcl *c = cls[i];

	if (!c->push_ms || now - c->last_poll < c->push_ms)
		return;
	if (!*have) {
		status_now(st);
		*have = true;
	}
	c->last_poll = now;
	if (st->pos[AX_PAN] == c->last_x && st->pos[AX_TILT] == c->last_y && st->busy == c->last_moving &&
	    now - c->last_sent < HEARTBEAT_MS)
		return;
	if (send_status(c, "status", st) != WS_OK) {
		client_close(i, "write");
		return;
	}
	c->last_x = st->pos[AX_PAN];
	c->last_y = st->pos[AX_TILT];
	c->last_moving = st->busy;
	c->last_sent = now;
}

void mws_tick(long now)
{
	struct motor_status st;
	bool have = false;
	int i;

	if (lfd < 0)
		return;
	/* the held move: renewed while its client lives, stopped when it does not */
	if (owner >= 0 && held) {
		struct wcl *o = cls[owner];

		if (!o || o->st != C_OPEN) {
			held_stop("gone", NULL);
		} else if (!engine_continuous_on()) {
			mws_drop_owner(); /* ended by the engine (lease, range end) or another command */
		} else if (now - o->ws.last_rx_ms >= DEADMAN_MS) {
			held_stop("silent", o);
		} else if (now - last_renew >= RENEW_MS) {
			engine_continuous(eng, vvel[AX_PAN], vvel[AX_TILT], LEASE_MS, now);
			last_renew = now;
		}
	}
	for (i = 0; i < nslots; i++) {
		struct wcl *c = cls[i];
		int ping_ms;

		if (!c)
			continue;
		if (c->st != C_OPEN) {
			if (now >= c->deadline)
				client_close(i, "handshake timeout");
			continue;
		}
		if (c->backlog || tls_more(c)) {
			if (c->backlog)
				parse_frames(i, now);
			else
				read_frames(i, now);
			if (!cls[i])
				continue;
		}
		push_status(i, now, &st, &have);
		if (!cls[i])
			continue;
		if (now - c->ws.last_rx_ms >= LIVENESS_MS) {
			syslog(LOG_INFO, "ws: %s silent for %ds, closing", c->peer, LIVENESS_MS / 1000);
			close_with(i, WS_CLOSE_GOING_AWAY, "keepalive timeout");
			continue;
		}
		ping_ms = owner == i && held ? DEADMAN_PING_MS : PING_MS;
		if (now - c->last_ping >= ping_ms) {
			if (ws_send_ping(&c->io) != WS_OK) {
				client_close(i, "write");
				continue;
			}
			c->last_ping = now;
		}
	}
}

int mws_timeout(long now)
{
	long t = -1;
	int i;

#define SOONER(at)                                    \
	do {                                          \
		long d_ = (at) - now;                 \
		if (d_ < 0)                           \
			d_ = 0;                       \
		if (t < 0 || d_ < t)                  \
			t = d_;                       \
	} while (0)

	if (lfd < 0)
		return -1;
	if (owner >= 0 && held)
		SOONER(last_renew + RENEW_MS);
	for (i = 0; i < nslots; i++) {
		struct wcl *c = cls[i];

		if (!c)
			continue;
		if (c->st != C_OPEN) {
			SOONER(c->deadline);
			continue;
		}
		if (c->backlog || tls_more(c))
			SOONER(now);
		if (c->push_ms)
			SOONER(c->last_poll + c->push_ms);
		SOONER(c->last_ping + (owner == i && held ? DEADMAN_PING_MS : PING_MS));
		SOONER(c->ws.last_rx_ms + LIVENESS_MS);
	}
#undef SOONER
	return (int)t;
}

#endif /* MOTORS_WS */
