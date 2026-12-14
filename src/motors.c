/* motors: command line client of motors-daemon */
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "motors.h"
#include "proto.h"

#define EXIT_NODAEMON 3

static const char *sock_path = MOTORS_SOCK_DEFAULT;
static bool opt_json, opt_wait;
static int opt_lease = 0, opt_timeout = 120;
static int opt_hflip = -1, opt_vflip = -1;

static void usage(FILE *f)
{
	fputs("usage: motors <command> [args]\n"
	      "  status [--json]              position, busy, range, backend\n"
	      "  position                     x,y\n"
	      "  busy                         1 while moving, else 0\n"
	      "  goto <x|-> <y|->             absolute, in steps ('-' keeps the axis)\n"
	      "  move <dx> <dy>               relative, in steps\n"
	      "  pan <dx> | tilt <dy>         one axis, relative\n"
	      "  continuous <dx> <dy> [--lease ms]  keep moving until stop or the lease ends\n"
	      "  stop\n"
	      "  home                         go to the home position (preset 0)\n"
	      "  calibrate                    drive into the end stop, then home\n"
	      "  speed <steps/s> [pan|tilt]\n"
	      "  preset list [--json] | goto <n> | save <n|-1> [name [x y]] | delete <n> | order <n,n,...>\n"
	      "  ircut day|night\n"
	      "  reload                       re-read thingino.json\n"
	      "  view [--hflip 0|1] [--vflip 0|1]  the picture's mirroring (screen-relative moves follow it)\n"
	      "  watch [--json]               stream status lines\n"
	      "  --version\n"
	      "options: --wait (block until idle) --timeout <s>\n", f);
}

static int dial(void)
{
	struct sockaddr_un a;
	int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);

	if (fd < 0)
		return -1;
	memset(&a, 0, sizeof(a));
	a.sun_family = AF_UNIX;
	snprintf(a.sun_path, sizeof(a.sun_path), "%s", sock_path);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a))) {
		close(fd);
		return -1;
	}
	return fd;
}

/* one request line out, one response line in */
static int rpc(const char *req, char *resp, size_t cap)
{
	int fd = dial();
	size_t n = 0;

	if (fd < 0) {
		fprintf(stderr, "motors: daemon not running (%s: %s)\n", sock_path, strerror(errno));
		return -EXIT_NODAEMON;
	}
	if (write(fd, req, strlen(req)) < 0 || write(fd, "\n", 1) < 0) {
		close(fd);
		return -1;
	}
	while (n + 1 < cap) {
		struct pollfd p = { .fd = fd, .events = POLLIN };
		ssize_t r;

		if (poll(&p, 1, 30000) <= 0)
			break;
		r = read(fd, resp + n, cap - n - 1);
		if (r <= 0)
			break;
		n += (size_t)r;
		if (memchr(resp, '\n', n))
			break;
	}
	close(fd);
	resp[n] = 0;
	return n ? 0 : -1;
}

static const char *field(const char *json, const char *key)
{
	char pat[40];

	snprintf(pat, sizeof(pat), "\"%s\":", key);
	json = strstr(json, pat);
	return json ? json + strlen(pat) : NULL;
}

static bool field_int(const char *json, const char *key, int *out)
{
	const char *p = field(json, key);

	if (!p)
		return false;
	*out = atoi(p);
	return true;
}

static bool field_true(const char *json, const char *key)
{
	const char *p = field(json, key);

	return p && !strncmp(p, "true", 4);
}

static bool field_str(const char *json, const char *key, char *out, size_t cap)
{
	const char *p = field(json, key);
	size_t n = 0;

	if (!p || *p != '"')
		return false;
	for (p++; *p && *p != '"' && n + 1 < cap; p++)
		out[n++] = *p;
	out[n] = 0;
	return true;
}

static int check(const char *resp)
{
	char msg[128];

	if (field_str(resp, "status", msg, sizeof(msg)) && !strcmp(msg, "ok"))
		return 0;
	if (field_str(resp, "error", msg, sizeof(msg)))
		fprintf(stderr, "motors: %s\n", msg);
	else
		fprintf(stderr, "motors: bad response\n");
	return 1;
}

static int call(const char *req, char *resp, size_t cap)
{
	int r = rpc(req, resp, cap);

	if (r)
		return r == -EXIT_NODAEMON ? EXIT_NODAEMON : 1;
	return check(resp);
}

static int wait_idle(void)
{
	time_t end = time(NULL) + opt_timeout;
	char resp[1024];

	usleep(60 * 1000); /* the daemon notices a started move on its next tick */
	while (time(NULL) < end) {
		int rc = call("{\"cmd\":\"status\"}", resp, sizeof(resp));

		if (rc)
			return rc;
		if (!field_true(resp, "busy"))
			return 0;
		usleep(100 * 1000);
	}
	fprintf(stderr, "motors: still busy after %d s\n", opt_timeout);
	return 1;
}

static bool num(const char *s, double *out)
{
	char *end;

	*out = strtod(s, &end);
	return end != s && !*end;
}

static int do_status(void)
{
	char r[1024];
	int rc = call("{\"cmd\":\"status\"}", r, sizeof(r)), x, y, sp, st, tt, sa, sb2;
	char be[24], ver[16];

	if (rc)
		return rc;
	if (opt_json) {
		fputs(r, stdout);
		return 0;
	}
	field_int(r, "x", &x);
	field_int(r, "y", &y);
	field_int(r, "steps_pan", &sp);
	field_int(r, "steps_tilt", &st);
	field_int(r, "speed_pan", &tt);
	field_int(r, "speed_tilt", &sa);
	sb2 = 0;
	be[0] = ver[0] = 0;
	field_str(r, "backend", be, sizeof(be));
	field_str(r, "version", ver, sizeof(ver));
	printf("backend:  %s (motors %s)\n", be, ver);
	printf("position: %d,%d\n", x, y);
	printf("range:    %d,%d steps\n", sp, st);
	printf("speed:    %d,%d steps/s\n", tt, sa);
	printf("state:    %s%s\n", field_true(r, "busy") ? "busy" : "idle",
	       field_true(r, "calibrating") ? " (calibrating)" : "");
	(void)sb2;
	return 0;
}

static int do_position(bool busy)
{
	char r[1024];
	int rc = call("{\"cmd\":\"status\"}", r, sizeof(r)), x = 0, y = 0;

	if (rc)
		return rc;
	if (busy) {
		puts(field_true(r, "busy") ? "1" : "0");
	} else {
		field_int(r, "x", &x);
		field_int(r, "y", &y);
		printf("%d,%d\n", x, y);
	}
	return 0;
}

static int do_watch(void)
{
	int fd = dial();
	char buf[2048];
	size_t n = 0;

	if (fd < 0) {
		fprintf(stderr, "motors: daemon not running (%s)\n", sock_path);
		return EXIT_NODAEMON;
	}
	if (write(fd, "{\"cmd\":\"watch\"}\n", 16) != 16)
		return 1;
	setvbuf(stdout, NULL, _IOLBF, 0);
	for (;;) {
		ssize_t r = read(fd, buf + n, sizeof(buf) - n - 1);
		char *nl;

		if (r <= 0)
			return 1;
		n += (size_t)r;
		buf[n] = 0;
		while ((nl = memchr(buf, '\n', n))) {
			size_t used = (size_t)(nl - buf) + 1;

			*nl = 0;
			if (opt_json) {
				puts(buf);
			} else {
				int x = 0, y = 0;

				field_int(buf, "x", &x);
				field_int(buf, "y", &y);
				printf("%d,%d %s\n", x, y, field_true(buf, "busy") ? "busy" : "idle");
			}
			memmove(buf, buf + used, n - used);
			n -= used;
		}
		if (n >= sizeof(buf) - 1)
			n = 0;
	}
}

/* walk the {...} objects of a preset list response */
static int do_preset_list(void)
{
	char r[4096];
	const char *p;
	int rc = call("{\"cmd\":\"preset\",\"op\":\"list\"}", r, sizeof(r));

	if (rc)
		return rc;
	if (opt_json) {
		fputs(r, stdout);
		return 0;
	}
	p = strstr(r, "[");
	while (p && (p = strchr(p, '{'))) {
		const char *q = p;
		bool instr = false;
		char obj[REQ_LINE_MAX];
		struct req rq;
		size_t len;

		for (; *q; q++) {
			if (*q == '\\' && instr && q[1]) {
				q++;
				continue;
			}
			if (*q == '"')
				instr = !instr;
			if (!instr && *q == '}')
				break;
		}
		if (!*q)
			break;
		len = (size_t)(q - p) + 1;
		if (len >= sizeof(obj))
			break;
		memcpy(obj, p, len);
		obj[len] = 0;
		if (!proto_parse(obj, &rq)) {
			int id = 0, x = 0, y = 0;
			const char *d = req_str(&rq, "description");

			req_int(&rq, "id", &id);
			req_int(&rq, "x", &x);
			req_int(&rq, "y", &y);
			/* one per line, description last: it may hold commas */
			printf("%d,%d,%d,%s\n", id, x, y, d ? d : "");
		}
		p = q + 1;
	}
	return 0;
}

static void jstr_arg(char *dst, size_t cap, const char *s)
{
	struct sb b;

	sb_init(&b, dst, cap);
	sb_str(&b, s);
}

static int do_preset(int argc, char **argv)
{
	char req[REQ_LINE_MAX], resp[1024], q[300];
	double id, x, y;

	if (argc < 1)
		return usage(stderr), 2;
	if (!strcmp(argv[0], "list"))
		return do_preset_list();
	if (!strcmp(argv[0], "order") && argc == 2) {
		jstr_arg(q, sizeof(q), argv[1]);
		snprintf(req, sizeof(req), "{\"cmd\":\"preset\",\"op\":\"order\",\"order\":%s}", q);
		return call(req, resp, sizeof(resp));
	}
	if (argc < 2 || !num(argv[1], &id))
		return usage(stderr), 2;
	if (!strcmp(argv[0], "goto") || !strcmp(argv[0], "delete")) {
		int rc;

		snprintf(req, sizeof(req), "{\"cmd\":\"preset\",\"op\":\"%s\",\"id\":%d}", argv[0], (int)id);
		rc = call(req, resp, sizeof(resp));
		return rc ? rc : opt_wait && argv[0][0] == 'g' ? wait_idle() : 0;
	}
	if (!strcmp(argv[0], "save")) {
		char name[220] = "", pos[64] = "";
		int rc;

		if (argc >= 3)
			jstr_arg(name, sizeof(name), argv[2]);
		if (argc >= 5) {
			if (!num(argv[3], &x) || !num(argv[4], &y))
				return usage(stderr), 2;
			snprintf(pos, sizeof(pos), ",\"x\":%d,\"y\":%d", (int)x, (int)y);
		}
		snprintf(req, sizeof(req), "{\"cmd\":\"preset\",\"op\":\"save\",\"id\":%d%s%s%s%s}", (int)id,
			 name[0] ? ",\"description\":" : "", name, pos, "");
		rc = call(req, resp, sizeof(resp));
		if (!rc) {
			int rid = (int)id;

			field_int(resp, "id", &rid);
			printf("Preset %d %s.\n", rid, strstr(resp, "\"updated\":true") ? "updated" : "added");
		}
		return rc;
	}
	return usage(stderr), 2;
}

int main(int argc, char **argv)
{
	char req[256], resp[1024], *pos[8];
	int npos = 0, i, rc;
	double a, b;
	const char *cmd, *e;

	if ((e = getenv("MOTORS_SOCK")))
		sock_path = e;
	for (i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--json"))
			opt_json = true;
		else if (!strcmp(argv[i], "--wait"))
			opt_wait = true;
		else if (!strcmp(argv[i], "--lease") && i + 1 < argc)
			opt_lease = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--hflip") && i + 1 < argc)
			opt_hflip = atoi(argv[++i]) != 0;
		else if (!strcmp(argv[i], "--vflip") && i + 1 < argc)
			opt_vflip = atoi(argv[++i]) != 0;
		else if (!strcmp(argv[i], "--timeout") && i + 1 < argc)
			opt_timeout = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--version") || !strcmp(argv[i], "version")) {
			printf("motors %s\n", MOTORS_VERSION);
			return 0;
		} else if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) {
			usage(stdout);
			return 0;
		} else if (npos < 8)
			pos[npos++] = argv[i];
	}
	if (npos < 1)
		return usage(stderr), 2;
	cmd = pos[0];

	if (!strcmp(cmd, "status"))
		return do_status();
	if (!strcmp(cmd, "position"))
		return do_position(false);
	if (!strcmp(cmd, "busy"))
		return do_position(true);
	if (!strcmp(cmd, "watch"))
		return do_watch();
	if (!strcmp(cmd, "preset"))
		return do_preset(npos - 1, pos + 1);

	if (!strcmp(cmd, "goto") && npos == 3) {
		char xs[48] = "", ys[48] = "";
		bool hx = strcmp(pos[1], "-"), hy = strcmp(pos[2], "-");

		if ((hx && !num(pos[1], &a)) || (hy && !num(pos[2], &b)))
			return usage(stderr), 2;
		if (hx)
			snprintf(xs, sizeof(xs), ",\"x\":%d", (int)(a < 0 ? a - .5 : a + .5));
		if (hy)
			snprintf(ys, sizeof(ys), ",\"y\":%d", (int)(b < 0 ? b - .5 : b + .5));
		snprintf(req, sizeof(req), "{\"cmd\":\"goto\"%s%s}", xs, ys);
	} else if ((!strcmp(cmd, "move") && npos == 3) || (!strcmp(cmd, "pan") && npos == 2) ||
		   (!strcmp(cmd, "tilt") && npos == 2)) {
		bool tilt = !strcmp(cmd, "tilt"), both = !strcmp(cmd, "move");

		if (!num(pos[1], &a) || (both && !num(pos[2], &b)))
			return usage(stderr), 2;
		if (!both && tilt)
			b = a, a = 0;
		else if (!both)
			b = 0;
		snprintf(req, sizeof(req), "{\"cmd\":\"move\",\"x\":%d,\"y\":%d}",
			 (int)(a < 0 ? a - .5 : a + .5), (int)(b < 0 ? b - .5 : b + .5));
	} else if (!strcmp(cmd, "continuous") && npos == 3) {
		if (!num(pos[1], &a) || !num(pos[2], &b))
			return usage(stderr), 2;
		snprintf(req, sizeof(req), "{\"cmd\":\"continuous\",\"x\":%g,\"y\":%g,\"lease_ms\":%d}", a, b,
			 opt_lease > 0 ? opt_lease : 500);
	} else if (!strcmp(cmd, "stop") || !strcmp(cmd, "home") || !strcmp(cmd, "calibrate") ||
		   !strcmp(cmd, "reload")) {
		snprintf(req, sizeof(req), "{\"cmd\":\"%s\"}", cmd);
	} else if (!strcmp(cmd, "speed") && (npos == 2 || npos == 3)) {
		const char *ax = npos == 3 ? pos[2] : "both";

		if (!num(pos[1], &a) || (strcmp(ax, "pan") && strcmp(ax, "tilt") && strcmp(ax, "both")))
			return usage(stderr), 2;
		snprintf(req, sizeof(req), "{\"cmd\":\"speed\",\"speed\":%d,\"axis\":\"%s\"}", (int)a, ax);
	} else if (!strcmp(cmd, "view") && npos == 1) {
		char h[24] = "", v[24] = "";

		if (opt_hflip >= 0)
			snprintf(h, sizeof(h), ",\"hflip\":%d", opt_hflip);
		if (opt_vflip >= 0)
			snprintf(v, sizeof(v), ",\"vflip\":%d", opt_vflip);
		snprintf(req, sizeof(req), "{\"cmd\":\"view\"%s%s}", h, v);
		rc = call(req, resp, sizeof(resp));
		if (!rc)
			printf("hflip=%d vflip=%d\n", field_true(resp, "hflip"), field_true(resp, "vflip"));
		return rc;
	} else if (!strcmp(cmd, "ircut") && npos == 2 &&
		   (!strcmp(pos[1], "day") || !strcmp(pos[1], "night"))) {
		snprintf(req, sizeof(req), "{\"cmd\":\"ircut\",\"state\":\"%s\"}", pos[1]);
	} else {
		return usage(stderr), 2;
	}

	rc = call(req, resp, sizeof(resp));
	if (!rc && opt_wait && (!strcmp(cmd, "goto") || !strcmp(cmd, "move") || !strcmp(cmd, "pan") ||
				!strcmp(cmd, "tilt") || !strcmp(cmd, "home") || !strcmp(cmd, "calibrate")))
		rc = wait_idle();
	if (!rc && !strcmp(cmd, "reload") && opt_json)
		fputs(resp, stdout);
	return rc;
}
