/*
 * Wire protocol: one JSON object per line on the Unix socket, request and
 * response. Requests are flat objects (strings, numbers, booleans), parsed
 * here without allocation.
 */
#ifndef PROTO_H
#define PROTO_H

#include <stdbool.h>
#include <stddef.h>

#define REQ_MAX_KV 12
#define REQ_STR_MAX 128
#define REQ_LINE_MAX 1024

struct kv {
	char key[24];
	enum { KV_NUM, KV_STR, KV_BOOL } type;
	double num;
	char str[REQ_STR_MAX];
};

struct req {
	int n;
	struct kv kv[REQ_MAX_KV];
};

/* 0 on success, -1 on malformed input */
int proto_parse(const char *line, struct req *r);
const struct kv *req_find(const struct req *r, const char *key);
bool req_num(const struct req *r, const char *key, double *out);
bool req_int(const struct req *r, const char *key, int *out);
const char *req_str(const struct req *r, const char *key);
bool req_bool(const struct req *r, const char *key, bool dflt);

/* append helpers for responses: always NUL terminated, never overflow */
struct sb {
	char *buf;
	size_t len, cap;
	bool over; /* something did not fit: the text is cut */
};
void sb_init(struct sb *b, char *buf, size_t cap);
void sb_printf(struct sb *b, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void sb_str(struct sb *b, const char *s); /* quoted and escaped */

#endif
