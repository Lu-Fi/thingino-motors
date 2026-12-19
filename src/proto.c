#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "proto.h"

static const char *skip(const char *p)
{
	while (*p && isspace((unsigned char)*p))
		p++;
	return p;
}

/* a JSON string body into out, handles the usual escapes */
static const char *parse_string(const char *p, char *out, size_t cap)
{
	size_t n = 0;

	if (*p != '"')
		return NULL;
	p++;
	while (*p && *p != '"') {
		char c = *p++;

		if (c == '\\') {
			c = *p++;
			switch (c) {
			case 'n': c = '\n'; break;
			case 't': c = '\t'; break;
			case 'r': c = '\r'; break;
			case 'b': c = '\b'; break;
			case 'f': c = '\f'; break;
			case 'u': {
				unsigned v = 0;
				int i;

				for (i = 0; i < 4 && isxdigit((unsigned char)*p); i++, p++)
					v = v * 16 + (isdigit((unsigned char)*p) ? *p - '0' : (tolower((unsigned char)*p) - 'a' + 10));
				c = v < 0x80 ? (char)v : '?';
				break;
			}
			case '"': case '\\': case '/': break;
			default: return NULL;
			}
		}
		if (!c)
			return NULL;
		if (n + 1 < cap)
			out[n++] = c;
	}
	if (*p != '"')
		return NULL;
	out[n] = 0;
	return p + 1;
}

int proto_parse(const char *line, struct req *r)
{
	const char *p = skip(line);

	memset(r, 0, sizeof(*r));
	if (*p++ != '{')
		return -1;
	p = skip(p);
	if (*p == '}')
		return 0;
	for (;;) {
		struct kv *k;
		char *end;

		if (r->n >= REQ_MAX_KV)
			return -1;
		k = &r->kv[r->n];
		p = skip(p);
		p = parse_string(p, k->key, sizeof(k->key));
		if (!p)
			return -1;
		p = skip(p);
		if (*p++ != ':')
			return -1;
		p = skip(p);
		if (*p == '"') {
			k->type = KV_STR;
			p = parse_string(p, k->str, sizeof(k->str));
			if (!p)
				return -1;
		} else if (!strncmp(p, "true", 4)) {
			k->type = KV_BOOL, k->num = 1, p += 4;
		} else if (!strncmp(p, "false", 5)) {
			k->type = KV_BOOL, k->num = 0, p += 5;
		} else if (!strncmp(p, "null", 4)) {
			p += 4;
			k->type = KV_STR; /* a null is an absent value */
			k->str[0] = 0;
			r->n--;
		} else {
			k->type = KV_NUM;
			k->num = strtod(p, &end);
			if (end == p)
				return -1;
			p = end;
		}
		r->n++;
		p = skip(p);
		if (*p == ',') {
			p++;
			continue;
		}
		if (*p == '}')
			return *skip(p + 1) ? -1 : 0;
		return -1;
	}
}

const struct kv *req_find(const struct req *r, const char *key)
{
	int i;

	for (i = 0; i < r->n; i++)
		if (!strcmp(r->kv[i].key, key))
			return &r->kv[i];
	return NULL;
}

bool req_num(const struct req *r, const char *key, double *out)
{
	const struct kv *k = req_find(r, key);

	if (!k || k->type == KV_STR)
		return false;
	*out = k->num;
	return true;
}

bool req_int(const struct req *r, const char *key, int *out)
{
	double d;

	if (!req_num(r, key, &d))
		return false;
	*out = (int)(d < 0 ? d - 0.5 : d + 0.5);
	return true;
}

const char *req_str(const struct req *r, const char *key)
{
	const struct kv *k = req_find(r, key);

	return k && k->type == KV_STR ? k->str : NULL;
}

bool req_bool(const struct req *r, const char *key, bool dflt)
{
	const struct kv *k = req_find(r, key);

	return k && k->type != KV_STR ? k->num != 0 : dflt;
}

void sb_init(struct sb *b, char *buf, size_t cap)
{
	b->buf = buf;
	b->cap = cap;
	b->len = 0;
	b->over = false;
	if (cap)
		buf[0] = 0;
}

void sb_printf(struct sb *b, const char *fmt, ...)
{
	va_list ap;
	int n;

	if (b->len + 1 >= b->cap) {
		b->over = true;
		return;
	}
	va_start(ap, fmt);
	n = vsnprintf(b->buf + b->len, b->cap - b->len, fmt, ap);
	va_end(ap);
	if (n > 0 && (size_t)n >= b->cap - b->len)
		b->over = true;
	if (n > 0)
		b->len += (size_t)n < b->cap - b->len ? (size_t)n : b->cap - b->len - 1;
}

void sb_str(struct sb *b, const char *s)
{
	sb_printf(b, "\"");
	for (; *s; s++) {
		unsigned char c = (unsigned char)*s;

		if (c == '"' || c == '\\')
			sb_printf(b, "\\%c", c);
		else if (c < 0x20)
			sb_printf(b, "\\u%04x", c);
		else
			sb_printf(b, "%c", c);
	}
	sb_printf(b, "\"");
}
