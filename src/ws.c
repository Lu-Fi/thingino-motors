/* RFC 6455 server parts for a poll loop (see ws.h). */
#define _GNU_SOURCE
#include <errno.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "sha1.h"
#include "ws.h"
#include "ws_tls.h"

#define WS_GUID "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

static int write_timeout_ms = 250;

/* only for write deadlines inside ws.c */
static long long mono_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (long long)ts.tv_sec * 1000LL + ts.tv_nsec / 1000000L;
}

void ws_conn_init(ws_conn *c, ws_io *io, long now)
{
	memset(c, 0, sizeof(*c));
	c->io = io;
	c->last_rx_ms = now;
}

void ws_set_write_timeout(int ms)
{
	write_timeout_ms = ms > 0 ? ms : 250;
}

static const char b64tab[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

size_t ws_base64_encode(const unsigned char *in, size_t len, char *out)
{
	size_t i = 0, o = 0;

	while (i + 3 <= len) {
		uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];

		out[o++] = b64tab[(v >> 18) & 0x3F];
		out[o++] = b64tab[(v >> 12) & 0x3F];
		out[o++] = b64tab[(v >> 6) & 0x3F];
		out[o++] = b64tab[v & 0x3F];
		i += 3;
	}
	if (i < len) {
		uint32_t v = (uint32_t)in[i] << 16;
		bool two = len - i == 2;

		if (two)
			v |= (uint32_t)in[i + 1] << 8;
		out[o++] = b64tab[(v >> 18) & 0x3F];
		out[o++] = b64tab[(v >> 12) & 0x3F];
		out[o++] = two ? b64tab[(v >> 6) & 0x3F] : '=';
		out[o++] = '=';
	}
	out[o] = 0;
	return o;
}

/* ---- byte output ---- */

static ssize_t io_write(ws_io *io, const void *buf, size_t n)
{
#ifdef MOTORS_WS_TLS
	if (io->tls)
		return ws_tls_write((ws_tls_conn *)io->tls, buf, n);
#endif
	return send(io->fd, buf, n, MSG_NOSIGNAL);
}

static int write_all(ws_io *io, const void *buf, size_t n)
{
	const unsigned char *p = buf;
	long long deadline = mono_ms() + write_timeout_ms;

	while (n) {
		ssize_t w = io_write(io, p, n);

		if (w < 0 && errno == EINTR)
			continue;
		if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
			/* TLS may need to read before it can write */
			struct pollfd pf = { .fd = io->fd, .events = io->tls ? POLLOUT | POLLIN : POLLOUT };
			long long left = deadline - mono_ms();

			if (left <= 0 || poll(&pf, 1, (int)left) <= 0 || (pf.revents & (POLLERR | POLLNVAL)))
				return WS_EIO;
			continue;
		}
		if (w <= 0)
			return WS_EIO;
		p += w;
		n -= (size_t)w;
	}
	return WS_OK;
}

/* ---- handshake ---- */

static void header_value(const char *p, char *out, size_t cap)
{
	size_t i = 0;

	while (*p == ' ' || *p == '\t')
		p++;
	while (*p && *p != '\r' && *p != '\n' && i + 1 < cap)
		out[i++] = *p++;
	while (i && (out[i - 1] == ' ' || out[i - 1] == '\t'))
		i--;
	out[i] = 0;
}

static bool header_is(const char *line, const char *name)
{
	size_t n = strlen(name);

	return !strncasecmp(line, name, n) && line[n] == ':';
}

bool ws_header(const ws_handshake *hs, const char *name, char *out, size_t cap)
{
	const char *p = strchr(hs->head, '\n');

	if (!cap)
		return false;
	out[0] = 0;
	while (p) {
		p++;
		if (*p == '\r' || *p == '\n' || !*p)
			break;
		if (header_is(p, name)) {
			header_value(p + strlen(name) + 1, out, cap);
			return true;
		}
		p = strchr(p, '\n');
	}
	return false;
}

int ws_handshake_parse(ws_handshake *hs)
{
	const char *buf = hs->head, *sp1, *target, *sp2, *eol, *qm, *p;
	size_t n;

	hs->version = -1;
	sp1 = strchr(buf, ' ');
	if (!sp1 || (size_t)(sp1 - buf) >= sizeof(hs->method))
		return WS_EPROTO;
	memcpy(hs->method, buf, (size_t)(sp1 - buf));
	hs->method[sp1 - buf] = 0;
	target = sp1 + 1;
	sp2 = strchr(target, ' ');
	eol = strpbrk(target, "\r\n");
	if (!sp2 || (eol && sp2 > eol))
		return WS_EPROTO;
	qm = memchr(target, '?', (size_t)(sp2 - target));
	n = (size_t)((qm ? qm : sp2) - target);
	if (n >= sizeof(hs->path))
		n = sizeof(hs->path) - 1;
	memcpy(hs->path, target, n);
	hs->path[n] = 0;
	if (qm) {
		n = (size_t)(sp2 - qm - 1);
		if (n >= sizeof(hs->query))
			n = sizeof(hs->query) - 1;
		memcpy(hs->query, qm + 1, n);
		hs->query[n] = 0;
	}
	for (p = strchr(buf, '\n'); p; p = strchr(p, '\n')) {
		char v[128];

		p++;
		if (*p == '\r' || *p == '\n' || !*p)
			break;
		if (header_is(p, "Host")) {
			header_value(p + 5, hs->host, sizeof(hs->host));
		} else if (header_is(p, "Origin")) {
			hs->has_origin = true;
			header_value(p + 7, hs->origin, sizeof(hs->origin));
		} else if (header_is(p, "Sec-WebSocket-Key")) {
			header_value(p + 18, hs->key, sizeof(hs->key));
		} else if (header_is(p, "Sec-WebSocket-Version")) {
			header_value(p + 22, v, sizeof(v));
			hs->version = (int)strtol(v, NULL, 10);
		} else if (header_is(p, "Upgrade")) {
			header_value(p + 8, v, sizeof(v));
			hs->has_upgrade_websocket = !strcasecmp(v, "websocket");
		} else if (header_is(p, "Connection")) {
			header_value(p + 11, v, sizeof(v));
			hs->has_connection_upgrade = strcasestr(v, "upgrade") != NULL;
		}
	}
	return WS_OK;
}

bool ws_handshake_is_upgrade(const ws_handshake *hs)
{
	return !strcmp(hs->method, "GET") && hs->has_upgrade_websocket && hs->has_connection_upgrade &&
	       hs->key[0] && hs->version == 13;
}

void ws_accept_key(const char *key, char out[29])
{
	unsigned char digest[20];
	sha1_ctx ctx;

	sha1_init(&ctx);
	sha1_update(&ctx, (const unsigned char *)key, strlen(key));
	sha1_update(&ctx, (const unsigned char *)WS_GUID, sizeof(WS_GUID) - 1);
	sha1_final(&ctx, digest);
	ws_base64_encode(digest, sizeof(digest), out);
}

int ws_handshake_accept(ws_io *io, const ws_handshake *hs)
{
	char accept[29], resp[256];
	int n;

	ws_accept_key(hs->key, accept);
	n = snprintf(resp, sizeof(resp),
		     "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
		     "Sec-WebSocket-Accept: %s\r\n\r\n",
		     accept);
	return write_all(io, resp, (size_t)n);
}

int ws_handshake_reject(ws_io *io, int status, const char *status_text, const char *body)
{
	char resp[512];
	int n = snprintf(resp, sizeof(resp),
			 "HTTP/1.1 %d %s\r\nContent-Type: text/plain\r\nContent-Length: %u\r\n"
			 "Connection: close\r\n\r\n%s",
			 status, status_text, (unsigned)strlen(body), body);

	if (n < 0 || (size_t)n >= sizeof(resp))
		return WS_EIO;
	return write_all(io, resp, (size_t)n);
}

static int hexval(int c)
{
	return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

bool ws_query_param(const char *query, const char *name, char *out, size_t cap)
{
	size_t nlen = strlen(name);
	const char *p = query;

	if (!query || !cap)
		return false;
	while (*p) {
		const char *amp = strchr(p, '&');
		size_t seg = amp ? (size_t)(amp - p) : strlen(p);

		if (seg > nlen && !strncmp(p, name, nlen) && p[nlen] == '=') {
			const char *v = p + nlen + 1;
			size_t vlen = seg - nlen - 1, i = 0, o = 0;

			while (i < vlen && o + 1 < cap) {
				int hi, lo;

				if (v[i] == '%' && i + 2 < vlen && (hi = hexval((unsigned char)v[i + 1])) >= 0 &&
				    (lo = hexval((unsigned char)v[i + 2])) >= 0) {
					out[o++] = (char)(hi << 4 | lo);
					i += 3;
					continue;
				}
				out[o++] = v[i] == '+' ? ' ' : v[i];
				i++;
			}
			out[o] = 0;
			return true;
		}
		if (!amp)
			break;
		p = amp + 1;
	}
	return false;
}

/* ---- frames ---- */

int ws_send_frame(ws_io *io, int opcode, const void *payload, size_t len)
{
	unsigned char f[10 + 512];
	size_t h = 2;

	f[0] = (unsigned char)(0x80 | (opcode & 0x0F)); /* FIN, no RSV, not masked */
	if (len < 126) {
		f[1] = (unsigned char)len;
	} else if (len <= 0xFFFF) {
		f[1] = 126;
		f[2] = (unsigned char)(len >> 8);
		f[3] = (unsigned char)len;
		h = 4;
	} else {
		f[1] = 127;
		for (int i = 0; i < 8; i++)
			f[2 + i] = (unsigned char)((uint64_t)len >> (56 - 8 * i));
		h = 10;
	}
	if (len <= sizeof(f) - h) { /* one write keeps header and payload in one segment */
		if (len)
			memcpy(f + h, payload, len);
		return write_all(io, f, h + len);
	}
	if (write_all(io, f, h) != WS_OK)
		return WS_EIO;
	return write_all(io, payload, len);
}

int ws_send_text(ws_io *io, const char *text)
{
	return ws_send_frame(io, WS_OP_TEXT, text, strlen(text));
}

int ws_send_ping(ws_io *io)
{
	return ws_send_frame(io, WS_OP_PING, NULL, 0);
}

int ws_send_close(ws_io *io, int code, const char *reason)
{
	unsigned char b[125];
	size_t rl = reason ? strlen(reason) : 0;

	if (rl > sizeof(b) - 2)
		rl = sizeof(b) - 2;
	b[0] = (unsigned char)(code >> 8);
	b[1] = (unsigned char)code;
	memcpy(b + 2, reason ? reason : "", rl);
	return ws_send_frame(io, WS_OP_CLOSE, b, rl + 2);
}

int ws_frame_feed(ws_conn *c, const unsigned char *buf, size_t len, size_t *used, int *opcode,
		  unsigned char *out, size_t cap, size_t *out_len, long now)
{
	size_t pos = 0;

	*used = 0;
	for (;;) {
		const unsigned char *h = buf + pos;
		size_t avail = len - pos, hlen = 2;
		uint64_t plen;
		bool fin, ctl;
		int op;
		unsigned char *dst, cbuf[125];

		if (avail < 2)
			return WS_AGAIN;
		fin = h[0] & 0x80;
		op = h[0] & 0x0F;
		plen = h[1] & 0x7F;
		if (h[0] & 0x70 || !(h[1] & 0x80))
			return WS_EPROTO; /* RSV bits, or a client frame that is not masked */
		if (plen == 126) {
			if (avail < 4)
				return WS_AGAIN;
			plen = (uint64_t)h[2] << 8 | h[3];
			hlen = 4;
		} else if (plen == 127) {
			if (avail < 10)
				return WS_AGAIN;
			plen = 0;
			for (int i = 0; i < 8; i++)
				plen = plen << 8 | h[2 + i];
			hlen = 10;
		}
		ctl = op & 0x08;
		if (ctl ? op > WS_OP_PONG : op > WS_OP_BIN)
			return WS_EPROTO; /* reserved opcodes */
		if (ctl && (!fin || plen > 125))
			return WS_EPROTO;
		if (plen > WS_MAX_PAYLOAD)
			return WS_ETOOBIG;
		if (avail < hlen + 4 + plen)
			return WS_AGAIN;
		dst = cbuf;
		if (!ctl) {
			size_t base;

			if ((op == WS_OP_CONT) != (c->frag_op != 0))
				return WS_EPROTO; /* continuation of nothing, or a new message mid-way */
			base = op == WS_OP_CONT ? c->frag_len : 0;
			if (base + plen > sizeof(c->frag))
				return WS_ETOOBIG;
			dst = c->frag + base;
		}
		for (uint64_t i = 0; i < plen; i++)
			dst[i] = h[hlen + 4 + i] ^ h[hlen + (i & 3)];
		pos += hlen + 4 + (size_t)plen;
		*used = pos;
		c->last_rx_ms = now;
		if (ctl) {
			if (op == WS_OP_CLOSE)
				return WS_CLOSED;
			if (op == WS_OP_PING && ws_send_frame(c->io, WS_OP_PONG, cbuf, (size_t)plen) != WS_OK)
				return WS_EIO;
			continue;
		}
		if (op != WS_OP_CONT) {
			c->frag_op = op;
			c->frag_len = 0;
		}
		c->frag_len += (size_t)plen;
		if (!fin)
			continue;
		if (c->frag_len >= cap)
			return WS_ETOOBIG;
		memcpy(out, c->frag, c->frag_len);
		out[c->frag_len] = 0;
		*opcode = c->frag_op;
		*out_len = c->frag_len;
		c->frag_op = 0;
		c->frag_len = 0;
		return WS_OK;
	}
}
