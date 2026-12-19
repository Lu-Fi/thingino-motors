/* ws_frame_feed(): the non-blocking frame parser of the WS=1 build */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "ws.h"

static int fails;
#define CHECK(c)                                                       \
	do {                                                           \
		if (!(c)) {                                            \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
			fails++;                                       \
		}                                                      \
	} while (0)

/* a masked client frame */
static size_t mkframe(unsigned char *b, int fin, int op, const char *pl, size_t n, int masked)
{
	size_t h = 2, i;
	unsigned char m[4] = { 0x11, 0x22, 0x33, 0x44 };

	b[0] = (unsigned char)((fin ? 0x80 : 0) | op);
	if (n < 126) {
		b[1] = (unsigned char)n;
	} else {
		b[1] = 126;
		b[2] = (unsigned char)(n >> 8);
		b[3] = (unsigned char)n;
		h = 4;
	}
	if (!masked) {
		memcpy(b + h, pl, n);
		return h + n;
	}
	b[1] |= 0x80;
	memcpy(b + h, m, 4);
	for (i = 0; i < n; i++)
		b[h + 4 + i] = (unsigned char)pl[i] ^ m[i & 3];
	return h + 4 + n;
}

int main(void)
{
	unsigned char buf[8192], out[WS_MAX_PAYLOAD + 1], big[3000];
	ws_io io;
	ws_conn c;
	size_t n, used, len, k, got = 0;
	int op, rc, sv[2];
	char pong[16];

	socketpair(AF_UNIX, SOCK_STREAM, 0, sv);
	io.fd = sv[0];
	io.tls = NULL;
	ws_conn_init(&c, &io, 0);

	/* byte by byte: no message until the last byte */
	n = mkframe(buf, 1, WS_OP_TEXT, "{\"cmd\":\"ping\"}", 14, 1);
	for (k = 1; k < n; k++) {
		rc = ws_frame_feed(&c, buf, k, &used, &op, out, sizeof(out), &len, 0);
		CHECK(rc == WS_AGAIN && used == 0);
	}
	rc = ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 1234);
	CHECK(c.last_rx_ms == 1234);
	CHECK(rc == WS_OK && used == n && op == WS_OP_TEXT && len == 14 && !strcmp((char *)out, "{\"cmd\":\"ping\"}"));

	/* a ping in front is answered, then a fragmented text message */
	n = mkframe(buf, 1, WS_OP_PING, "hi", 2, 1);
	n += mkframe(buf + n, 0, WS_OP_TEXT, "ab", 2, 1);
	n += mkframe(buf + n, 1, WS_OP_CONT, "cd", 2, 1);
	rc = ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 0);
	CHECK(rc == WS_OK && used == n && !strcmp((char *)out, "abcd"));
	got = (size_t)read(sv[1], pong, sizeof(pong));
	CHECK(got == 4 && (unsigned char)pong[0] == 0x8A && pong[2] == 'h');

	/* two messages in one read come out one at a time */
	n = mkframe(buf, 1, WS_OP_TEXT, "one", 3, 1);
	k = n;
	n += mkframe(buf + n, 1, WS_OP_TEXT, "two", 3, 1);
	rc = ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 0);
	CHECK(rc == WS_OK && used == k && !strcmp((char *)out, "one"));
	rc = ws_frame_feed(&c, buf + used, n - used, &used, &op, out, sizeof(out), &len, 0);
	CHECK(rc == WS_OK && !strcmp((char *)out, "two"));

	/* refusals */
	n = mkframe(buf, 1, WS_OP_TEXT, "x", 1, 0);
	CHECK(ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 0) == WS_EPROTO);
	memset(big, 'a', sizeof(big));
	n = mkframe(buf, 1, WS_OP_TEXT, (char *)big, sizeof(big), 1);
	CHECK(ws_frame_feed(&c, buf, 4, &used, &op, out, sizeof(out), &len, 0) == WS_ETOOBIG);
	n = mkframe(buf, 1, WS_OP_CONT, "x", 1, 1);
	CHECK(ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 0) == WS_EPROTO);
	n = mkframe(buf, 1, 0xB, "", 0, 1);
	CHECK(ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 0) == WS_EPROTO);
	n = mkframe(buf, 1, 0x3, "x", 1, 1);
	CHECK(ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 0) == WS_EPROTO);
	n = mkframe(buf, 1, WS_OP_CLOSE, "", 0, 1);
	CHECK(ws_frame_feed(&c, buf, n, &used, &op, out, sizeof(out), &len, 0) == WS_CLOSED);

	/* handshake head parse */
	{
		ws_handshake *hs = calloc(1, sizeof(*hs));
		const char *req = "GET /ws?token=a%20b HTTP/1.1\r\nHost: cam:8089\r\nUpgrade: websocket\r\n"
				  "Connection: keep-alive, Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
				  "Sec-WebSocket-Version: 13\r\nOrigin: http://cam\r\n\r\n";
		char tok[16];

		hs->head_len = strlen(req);
		memcpy(hs->head, req, hs->head_len + 1);
		CHECK(ws_handshake_parse(hs) == WS_OK && ws_handshake_is_upgrade(hs));
		CHECK(!strcmp(hs->path, "/ws") && hs->has_origin && !strcmp(hs->host, "cam:8089"));
		CHECK(ws_query_param(hs->query, "token", tok, sizeof(tok)) && !strcmp(tok, "a b"));
		free(hs);
	}
	close(sv[0]);
	close(sv[1]);
	printf(fails ? "ws: %d FAILED\n" : "ws: all passed\n", fails);
	return fails != 0;
}
