/*
 * RFC 6455 server parts for a poll loop: handshake parsing and replies,
 * frame parsing from a byte buffer, frame output. No policy (origin,
 * token, commands); that is in motors_ws.c.
 */
#ifndef WS_H
#define WS_H

#include <stdbool.h>
#include <stddef.h>

/* Every command is a short JSON object; the receive buffers are fixed,
 * never sized by a length the peer declares. */
#define WS_MAX_PAYLOAD 2048
#define WS_MAX_HANDSHAKE 3072 /* request head */

#define WS_OP_CONT 0x0
#define WS_OP_TEXT 0x1
#define WS_OP_BIN 0x2
#define WS_OP_CLOSE 0x8
#define WS_OP_PING 0x9
#define WS_OP_PONG 0xA

#define WS_CLOSE_NORMAL 1000
#define WS_CLOSE_GOING_AWAY 1001
#define WS_CLOSE_PROTOCOL 1002
#define WS_CLOSE_UNSUPPORTED 1003
#define WS_CLOSE_POLICY 1008
#define WS_CLOSE_TOO_BIG 1009

/* return codes; negative ones end the connection */
#define WS_OK 0
#define WS_AGAIN 1	/* no complete message yet */
#define WS_CLOSED (-1)	/* peer sent CLOSE */
#define WS_EPROTO (-2)	/* framing violation: close 1002 */
#define WS_ETOOBIG (-3) /* over WS_MAX_PAYLOAD: close 1009 */
#define WS_EIO (-4)	/* write failed or timed out */

/* A socket, optionally wrapped in a TLS session (ws_tls.c). */
typedef struct {
	int fd;
	void *tls; /* ws_tls_conn *, NULL for plain ws:// */
} ws_io;

typedef struct {
	char method[8];
	char path[64];	 /* request target without the query */
	char query[256]; /* after '?', or "" */
	char host[128];
	char origin[192];
	char key[64]; /* Sec-WebSocket-Key */
	int version;
	bool has_upgrade_websocket;
	bool has_connection_upgrade;
	bool has_origin; /* "Origin:" present, even if empty */
	char head[WS_MAX_HANDSHAKE + 1];
	size_t head_len;
} ws_handshake;

typedef struct {
	ws_io *io;
	unsigned char frag[WS_MAX_PAYLOAD]; /* fragmented message so far */
	size_t frag_len;
	int frag_op;	      /* 0 = no message in progress */
	long last_rx_ms; /* any complete frame, in the caller's clock */
} ws_conn;

/* now: the caller's millisecond clock; ws.c keeps no time of its own for it */
void ws_conn_init(ws_conn *c, ws_io *io, long now);

/* Parse the request head in hs->head / hs->head_len (NUL-terminated). */
int ws_handshake_parse(ws_handshake *hs);
/* GET with Upgrade: websocket, Connection: upgrade, a key, version 13 */
bool ws_handshake_is_upgrade(const ws_handshake *hs);
/* any header by name (no colon), case-insensitive */
bool ws_header(const ws_handshake *hs, const char *name, char *out, size_t cap);
/* a query parameter, URL-decoded */
bool ws_query_param(const char *query, const char *name, char *out, size_t cap);
void ws_accept_key(const char *key, char out[29]);
int ws_handshake_accept(ws_io *io, const ws_handshake *hs);
/* plain HTTP refusal; nothing from the request is echoed */
int ws_handshake_reject(ws_io *io, int status, const char *status_text, const char *body);

/*
 * Consume complete frames from buf. PING is answered, PONG dropped, CLOSE
 * returns WS_CLOSED; other opcodes are a protocol error. WS_OK hands back
 * one data message (NUL-terminated) in
 * out; WS_AGAIN means no complete message yet. *used is set either way.
 */
int ws_frame_feed(ws_conn *c, const unsigned char *buf, size_t len, size_t *used, int *opcode,
		  unsigned char *out, size_t cap, size_t *out_len, long now);

/* Unmasked server frames. A write that cannot finish within the budget
 * fails with WS_EIO: a peer that does not read must not stall the loop. */
void ws_set_write_timeout(int ms);
int ws_send_frame(ws_io *io, int opcode, const void *payload, size_t len);
int ws_send_text(ws_io *io, const char *text);
int ws_send_ping(ws_io *io);
int ws_send_close(ws_io *io, int code, const char *reason);

size_t ws_base64_encode(const unsigned char *in, size_t len, char *out);

#endif
