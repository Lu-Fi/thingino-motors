/*
 * mbedTLS server sessions for the WebSocket listener (wss://), driven by the
 * daemon's poll loop. Only built with MOTORS_WS_TLS.
 */
#ifndef WS_TLS_H
#define WS_TLS_H

#include <stddef.h>
#include <sys/types.h>

typedef struct ws_tls_ctx ws_tls_ctx;
typedef struct ws_tls_conn ws_tls_conn;

/* Certificate + key; NULL on any failure (the caller serves plain ws://). */
ws_tls_ctx *ws_tls_ctx_new(const char *cert_file, const char *key_file);
void ws_tls_ctx_free(ws_tls_ctx *ctx);

/* A session on an accepted socket, which is set non-blocking. */
ws_tls_conn *ws_tls_begin(ws_tls_ctx *ctx, int fd);
/* Advance the handshake: 0 done, 1 wait for *events on the fd, -1 failed. */
int ws_tls_step(ws_tls_conn *c, short *events);
/* Free a session whose handshake did not finish. */
void ws_tls_abort(ws_tls_conn *c);

/* POSIX-style: >0 bytes, 0 = peer closed (read), -1 with errno (EAGAIN when
 * TLS needs more bytes in either direction). */
ssize_t ws_tls_read(ws_tls_conn *c, void *buf, size_t n);
ssize_t ws_tls_write(ws_tls_conn *c, const void *buf, size_t n);
/* decrypted bytes mbedTLS already holds (poll() does not see them) */
int ws_tls_pending(const ws_tls_conn *c);
/* close_notify and free; the caller closes the fd */
void ws_tls_close(ws_tls_conn *c);

#endif
