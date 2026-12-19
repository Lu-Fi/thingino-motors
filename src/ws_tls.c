/* mbedTLS server sessions for the poll loop (see ws_tls.h). */
#ifdef MOTORS_WS_TLS
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>
#include <time.h>

#include <mbedtls/ctr_drbg.h>
#include <mbedtls/entropy.h>
#include <mbedtls/net_sockets.h>
#include <mbedtls/pk.h>
#include <mbedtls/ssl.h>
#include <mbedtls/version.h>
#include <mbedtls/x509_crt.h>

#include "ws_tls.h"

struct ws_tls_ctx {
	mbedtls_ssl_config conf;
	mbedtls_x509_crt cert;
	mbedtls_pk_context key;
	mbedtls_entropy_context entropy;
	mbedtls_ctr_drbg_context drbg;
};

struct ws_tls_conn {
	mbedtls_ssl_context ssl;
	mbedtls_net_context net;
};

ws_tls_ctx *ws_tls_ctx_new(const char *cert_file, const char *key_file)
{
	ws_tls_ctx *c = calloc(1, sizeof(*c));
	const char *pers = "motors-ws-tls";

	if (!c)
		return NULL;
	mbedtls_ssl_config_init(&c->conf);
	mbedtls_x509_crt_init(&c->cert);
	mbedtls_pk_init(&c->key);
	mbedtls_entropy_init(&c->entropy);
	mbedtls_ctr_drbg_init(&c->drbg);
	if (mbedtls_ctr_drbg_seed(&c->drbg, mbedtls_entropy_func, &c->entropy, (const unsigned char *)pers,
				  strlen(pers))) {
		syslog(LOG_ERR, "ws: TLS entropy seed failed");
		goto fail;
	}
	if (mbedtls_x509_crt_parse_file(&c->cert, cert_file)) {
		syslog(LOG_ERR, "ws: cannot parse TLS certificate %s", cert_file);
		goto fail;
	}
#if MBEDTLS_VERSION_MAJOR >= 3
	if (mbedtls_pk_parse_keyfile(&c->key, key_file, NULL, mbedtls_ctr_drbg_random, &c->drbg))
#else
	if (mbedtls_pk_parse_keyfile(&c->key, key_file, NULL))
#endif
	{
		syslog(LOG_ERR, "ws: cannot parse TLS key %s", key_file);
		goto fail;
	}
	if (mbedtls_ssl_config_defaults(&c->conf, MBEDTLS_SSL_IS_SERVER, MBEDTLS_SSL_TRANSPORT_STREAM,
					MBEDTLS_SSL_PRESET_DEFAULT)) {
		syslog(LOG_ERR, "ws: TLS config defaults failed");
		goto fail;
	}
#if MBEDTLS_VERSION_MAJOR < 3
	mbedtls_ssl_conf_min_version(&c->conf, MBEDTLS_SSL_MAJOR_VERSION_3, MBEDTLS_SSL_MINOR_VERSION_3);
#endif
	mbedtls_ssl_conf_rng(&c->conf, mbedtls_ctr_drbg_random, &c->drbg);
	if (mbedtls_ssl_conf_own_cert(&c->conf, &c->cert, &c->key)) {
		syslog(LOG_ERR, "ws: TLS certificate and key do not match");
		goto fail;
	}
	return c;
fail:
	ws_tls_ctx_free(c);
	return NULL;
}

void ws_tls_ctx_free(ws_tls_ctx *c)
{
	if (!c)
		return;
	mbedtls_ssl_config_free(&c->conf);
	mbedtls_x509_crt_free(&c->cert);
	mbedtls_pk_free(&c->key);
	mbedtls_ctr_drbg_free(&c->drbg);
	mbedtls_entropy_free(&c->entropy);
	free(c);
}

ws_tls_conn *ws_tls_begin(ws_tls_ctx *ctx, int fd)
{
	ws_tls_conn *c;
	int fl = fcntl(fd, F_GETFL, 0);

	if (!ctx || fl < 0 || fcntl(fd, F_SETFL, fl | O_NONBLOCK))
		return NULL;
	c = calloc(1, sizeof(*c));
	if (!c)
		return NULL;
	mbedtls_ssl_init(&c->ssl);
	mbedtls_net_init(&c->net);
	c->net.fd = fd;
	if (mbedtls_ssl_setup(&c->ssl, &ctx->conf)) {
		mbedtls_ssl_free(&c->ssl);
		free(c);
		return NULL;
	}
	mbedtls_ssl_set_bio(&c->ssl, &c->net, mbedtls_net_send, mbedtls_net_recv, NULL);
	return c;
}

/* failed handshakes are logged at most once a minute: scanners would flood */
static void hs_fail_warn(int r)
{
	static time_t last;
	static unsigned muted;
	time_t now = time(NULL);

	if (last && now - last < 60) {
		muted++;
		return;
	}
	syslog(LOG_WARNING, "ws: TLS handshake failed (-0x%x, %u more suppressed)", -r, muted);
	last = now;
	muted = 0;
}

int ws_tls_step(ws_tls_conn *c, short *events)
{
	int r = mbedtls_ssl_handshake(&c->ssl);

	if (!r)
		return 0;
	if (r == MBEDTLS_ERR_SSL_WANT_READ || r == MBEDTLS_ERR_SSL_WANT_WRITE) {
		*events = r == MBEDTLS_ERR_SSL_WANT_READ ? POLLIN : POLLOUT;
		return 1;
	}
	if (r == MBEDTLS_ERR_SSL_CONN_EOF || r == MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY ||
	    r == MBEDTLS_ERR_NET_CONN_RESET || r == MBEDTLS_ERR_NET_RECV_FAILED)
		syslog(LOG_DEBUG, "ws: TLS handshake ended (-0x%x)", -r);
	else
		hs_fail_warn(r);
	return -1;
}

void ws_tls_abort(ws_tls_conn *c)
{
	if (!c)
		return;
	mbedtls_ssl_free(&c->ssl);
	free(c);
}

static ssize_t again(void)
{
	errno = EAGAIN;
	return -1;
}

ssize_t ws_tls_read(ws_tls_conn *c, void *buf, size_t n)
{
	int r = mbedtls_ssl_read(&c->ssl, buf, n);

	if (r == MBEDTLS_ERR_SSL_WANT_READ || r == MBEDTLS_ERR_SSL_WANT_WRITE)
		return again();
	if (r == MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY)
		return 0;
	if (r < 0) {
		errno = EIO;
		return -1;
	}
	return r;
}

ssize_t ws_tls_write(ws_tls_conn *c, const void *buf, size_t n)
{
	int r = mbedtls_ssl_write(&c->ssl, buf, n);

	if (r == MBEDTLS_ERR_SSL_WANT_READ || r == MBEDTLS_ERR_SSL_WANT_WRITE)
		return again();
	if (r < 0) {
		errno = EIO;
		return -1;
	}
	return r;
}

int ws_tls_pending(const ws_tls_conn *c)
{
	return (int)mbedtls_ssl_get_bytes_avail(&c->ssl);
}

void ws_tls_close(ws_tls_conn *c)
{
	if (!c)
		return;
	mbedtls_ssl_close_notify(&c->ssl);
	mbedtls_ssl_free(&c->ssl);
	free(c);
}
#endif
