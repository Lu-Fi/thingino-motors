#ifndef MOTORS_SHA256_H
#define MOTORS_SHA256_H

#include <stddef.h>
#include <stdint.h>

/* SHA-256 for the WebSocket access token digests. */

#define SHA256_DIGEST_LEN 32

#ifdef MOTORS_WS_TLS
/* with mbedcrypto linked anyway (TLS builds), wrap it */
#include <mbedtls/sha256.h>
typedef mbedtls_sha256_context sha256_ctx;
#else
typedef struct {
	uint32_t state[8];
	uint64_t bitlen;
	unsigned char buf[64];
	size_t buf_len;
} sha256_ctx;
#endif

void sha256_init(sha256_ctx *ctx);
void sha256_update(sha256_ctx *ctx, const unsigned char *data, size_t len);
void sha256_final(sha256_ctx *ctx, unsigned char digest[SHA256_DIGEST_LEN]);

/* one-shot convenience wrapper */
void sha256(const void *data, size_t len, unsigned char digest[SHA256_DIGEST_LEN]);

#endif /* MOTORS_SHA256_H */
