#ifndef MOTORS_SHA1_H
#define MOTORS_SHA1_H

#include <stddef.h>
#include <stdint.h>

/* SHA-1 for the WebSocket accept key only (not a security boundary). */

typedef struct {
	uint32_t state[5];
	uint64_t bitlen;
	unsigned char buf[64];
	size_t buf_len;
} sha1_ctx;

void sha1_init(sha1_ctx *ctx);
void sha1_update(sha1_ctx *ctx, const unsigned char *data, size_t len);
void sha1_final(sha1_ctx *ctx, unsigned char digest[20]);

#endif /* MOTORS_SHA1_H */
