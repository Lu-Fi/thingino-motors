/* WebSocket access token (see ws_token.h). */
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <syslog.h>
#include <unistd.h>

#include "sha256.h"
#include "ws_token.h"

static struct {
	bool have_boot, have_persistent;
	unsigned char boot_hash[SHA256_DIGEST_LEN];
	unsigned char persistent_hash[SHA256_DIGEST_LEN];
} tok;

static bool gen_token_hex(char *out)
{
	static const char hx[] = "0123456789abcdef";
	unsigned char rnd[WS_TOKEN_HEX_LEN / 2];
	size_t got = 0, i;
	int fd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);

	if (fd < 0)
		return false;
	while (got < sizeof(rnd)) {
		ssize_t r = read(fd, rnd + got, sizeof(rnd) - got);

		if (r <= 0)
			break;
		got += (size_t)r;
	}
	close(fd);
	if (got != sizeof(rnd))
		return false; /* no weak fallback */
	for (i = 0; i < sizeof(rnd); i++) {
		out[i * 2] = hx[rnd[i] >> 4];
		out[i * 2 + 1] = hx[rnd[i] & 0x0F];
	}
	out[sizeof(rnd) * 2] = 0;
	memset(rnd, 0, sizeof(rnd));
	return true;
}

static bool publish(const char *path, const char *token)
{
	/* fchmod: O_CREAT's mode does not change a file that already exists */
	int fd = open(path, O_CREAT | O_WRONLY | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0640);
	size_t len = strlen(token);
	bool ok;

	if (fd < 0)
		return false;
	ok = fchmod(fd, 0640) == 0 && write(fd, token, len) == (ssize_t)len && write(fd, "\n", 1) == 1;
	close(fd);
	return ok;
}

bool ws_token_init(const char *persistent, const char *token_file)
{
	char boot[WS_TOKEN_HEX_LEN + 1];

	memset(&tok, 0, sizeof(tok));
	if (persistent && *persistent) {
		sha256(persistent, strlen(persistent), tok.persistent_hash);
		tok.have_persistent = true;
	}
	if (gen_token_hex(boot)) {
		sha256(boot, strlen(boot), tok.boot_hash);
		tok.have_boot = true;
		if (token_file && *token_file) {
			if (publish(token_file, boot))
				syslog(LOG_INFO, "ws: per-boot token published to %s", token_file);
			else
				syslog(LOG_WARNING, "ws: cannot write the token file %s", token_file);
		}
		memset(boot, 0, sizeof(boot));
	} else {
		syslog(LOG_ERR, "ws: /dev/urandom unavailable, no per-boot token");
	}
	return tok.have_boot || tok.have_persistent;
}

static bool digest_eq(const unsigned char *a, const unsigned char *b)
{
	unsigned char d = 0;
	size_t i;

	for (i = 0; i < SHA256_DIGEST_LEN; i++)
		d |= a[i] ^ b[i];
	return !d;
}

bool ws_token_check(const char *presented)
{
	unsigned char h[SHA256_DIGEST_LEN];
	bool ok = false;

	if (!presented || !*presented)
		return false;
	sha256(presented, strlen(presented), h);
	if (tok.have_boot)
		ok |= digest_eq(h, tok.boot_hash);
	if (tok.have_persistent)
		ok |= digest_eq(h, tok.persistent_hash);
	memset(h, 0, sizeof(h));
	return ok;
}
