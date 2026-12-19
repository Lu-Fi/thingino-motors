/*
 * WebSocket access token: a per-boot random token published to a 0640 file
 * (for the web UI's CGI), and an optional fixed one from motors.ws_token.
 * Only SHA-256 digests are kept; checks compare in constant time.
 */
#ifndef WS_TOKEN_H
#define WS_TOKEN_H

#include <stdbool.h>

#define WS_TOKEN_HEX_LEN 32 /* 128 bits */

/* persistent and token_file may be NULL/"" (off); true when one is usable */
bool ws_token_init(const char *persistent, const char *token_file);
bool ws_token_check(const char *presented);

#endif
