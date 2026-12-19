/* Host test of the request parser and response builders. */
#include <stdio.h>
#include <string.h>

#include "proto.h"

static int fails;
#define CHECK(c)                                                              \
	do {                                                                  \
		if (!(c)) {                                                   \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);   \
			fails++;                                              \
		}                                                             \
	} while (0)

int main(void)
{
	struct req r;
	int v = 0;
	double d = 0;
	char out[64];
	struct sb b;

	CHECK(proto_parse("{\"cmd\":\"goto\",\"x\":2025,\"y\":-5}", &r) == 0);
	CHECK(!strcmp(req_str(&r, "cmd"), "goto"));
	CHECK(req_int(&r, "x", &v) && v == 2025);
	CHECK(req_int(&r, "y", &v) && v == -5);
	CHECK(!req_int(&r, "z", &v));
	CHECK(!req_str(&r, "x"));

	CHECK(proto_parse("  { \"cmd\" : \"continuous\" , \"x\" : 0.5 , \"hold\":true,\"y\":1e1 }\n", &r) == 0);
	CHECK(req_num(&r, "x", &d) && d == 0.5);
	CHECK(req_num(&r, "y", &d) && d == 10);
	CHECK(req_bool(&r, "hold", false));
	CHECK(!req_bool(&r, "nope", false));

	CHECK(proto_parse("{\"cmd\":\"preset\",\"description\":\"a \\\"b\\\" \\\\ c\"}", &r) == 0);
	CHECK(!strcmp(req_str(&r, "description"), "a \"b\" \\ c"));
	CHECK(proto_parse("{\"a\":null,\"cmd\":\"stop\"}", &r) == 0 && r.n == 1);
	CHECK(proto_parse("{}", &r) == 0 && r.n == 0);

	CHECK(proto_parse("", &r) < 0);
	CHECK(proto_parse("{\"cmd\":", &r) < 0);
	CHECK(proto_parse("{\"cmd\":\"x\"} trailing", &r) < 0);
	CHECK(proto_parse("[1,2]", &r) < 0);
	CHECK(proto_parse("{\"cmd\" \"x\"}", &r) < 0);
	CHECK(proto_parse("{\"cmd\":\"unterminated}", &r) < 0);

	sb_init(&b, out, sizeof(out));
	sb_str(&b, "q\"\\\n");
	CHECK(!strcmp(out, "\"q\\\"\\\\\\u000a\""));
	sb_init(&b, out, 8);
	sb_printf(&b, "0123456789abcdef");
	CHECK(strlen(out) <= 7);
	CHECK(b.over);
	sb_init(&b, out, sizeof(out));
	sb_printf(&b, "fits");
	CHECK(!b.over);

	printf(fails ? "proto: %d FAILED\n" : "proto: all passed\n", fails);
	return fails != 0;
}
