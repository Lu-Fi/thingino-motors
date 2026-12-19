# thingino-motors v2
#
#   make                                  native build, needs libjct (daemon only)
#   make CROSS_COMPILE=mipsel-linux-     cross build
#   make BACKENDS="gc6153"                build only the named backends
#   make test                             host tests (fake backend, no libjct)
#   make WS=1 [WS_TLS=1]                  add the optional WebSocket control
#                                         (motors.ws_enabled turns it on)
#
# BACKENDS: gpio vendor gc6153

CC       ?= cc
CFLAGS   ?= -O2
CROSS_COMPILE ?=
SYSROOT  ?=
JCT_PREFIX ?=
BACKENDS ?= gpio vendor gc6153

ifneq ($(strip $(CROSS_COMPILE)),)
CC := $(CROSS_COMPILE)gcc
endif
ifneq ($(strip $(SYSROOT)),)
CFLAGS  += --sysroot=$(SYSROOT)
LDFLAGS += --sysroot=$(SYSROOT)
endif
ifneq ($(strip $(JCT_PREFIX)),)
INCLUDE_DIRS += -I$(JCT_PREFIX)/include
LIB_DIRS     += -L$(JCT_PREFIX)/lib
endif

override CFLAGS += -Wall -Wextra -Wno-unused-parameter
VERSION ?= 2.0.0
override CFLAGS += -DMOTORS_VERSION='"$(VERSION)"'

SRC := src
DEFS := $(foreach b,$(BACKENDS),-DMOTORS_BACKEND_$(shell echo $(b) | tr a-z A-Z))
BE_OBJS := $(foreach b,$(BACKENDS),$(SRC)/backend_$(b).o)
DAEMON_OBJS := $(SRC)/daemon.o $(SRC)/engine.o $(SRC)/proto.o $(SRC)/backends.o $(BE_OBJS)

# Optional WebSocket control. Off by default: without WS=1 the daemon has no
# WebSocket code at all.
WS ?= 0
WS_TLS ?= 0
WS_SRCS :=
WS_LIBS :=
ifeq ($(WS),1)
WS_SRCS += $(SRC)/motors_ws.c $(SRC)/ws.c $(SRC)/ws_token.c $(SRC)/sha1.c $(SRC)/sha256.c
DEFS += -DMOTORS_WS
ifeq ($(WS_TLS),1)
WS_SRCS += $(SRC)/ws_tls.c
DEFS += -DMOTORS_WS_TLS
WS_LIBS += -lmbedtls -lmbedx509 -lmbedcrypto
endif
endif
DAEMON_OBJS += $(WS_SRCS:.c=.o)

.PHONY: all clean test sim FORCE

all: motors motors-daemon

motors: $(SRC)/motors.o $(SRC)/proto.o
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^

motors-daemon: $(DAEMON_OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $^ $(LIB_DIRS) $(WS_LIBS) -ljct -lm -lpthread

# objects are rebuilt when the backend list or the flags change
.flags: FORCE
	@echo '$(CC) $(CFLAGS) $(DEFS)' | cmp -s - $@ || echo '$(CC) $(CFLAGS) $(DEFS)' > $@

$(SRC)/%.o: $(SRC)/%.c $(wildcard $(SRC)/*.h) .flags
	$(CC) $(CFLAGS) $(DEFS) $(INCLUDE_DIRS) -c -o $@ $<

test: tests/test_engine tests/test_proto tests/test_vendor tests/test_ws
	./tests/test_engine
	./tests/test_proto
	./tests/test_vendor
	./tests/test_ws

tests/test_engine: tests/test_engine.c $(SRC)/engine.c
	$(CC) -Wall -Wextra -g -O1 -I$(SRC) -o $@ $^

tests/test_proto: tests/test_proto.c $(SRC)/proto.c
	$(CC) -Wall -Wextra -g -O1 -I$(SRC) -o $@ $^

tests/test_ws: tests/test_ws.c $(SRC)/ws.c $(SRC)/sha1.c
	$(CC) -Wall -Wextra -g -O1 -I$(SRC) -o $@ $^

tests/test_vendor: tests/test_vendor.c $(SRC)/backend_vendor.c $(SRC)/motors.h
	$(CC) -Wall -Wextra -g -O1 -I$(SRC) -o $@ tests/test_vendor.c

# whole daemon on a simulated motor, for tests/e2e.sh
sim: $(SRC)/proto.c $(SRC)/engine.c $(SRC)/daemon.c $(SRC)/backends.c tests/backend_sim.c $(WS_SRCS) motors
	$(CC) $(CFLAGS) -DMOTORS_BACKEND_SIM $(filter -DMOTORS_WS%,$(DEFS)) $(INCLUDE_DIRS) -I$(SRC) -o motors-daemon-sim $(filter %.c,$^) $(LIB_DIRS) $(WS_LIBS) -ljct -lm -lpthread $(LDFLAGS)

clean:
	rm -f .flags $(SRC)/*.o motors motors-daemon motors-daemon-sim tests/test_engine tests/test_proto tests/test_vendor tests/test_ws
