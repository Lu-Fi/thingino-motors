# thingino-motors

Pan/tilt control for thingino cameras: `motors-daemon` owns the hardware and
the motion logic, `motors` is the command line client. Everything is in
steps; `motors status --json` reports the range (`steps_pan`, `steps_tilt`),
so UIs and ONVIF can scale to it.

## Command line

```
motors status [--json]              position, busy, range, backend
motors position                     x,y
motors busy                         1 while moving, else 0
motors goto <x|-> <y|->             absolute; '-' keeps that axis
motors move <dx> <dy>               relative
motors pan <dx> | tilt <dy>
motors continuous <dx> <dy> [--lease ms]
motors stop
motors home                         go to the home position (preset 0)
motors calibrate                    drive into the end stop, then home
motors speed <steps/s> [pan|tilt]
motors preset list [--json] | goto <n> | save <n|-1> [name [x y]] | delete <n> | order <n,n,...>
motors ircut day|night          only where `caps` lists ircut (vendor: when a *_ir_cut node exists; gc6153)
motors reload                       re-read thingino.json (range, speeds, inversion, home)
motors watch [--json]               stream status lines
motors --version
```

Moves return at once; `--wait` blocks until the motors are idle
(`--timeout <s>`, default 120). Exit status: 0 ok, 1 refused or failed, 2
usage, 3 daemon not running.

`continuous` moves toward the end of travel of each axis. |value| up to 1 is
a fraction of the axis speed limit, above that steps/s. It stops at `motors
stop`, at the end of travel, or when the lease (default 500 ms) runs out
without a renewal: a client holds the move by repeating the command about
every lease/2.

Coils are off whenever an axis is idle, on every backend.

## View flip

`motors view [--hflip 0|1] [--vflip 0|1]` (`{"cmd":"view","hflip":0|1,"vflip":0|1}`) tells the
daemon the picture is mirrored. Screen-relative commands (`move`, `pan`,
`tilt`, `continuous`, and so the web arrows and ONVIF RelativeMove /
ContinuousMove) are reversed on a mirrored axis, so "right" on the screen
moves the view right. `goto`, presets, `home` and `calibrate` stay
mechanical: a preset saved before a flip still points at the same place, and
ONVIF AbsoluteMove (degrees) is mechanical too. The state is not persisted:
the streamer is the source of truth. At start the daemon asks raptor's rvd
once (control socket `$RSS_RUN_DIR/rvd.sock`, `get-isp`; retried every 2 s
for 30 s while rvd is not up) and rvd pushes `view` when a flip changes. With
no rvd the view stays unflipped. Status reports `hflip` / `vflip`.

## Coordinates

Positions are in the logical frame: +x and +y always look the same on screen.
`invert_x` / `invert_y` (and the streamer's image `hflip` / `vflip`) mirror
the raw step counter into it, so presets stay valid when a camera is mounted
upside down. The home position is the first preset, `motors.presets[0]`.

## Protocol

One JSON object per line on the Unix socket (replies in the shape of raptor's control sockets: `{"status":"ok",...}` or `{"status":"error","error":"..."}`, newline framed instead of raptor's length prefix) `/dev/md` (`MOTORS_SOCK`
overrides it), request and response:

```
{"cmd":"goto","x":2025,"y":500}          -> {"status":"ok"}
{"cmd":"move","x":-50,"y":0}
{"cmd":"continuous","x":1,"y":0,"lease_ms":500}
{"cmd":"stop"}   {"cmd":"home"}   {"cmd":"calibrate"}   {"cmd":"reload"}
{"cmd":"speed","speed":600,"axis":"pan"}
{"cmd":"ircut","state":"night"}
{"cmd":"preset","op":"list|goto|save|delete|order", ...}
{"cmd":"status"}                         -> {"status":"ok","x":..,"y":..,"busy":false,
    "calibrating":false,"continuous":false,"pan_moving":false,"tilt_moving":false,
    "steps_pan":..,"steps_tilt":..,"speed_pan":..,"speed_tilt":..,
    "invert_x":false,"invert_y":false,"backend":"gc6153","caps":[..],"version":".."}
{"cmd":"watch"}                          -> status lines on every change, and a
                                            heartbeat every 10 s
{"cmd":"bogus"}                          -> {"status":"error","error":"unknown command"}
```

A connection that sends `"hold":true` with `continuous` owns that move: the
daemon stops when it closes. The socket is the whole interface: a WebSocket
bridge only has to forward lines.

## Backends

Compiled in with `make BACKENDS="gpio vendor gc6153"`; `motors.driver` in
thingino.json picks one at run time (default: `vendor` when /dev/motor
exists, else `gpio`).

| backend | for | how |
|---|---|---|
| `gpio` | 4-phase steppers on kernel 7.x | GPIO character device (uAPI v2); one SCHED_FIFO thread, absolute `clock_nanosleep`, no catch-up bursts, half-step table of the vendor driver, `accel_pan`/`accel_tilt` ramp |
| `vendor` | 3.10 / 4.4, and chip modules faking /dev/motor | the SDK ioctl ABI |
| `gc6153` | okam QC5 and other GC6153 PTZ cameras | i2c-dev, register sequences of gtxaspec/gc6153-motor; `bus`, `addr`, `torque` keys |

A backend is one file implementing `struct motor_backend` (motors.h): move,
stop, position, set_position, busy, optional poll and ircut. The CLI,
protocol, presets and web UI do not change for a new chip.

## Config (`motors` in /etc/thingino.json)

`driver`, `steps_pan`, `steps_tilt`, `speed_pan`, `speed_tilt`, `accel_pan`,
`accel_tilt`, `invert_x`, `invert_y`, `homing`, `presets[]`, `gpio_pan`,
`gpio_tilt` (four pins each, global numbers, bank*32+offset), `gpio_invert`,
`gpio_switch`, `limitless`, `is_spi`, and for gc6153 `bus`, `addr`, `torque`,
`ircut_day`, `ircut_night`, `flip_from_config`. Pins and driver need a daemon restart;
`motors reload` applies the step range, speeds, inversion and the home preset
(a move that runs while the range changes is stopped).

Speeds are clamped to what the backend runs: 1..2000 steps/s by default. The
vendor backend asks its `/dev/motor` driver at start: the SDK `motor` and
`ms419xx` drivers take 100..900, `motors-pp` 1..2000 (MOTOR_MIN_SPEED /
MOTOR_MAX_SPEED in their motor.h; other values are ignored without an error).
These drivers have one step timer for both axes: a move of one axis runs at
that axis' speed, a move of both axes at the slower one.

Screen-relative moves follow the picture's flips. raptor's rvd reports them;
with `flip_from_config: true` the daemon also reads `image.hflip` /
`image.vflip` from /etc/timps.conf or /etc/prudynt.json at start and on
`reload`, unless rvd or a `view` command has set them.
## WebSocket control (optional)

`make WS=1` (TLS: `WS_TLS=1`, needs mbedTLS) adds a WebSocket listener to the
daemon for low-latency PTZ from a browser. Without `WS=1` the daemon has no
WebSocket code. Even when built in, it only starts with `motors.ws_enabled:
true`. The listener and its clients run in the same poll loop as `/dev/md` and
call the engine directly; there are no threads.

    ws[s]://<camera>:8089/ws?token=<token>     (or an X-Motors-Token header)

- Access: the per-boot token in `ws_token_file` (default /run/motors.token,
  mode 0640), or `ws_token` from the config. A browser can only send the
  token in the query string; use wss:// where the network is not trusted.
  The Origin must match the Host or be listed in `ws_origins`. At most
  `ws_max_clients` (4) clients, each limited to `ws_rate_limit` commands/s
  (25). ws:// and wss:// share `ws_port` (8089, IPv4 only, `ws_bind`).
  The WebSocket settings take effect on a daemon restart, not on `reload`.
- TLS (WS_TLS=1): on unless `ws_tls` is false. The certificate is
  `ws_tls_cert` + `ws_tls_key`, else /etc/ssl/certs/timps.crt or
  /etc/ssl/certs/uhttpd.crt with the key of the same name in
  /etc/ssl/private/. Without a usable pair the listener serves plain ws://;
  with TLS on, /run/motors.tls exists.
- Loopback: peers in 127.0.0.0/8 need no token while `ws_trust_loopback` is
  true (the default). Behind a reverse proxy on the camera every remote peer
  then looks local: set it false there.
- Frames out: `{"type":"hello"|"status","x","y","x_max","y_max","speed",
  "moving","inversion"}`, `{"type":"ack","id","cmd"[,"x","y"]}`,
  `{"type":"error"[,"id"],"code","msg"}`. A subscribed client gets a status
  line every `interval_ms` (default `ws_push_ms`, 150) when something
  changed, at least every 5 s.
- Commands: `move` (`mode` rel|abs, x/y), `vector` (x/y -1000..1000, the
  joystick), `stop`, `home` (calibrate), `speed`, `status`, `subscribe`
  (`interval_ms` 50..5000, 0 = off), `ping`, all with an optional `id`.
- Held moves: a `vector`, or a `move rel` by a full travel (a held button),
  is a continuous move. The daemon renews its lease only while the client is
  alive: the move stops when the socket closes, when the client goes quiet
  for 1.5 s (it is pinged every 0.5 s meanwhile), or on `stop`/vector 0.
  `joystick_sensitivity` (0.05..4, default 2) shapes the speed curve.
- One loop serves everything: a peer that stops reading holds it for up to
  250 ms per write before it is dropped, a TLS handshake computes inside it
  (one at a time; a new one takes the slot from one that waited for its
  peer over 0.5 s), and a client's commands are handled 16 per round.

## Tests

`make test` runs the engine against a fake backend, the protocol parser, the
vendor backend against a fake /dev/motor and the WebSocket frame parser;
`make sim JCT_PREFIX=... && sh tests/e2e.sh` runs the daemon and CLI end to
end on a simulated motor; `make sim WS=1 ... && python3 tests/ws_e2e.py` does
the same over the WebSocket.
