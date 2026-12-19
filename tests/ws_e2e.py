#!/usr/bin/env python3
"""WebSocket control end to end on the simulated motor.

make sim WS=1 JCT_PREFIX=... && python3 tests/ws_e2e.py
Stdlib only: a small RFC 6455 client is below.
"""
import base64, json, os, socket, struct, subprocess, sys, tempfile, time

fails = 0


def ok(cond, name, extra=""):
    global fails
    if cond:
        print("ok   " + name)
    else:
        fails += 1
        print("FAIL %s %s" % (name, extra))


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class WS:
    def __init__(self, port, path="/ws?token=secret", origin=None, headers=(), host="127.0.0.1"):
        self.s = socket.create_connection((host, port), timeout=3)
        key = base64.b64encode(os.urandom(16)).decode()
        req = "GET %s HTTP/1.1\r\nHost: %s:%d\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n" \
              "Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n" % (path, host, port, key)
        if origin:
            req += "Origin: %s\r\n" % origin
        for h in headers:
            req += h + "\r\n"
        self.s.sendall((req + "\r\n").encode())
        head = b""
        while b"\r\n\r\n" not in head:
            d = self.s.recv(1)
            if not d:
                break
            head += d
        self.status = int(head.split(b" ")[1]) if head else 0
        self.buf = b""
        self.auto_pong = True
        self.closed = False

    def send(self, obj, raw=None):
        data = raw if raw is not None else json.dumps(obj).encode()
        self.frame(1, data)

    def frame(self, op, data):
        mask = os.urandom(4)
        n = len(data)
        hdr = bytes([0x80 | op])
        if n < 126:
            hdr += bytes([0x80 | n])
        else:
            hdr += bytes([0x80 | 126]) + struct.pack(">H", n)
        self.s.sendall(hdr + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(data)))

    def _fill(self, timeout):
        self.s.settimeout(timeout)
        try:
            d = self.s.recv(4096)
        except socket.timeout:
            return False
        except OSError:
            d = b""
        if not d:
            self.closed = True
            return False
        self.buf += d
        return True

    def recv(self, timeout=2.0):
        """next text frame as a dict, None on timeout/close; answers pings"""
        end = time.time() + timeout
        while True:
            while len(self.buf) >= 2:
                op, n = self.buf[0] & 0x0F, self.buf[1] & 0x7F
                off = 2
                if n == 126:
                    if len(self.buf) < 4:
                        break
                    n, off = struct.unpack(">H", self.buf[2:4])[0], 4
                if len(self.buf) < off + n:
                    break
                payload, self.buf = self.buf[off:off + n], self.buf[off + n:]
                if op == 9:
                    if self.auto_pong:
                        self.frame(10, payload)
                    continue
                if op == 8:
                    self.closed = True
                    return None
                if op == 1:
                    return json.loads(payload)
            left = end - time.time()
            if left <= 0 or not self._fill(left):
                return None

    def until(self, pred, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            f = self.recv(end - time.time())
            if f is None:
                if self.closed:
                    return None
                continue
            if pred(f):
                return f
        return None

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass


def _frame(data):
    mask = os.urandom(4)
    return bytes([0x81, 0x80 | len(data)]) + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(data))


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    T = tempfile.mkdtemp()
    port = free_port()
    conf = os.path.join(T, "thingino.json")
    json.dump({"motors": {"driver": "sim", "steps_pan": 4000, "steps_tilt": 1000, "speed_pan": 500,
                          "speed_tilt": 500, "presets": [{"id": 0, "description": "Home", "x": 2000, "y": 500}],
                          "ws_enabled": True, "ws_port": port, "ws_bind": "127.0.0.1", "ws_token": "secret",
                          "ws_token_file": os.path.join(T, "token"), "ws_trust_loopback": False,
                          "ws_origins": "https://nvr.example"}}, open(conf, "w"))
    # a token file left world-readable is made 0640 again
    open(os.path.join(T, "token"), "w").write("old\n")
    os.chmod(os.path.join(T, "token"), 0o644)
    sock = os.path.join(T, "sock")
    log = open(os.path.join(T, "log"), "w")
    d = subprocess.Popen([os.path.join(root, "motors-daemon-sim"), "-D", "-c", conf, "-s", sock, "-P",
                          os.path.join(T, "pid")], stderr=log)
    env = dict(os.environ, MOTORS_SOCK=sock)

    def cli(*a):
        return subprocess.run([os.path.join(root, "motors")] + list(a), env=env, capture_output=True,
                              text=True).stdout.strip()

    try:
        for _ in range(50):
            if os.path.exists(sock):
                break
            time.sleep(0.1)
        time.sleep(0.2)
        try:
            socket.create_connection(("127.0.0.1", port), timeout=1).close()
        except OSError:
            print("FAIL no listener: build the simulator with `make sim WS=1`")
            return 1

        # access control
        ok(WS(port, "/ws").status == 401, "no token -> 401")
        ok(WS(port, "/ws?token=wrong").status == 401, "wrong token -> 401")
        ok(WS(port, "/other?token=secret").status == 404, "wrong path -> 404")
        ok(WS(port, origin="http://evil.example").status == 403, "foreign Origin -> 403")
        ok(WS(port, origin="https://nvr.example").status == 101, "listed ws_origins Origin -> 101")
        ok(WS(port, "/ws", headers=["X-Motors-Token: secret"]).status == 101, "X-Motors-Token header")
        ok(os.stat(os.path.join(T, "token")).st_mode & 0o777 == 0o640, "token file mode 0640")
        tok = open(os.path.join(T, "token")).read().strip()
        ok(len(tok) == 32 and WS(port, "/ws?token=" + tok).status == 101, "per-boot token file")

        w = WS(port, origin="http://127.0.0.1:%d" % port)
        ok(w.status == 101, "same-host Origin -> 101")
        h = w.recv()
        ok(h and h.get("type") == "hello" and h["x"] == 2000 and h["y"] == 500 and h["x_max"] == 4000
           and h["y_max"] == 1000 and h["speed"] == 500 and h["moving"] is False and h["inversion"] == 0,
           "hello frame", h)
        w.send({"cmd": "ping", "id": 7})
        f = w.recv()
        ok(f == {"type": "ack", "id": 7, "cmd": "ping"}, "ping ack", f)
        w.send(None, raw=b"{not json")
        ok((w.recv() or {}).get("code") == "bad_json", "bad json")
        w.send({"cmd": "frob", "id": 1})
        ok((w.recv() or {}).get("code") == "unknown_cmd", "unknown cmd")
        w.send({"cmd": "move", "mode": "rel", "x": 10**9})
        ok((w.recv() or {}).get("code") == "out_of_range", "relative delta out of range")

        # moves and subscribe
        w.send({"cmd": "subscribe", "interval_ms": 100})
        ok((w.recv() or {}).get("cmd") == "subscribe", "subscribe ack")
        w.send({"cmd": "move", "mode": "abs", "x": 2200, "y": 500, "id": 3})
        f = w.until(lambda f: f.get("type") == "ack")
        ok(f and f["cmd"] == "move" and f["x"] == 2200, "move abs ack", f)
        f = w.until(lambda f: f.get("type") == "status" and f["x"] == 2200 and not f["moving"], 3)
        ok(f is not None, "status push reaches the abs target")
        w.send({"cmd": "move", "mode": "rel", "x": -100, "y": 0})
        f = w.until(lambda f: f.get("type") == "status" and f["x"] == 2100 and not f["moving"], 3)
        ok(f is not None, "move rel")

        # vector: renewed while the client lives, stopped when the tab closes
        w.send({"cmd": "vector", "x": 1000, "y": 0})
        f = w.until(lambda f: f.get("type") == "ack")
        ok(f and f["cmd"] == "vector" and f["x"] == 500, "vector ack carries the speed", f)
        t0 = time.time()
        w.until(lambda f: False, 1.2)  # silent client, but it answers pings
        ok(cli("busy") == "1", "vector keeps moving past the 500 ms lease")
        w.close()
        time.sleep(0.15)
        ok(cli("busy") == "0", "closing the socket stops the vector move")
        p1 = int(cli("position").split(",")[0])
        ok(2300 < p1 < 3200, "stopped mid-travel (%d)" % p1)

        # deadman: the TCP connection stays, the client stops answering
        w = WS(port)
        w.recv()
        w.auto_pong = False
        w.send({"cmd": "vector", "x": -1000, "y": 0})
        time.sleep(0.7)
        ok(cli("busy") == "1", "vector running")
        time.sleep(1.4)
        ok(cli("busy") == "0", "a silent client stops its move (deadman)")
        w.close()

        # release, dead zone, held button, stop
        w = WS(port)
        w.recv()
        w.send({"cmd": "vector", "x": 80, "y": 0})
        f = w.until(lambda f: f.get("type") == "ack")
        ok(f and f["x"] == 0 and cli("busy") == "0", "inside the engage dead zone: no move", f)
        w.send({"cmd": "vector", "x": 600, "y": 0})
        w.until(lambda f: f.get("type") == "ack")
        time.sleep(0.1)
        w.send({"cmd": "vector", "x": 0, "y": 0})
        w.until(lambda f: f.get("type") == "ack")
        time.sleep(0.1)
        ok(cli("busy") == "0", "vector 0 stops")
        w.send({"cmd": "move", "mode": "rel", "x": 4000, "y": 0})
        w.until(lambda f: f.get("type") == "ack")
        time.sleep(0.8)
        ok(cli("busy") == "1", "held button (full-travel rel) keeps moving past the lease")
        w.send({"cmd": "stop"})
        w.until(lambda f: f.get("type") == "ack")
        time.sleep(0.1)
        ok(cli("busy") == "0", "stop ends the held move")

        # another frontend takes over: a WS close must not stop its move
        w.send({"cmd": "vector", "x": 1000, "y": 0})
        w.until(lambda f: f.get("type") == "ack")
        cli("goto", "500", "-")
        w.close()
        time.sleep(0.15)
        ok(cli("busy") == "1", "closing the WS client keeps a later CLI goto")
        cli("stop")

        # a goto that leaves a held tilt alone stops it: no runaway without an owner
        a_ = WS(port)
        a_.recv()
        a_.send({"cmd": "vector", "x": 0, "y": 1000})
        a_.until(lambda f: f.get("type") == "ack")
        b_ = WS(port)
        b_.recv()
        b_.send({"cmd": "move", "mode": "abs", "x": 1500})
        b_.until(lambda f: f.get("type") == "ack")
        a_.close()
        b_.close()
        time.sleep(0.3)
        st = json.loads(subprocess.run([os.path.join(root, "motors"), "status", "--json"], env=env,
                                       capture_output=True, text=True).stdout)
        ok(not st["tilt_moving"] and not st["continuous"], "goto x only ends another client's tilt vector", st)
        cli("stop")
        a_ = WS(port)
        a_.recv()
        a_.send({"cmd": "vector", "x": 0, "y": -1000})
        a_.until(lambda f: f.get("type") == "ack")
        a_.send({"cmd": "move", "mode": "rel", "x": 0.3})
        a_.until(lambda f: f.get("type") == "ack")
        time.sleep(1.0)
        ok(cli("busy") == "0", "a move that rounds to 0,0 ends the vector")
        a_.close()

        # homing = calibrate: other moves are busy meanwhile
        w = WS(port)
        w.recv()
        w.send({"cmd": "home", "id": 9})
        f = w.until(lambda f: f.get("type") in ("ack", "error"))
        ok(f and f.get("cmd") == "home", "home ack", f)
        w.send({"cmd": "move", "mode": "abs", "x": 10, "y": 10})
        f = w.until(lambda f: f.get("type") in ("ack", "error"))
        ok(f and f.get("code") == "busy", "move while homing -> busy", f)
        w.send({"cmd": "vector", "x": 0, "y": 0})
        w.until(lambda f: f.get("type") in ("ack", "error"))
        ok(json.loads(subprocess.run([os.path.join(root, "motors"), "status", "--json"], env=env,
                                     capture_output=True, text=True).stdout)["calibrating"],
           "a joystick release does not cancel homing")
        cli("stop")

        # speed
        w.send({"cmd": "speed", "speed": 300})
        ok((w.until(lambda f: f.get("type") in ("ack", "error")) or {}).get("cmd") == "speed", "speed ack")
        w.send({"cmd": "status"})
        ok((w.until(lambda f: f.get("type") == "status") or {}).get("speed") == 300, "status shows the new speed")

        # a burst in one write is answered completely (16 per loop round)
        w.s.sendall(b"".join(_frame(json.dumps({"cmd": "ping", "id": 100 + i}).encode()) for i in range(20)))
        got = set()
        while True:
            f = w.recv(0.5)
            if f is None:
                break
            got.add(f.get("id"))
        ok(set(range(100, 120)) <= got, "burst of 20 commands answered", len(got))

        # rate limit
        for i in range(60):
            w.send({"cmd": "ping", "id": i})
        got = []
        while True:
            f = w.recv(0.5)
            if f is None:
                break
            got.append(f)
        ok(any(f.get("code") == "rate_limited" for f in got), "rate limit answers rate_limited")
        w.close()

        # the /dev/md protocol is unchanged
        ok(cli("version") == "motors 2.0.0", "unix socket still serves")
    finally:
        d.terminate()
        d.wait()
    log.close()
    txt = open(os.path.join(T, "log")).read()
    ok("Sanitizer" not in txt and "runtime error" not in txt, "no sanitizer report")

    # ws_enabled false: no listener
    cfg = json.load(open(conf))
    cfg["motors"]["ws_enabled"] = False
    json.dump(cfg, open(conf, "w"))
    d = subprocess.Popen([os.path.join(root, "motors-daemon-sim"), "-c", conf, "-s", sock, "-P",
                          os.path.join(T, "pid")], stderr=subprocess.DEVNULL)
    try:
        time.sleep(0.5)
        try:
            socket.create_connection(("127.0.0.1", port), timeout=1).close()
            refused = False
        except OSError:
            refused = True
        ok(refused, "ws_enabled false: nothing listens")
    finally:
        d.terminate()
        d.wait()
    print("ws_e2e: %d failed" % fails)
    return fails


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
