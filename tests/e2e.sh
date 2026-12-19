#!/bin/sh
# Whole daemon + CLI on the simulated motor. Run from the repo root after `make sim`.
set -u
T=$(mktemp -d)
export MOTORS_SOCK=$T/sock
fails=0
ok() { if [ "$1" = "$2" ]; then echo "ok   $3"; else echo "FAIL $3: got '$1' want '$2'"; fails=$((fails + 1)); fi; }

cat >"$T/thingino.json" <<J
{"motors":{"driver":"sim","steps_pan":1000,"steps_tilt":400,"speed_pan":500,"speed_tilt":500,
 "presets":[{"id":0,"description":"Home","x":300,"y":100},{"id":2,"description":"Door, \"left\"","x":900,"y":50}]}}
J
./motors-daemon-sim -D -c "$T/thingino.json" -s "$T/sock" -P "$T/pid" 2>"$T/log" &
DPID=$!
trap 'kill $DPID 2>/dev/null; rm -rf "$T"' EXIT
i=0; while [ ! -S "$T/sock" ] && [ $i -lt 50 ]; do sleep 0.1; i=$((i + 1)); done

M=./motors
ok "$($M position)" "500,200" "initial position is the middle"
ok "$($M version)" "motors 2.0.0" "version"
$M goto 700 - --wait; ok "$($M position)" "700,200" "goto x only"
$M goto 100.0 50 --wait; ok "$($M position)" "100,50" "goto accepts decimals"
$M pan 50 --wait; $M tilt -20 --wait; ok "$($M position)" "150,30" "pan/tilt relative"
$M move 5000 5000 --wait; ok "$($M position)" "1000,400" "limits respected"
$M home --wait; ok "$($M position)" "300,100" "home = preset 0"
ok "$($M busy)" "0" "idle"
$M goto 0 0 >/dev/null; sleep 0.3
ok "$($M busy)" "1" "busy while moving"
$M stop; sleep 0.1; ok "$($M busy)" "0" "stop"
$M status --json | grep -q '"backend":"sim"' && echo "ok   status json" || { echo "FAIL status json"; fails=$((fails + 1)); }
$M status --json | grep -q '"steps_pan":1000' && echo "ok   status range" || { echo "FAIL status range"; fails=$((fails + 1)); }

ok "$($M preset list)" '0,300,100,Home
2,900,50,Door, "left"' "preset list"
$M preset goto 2 --wait; ok "$($M position)" "900,50" "preset goto"
$M preset save -1 "Window" 10 20; ok "$($M preset list | tail -1)" "1,10,20,Window" "save into the first free slot"
$M preset save 1 "" 11 21; ok "$($M preset list | grep '^1,')" "1,11,21,Window" "empty name keeps the old"
$M goto 400 80 --wait; $M preset save 5 Here; ok "$($M preset list | tail -1)" "5,400,80,Here" "save at the current position"
$M preset order 5,2 ; ok "$($M preset list | cut -d, -f1 | tr '\n' ' ')" "5 2 0 1 " "order"
$M preset delete 1; ok "$($M preset list | cut -d, -f1 | tr '\n' ' ')" "5 2 0 " "delete"
$M preset delete 9 2>/dev/null; ok "$?" "1" "delete unknown fails"
$M preset order 0,2,5

# continuous: lease expiry, renewal, stop
$M home --wait
$M continuous 1 0 --lease 400; sleep 0.25; $M continuous 1 0 --lease 400; sleep 0.25
ok "$($M busy)" "1" "renewed lease keeps moving"
sleep 0.7; ok "$($M busy)" "0" "dropped renewal stops within the lease"
P=$($M position | cut -d, -f1); [ "$P" -gt 300 ] && [ "$P" -lt 1000 ] && echo "ok   lease stop mid-travel ($P)" || { echo "FAIL lease stop ($P)"; fails=$((fails + 1)); }
$M continuous -1 0 --lease 5000; sleep 0.2; $M stop; ok "$($M busy)" "0" "stop ends continuous"
# a hold connection that closes stops the move
printf '{"cmd":"continuous","x":1,"y":0,"lease_ms":5000,"hold":true}\n' | { timeout 1 sh -c 'cat >/dev/null' ; } 
python3 - "$T/sock" <<'PY'
import socket,sys,time
s=socket.socket(socket.AF_UNIX); s.connect(sys.argv[1])
s.send(b'{"cmd":"continuous","x":1,"y":0,"lease_ms":5000,"hold":true}\n'); print(s.recv(100)); time.sleep(0.3); s.close()
PY
sleep 0.2; ok "$($M busy)" "0" "closing a held connection stops"
# a later goto from another client takes the axes over: closing the holder must not stop it
python3 - "$T/sock" <<'PY'
import socket,sys,time
a=socket.socket(socket.AF_UNIX); a.connect(sys.argv[1])
a.send(b'{"cmd":"continuous","x":1,"y":0,"lease_ms":5000,"hold":true}\n'); a.recv(100); time.sleep(0.2)
b=socket.socket(socket.AF_UNIX); b.connect(sys.argv[1])
b.send(b'{"cmd":"goto","x":0,"y":0}\n'); b.recv(100); b.close()
time.sleep(0.1); a.close()
PY
sleep 0.2; ok "$($M busy)" "1" "closing an old holder keeps a later goto"
$M stop
# watch streams changes
$M home --wait
$M watch --json >"$T/watch" &
W=$!
sleep 0.2; $M goto 600 - ; sleep 1.2; kill $W
n=$(wc -l <"$T/watch"); [ "$n" -ge 3 ] && echo "ok   watch streamed $n lines" || { echo "FAIL watch ($n)"; fails=$((fails + 1)); }
grep -q '"busy":true' "$T/watch" && grep -q '"x":600' "$T/watch" && echo "ok   watch has moving and final" || { echo "FAIL watch content"; fails=$((fails + 1)); }

# view: screen-relative moves follow the picture, absolute ones do not
ok "$($M view)" "hflip=0 vflip=0" "view default"
$M goto 500 100 --wait; $M pan 100 --wait; ok "$($M position)" "600,100" "pan before a flip"
$M view --hflip 1 >/dev/null; ok "$($M view)" "hflip=1 vflip=0" "view set"
$M status --json | grep -q '"hflip":true' && echo "ok   status reports hflip" || { echo "FAIL status hflip"; fails=$((fails + 1)); }
$M pan 100 --wait; ok "$($M position)" "500,100" "pan with hflip goes the other way"
$M goto 700 - --wait; ok "$($M position)" "700,100" "goto is mechanical with hflip"
$M preset goto 0 --wait; ok "$($M position)" "300,100" "presets are mechanical with hflip"
$M view --vflip 1 >/dev/null; $M tilt 20 --wait; ok "$($M position)" "300,80" "tilt with vflip"
$M view --hflip 0 --vflip 0 >/dev/null

# calibrate, ircut, speed, reload, errors
$M calibrate --wait; ok "$($M position)" "300,100" "calibrate ends at home"
$M ircut night; ok "$?" "0" "ircut"
$M status --json | grep -q '"caps":\[[^]]*"ircut"' && echo "ok   caps list ircut" || { echo "FAIL caps ircut"; fails=$((fails + 1)); }
$M speed 100 pan; $M status --json | grep -q '"speed_pan":100' && echo "ok   speed" || { echo "FAIL speed"; fails=$((fails + 1)); }
$M speed 99999 2>/dev/null; ok "$?" "1" "speed out of range"
# an error reply names this request's fault, not an earlier one
r=$(python3 -c "
import socket
s=socket.socket(socket.AF_UNIX); s.connect('$T/sock')
s.send(b'{\"cmd\":\"speed\",\"speed\":99999}\n'); s.recv(300)
s.send(b'{\"cmd\":\"goto\"}\n'); print(s.recv(300).decode().strip())
s.send(b'{\"cmd\":\"speed\",\"speed\":300,\"axis\":\"roll\"}\n'); print(s.recv(300).decode().strip())")
ok "$r" '{"status":"error","error":"goto needs x or y"}
{"status":"error","error":"axis must be pan, tilt or both"}' "error text is not stale"
sed -i 's/"steps_pan": *1000/"steps_pan": 1200/' "$T/thingino.json"; $M reload >/dev/null; $M status --json | grep -q '"steps_pan":1200' && echo "ok   reload" || { echo "FAIL reload"; fails=$((fails + 1)); }
printf 'not json\n{"cmd":"bogus"}\n' | python3 -c "
import socket,sys
s=socket.socket(socket.AF_UNIX); s.connect('$T/sock'); s.send(sys.stdin.buffer.read()); import time; time.sleep(0.2); print(s.recv(300).decode())" >"$T/bad"
grep -q 'malformed' "$T/bad" && grep -q 'unknown command' "$T/bad" && echo "ok   protocol errors" || { echo "FAIL protocol errors"; cat "$T/bad"; fails=$((fails + 1)); }
$M frobnicate 2>/dev/null; ok "$?" "2" "usage error"
# a preset list longer than 2 KiB arrives whole
python3 - "$T/thingino.json" <<'PY'
import json,sys
c=json.load(open(sys.argv[1]))
c["motors"]["presets"]=[{"id":i,"description":"Preset number %d near the garden gate" % i,"x":i*10,"y":50} for i in range(40)]
json.dump(c,open(sys.argv[1],"w"))
PY
ok "$($M preset list | wc -l)" "40" "40 presets listed"
kill $DPID; wait $DPID 2>/dev/null; ok "$(ls $T/sock 2>/dev/null)" "" "socket removed on exit"
$M status >/dev/null 2>&1; ok "$?" "3" "no daemon = exit 3"
# flips from the streamer config (opt-in), a pushed view wins over a reload
printf 'image.hflip                  = 1\nimage.vflip = 0\n' >"$T/timps.conf"
sed -i 's/"driver": *"sim"/"driver":"sim","flip_from_config":true/' "$T/thingino.json"
MOTORS_TIMPS_CONF=$T/timps.conf MOTORS_PRUDYNT_JSON=$T/none.json ./motors-daemon-sim -c "$T/thingino.json" -s "$T/sock" -P "$T/pid" 2>>"$T/log" &
DPID=$!
i=0; while [ ! -S "$T/sock" ] && [ $i -lt 50 ]; do sleep 0.1; i=$((i + 1)); done
ok "$($M view)" "hflip=1 vflip=0" "flip from timps.conf"
$M view --hflip 0 >/dev/null; $M reload >/dev/null
ok "$($M view)" "hflip=0 vflip=0" "a pushed view survives a reload"
kill $DPID; wait $DPID 2>/dev/null
# a plain view query does not count as a push
MOTORS_TIMPS_CONF=$T/timps.conf MOTORS_PRUDYNT_JSON=$T/none.json ./motors-daemon-sim -c "$T/thingino.json" -s "$T/sock" -P "$T/pid" 2>>"$T/log" &
DPID=$!
i=0; while [ ! -S "$T/sock" ] && [ $i -lt 50 ]; do sleep 0.1; i=$((i + 1)); done
$M view >/dev/null
printf 'image.hflip = 0\nimage.vflip = 1\nimage.hflip_extra = 1\n' >"$T/timps.conf"
$M reload >/dev/null
ok "$($M view)" "hflip=0 vflip=1" "a view query does not block config flips"
kill $DPID; wait $DPID 2>/dev/null
if grep -E "Sanitizer|runtime error" "$T/log" >/dev/null 2>&1; then
	echo "FAIL sanitizer report:"; cat "$T/log"; fails=$((fails + 1))
fi
echo "e2e: $fails failed"
exit $fails
