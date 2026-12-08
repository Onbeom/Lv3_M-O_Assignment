#!/bin/bash
# T7: P0 pre-launch check (reads only). Cases: live old PID / port held (fuser and /proc fallback) / respawn / clean.
H=$(cd "$(dirname "$0")" && pwd); C=$H/../pi/recover_check_v3r4.sh; D=$H/out_t7; rm -rf $D; mkdir -p $D; cd $D
R=$(cd $H/../../.. && pwd); LAUNCH=$R/artifacts/r6_capture_overlay_v3r4/src/p3_capture_bringup/launch/capture_robot.launch.py
python3 -c "import os,pty,time;m,s=pty.openpty();os.symlink(os.ttyname(s),'port');open('port.ready','w');time.sleep(60)" & HP=$!   # holder keeps the slave open
for i in $(seq 30); do [ -e port.ready ] && break; sleep .1; done
sleep 30 & echo $! > live.pid
echo 999999 > dead.pid
printf "Node(package='x', executable='y', respawn=True)\n" > respawn.launch.py
res(){ out=$("$@" 2>&1); rc=$?; echo "{\"case\": \"$CASE\", \"rc\": $rc, \"out\": $(printf '%s' "$out" | python3 -c 'import json,sys;print(json.dumps(sys.stdin.read()))')}"; }
CASE=live_pid res $C live.pid port $LAUNCH
CASE=port_held_fuser res $C dead.pid port $LAUNCH
CASE=port_held_proc P3_NO_FUSER=1 res env P3_NO_FUSER=1 $C dead.pid port $LAUNCH
CASE=respawn res $C dead.pid port respawn.launch.py
kill $HP 2>/dev/null; wait $HP 2>/dev/null; python3 -c "import os,pty;m,s=pty.openpty();os.unlink('port') if os.path.lexists('port') else None;os.symlink(os.ttyname(s),'port_free');print(os.ttyname(s))" > /dev/null
python3 -c "import os,pty,time;m,s=pty.openpty();os.symlink(os.ttyname(s),'port2');os.close(s);open('port2.ready','w');time.sleep(60)" & HP2=$!   # slave closed: nobody holds it
for i in $(seq 30); do [ -e port2.ready ] && break; sleep .1; done
CASE=clean res $C dead.pid port2 $LAUNCH
CASE=clean_proc res env P3_NO_FUSER=1 $C dead.pid port2 $LAUNCH
# Codex R4-D (12-08) negative cases: input missing / check tool failure must NOT pass
echo not-a-pid > bad.pid; : > empty.pid
mkdir -p fakebin; printf '#!/bin/sh\necho "fuser: cannot stat" >&2\nexit 2\n' > fakebin/fuser; chmod +x fakebin/fuser
CASE=no_launch_arg res $C dead.pid port2
CASE=missing_launch res $C dead.pid port2 $D/does_not_exist.launch.py
CASE=bad_pid res $C bad.pid port2 $LAUNCH
CASE=empty_pid res $C empty.pid port2 $LAUNCH
CASE=fuser_error res env PATH=$D/fakebin:$PATH $C dead.pid port2 $LAUNCH
CASE=explicit_no_pid res $C - port2 $LAUNCH
kill %2 2>/dev/null; kill $HP2 2>/dev/null; wait 2>/dev/null
