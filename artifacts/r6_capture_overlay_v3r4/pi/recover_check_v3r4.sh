#!/bin/bash
# ARM-SMOOTH R4 P0 (v3r4, Lv3 12-08): run BEFORE a new capture launch after a bus lock / crash. Reads only, sends nothing.
# usage: recover_check_v3r4.sh <old_pid_file|-> <opencr_port> <launch_file>...
#  1) the old PID recorded in <old_pid_file> must be gone (/proc/<pid>); no name search, nothing is killed
#  2) nobody may hold <opencr_port>: fuser when installed, else /proc/*/fd readlink (Lv3 S1: Pi may lack psmisc).
#     Limit: /proc/<pid>/fd of other users is unreadable without root -> such holders are invisible (reported as limit).
#  3) the launch files must not set respawn
# exit 0 = all pass (print PASS), 1 = refused (print each reason). Does not start anything.
PIDF=$1; PORT=$2; shift 2; FAIL=0
say(){ echo "$1"; }
if [ "$PIDF" != "-" ]; then
  if [ ! -r "$PIDF" ]; then say "REFUSE pid file unreadable: $PIDF"; FAIL=1
  else P=$(tr -dc 0-9 < "$PIDF"); if [ -n "$P" ] && [ -d /proc/$P ]; then say "REFUSE old PID $P still alive"; FAIL=1; else say "ok old PID ${P:-none} gone"; fi; fi
fi
REAL=$(readlink -f "$PORT" 2>/dev/null)
if [ -z "$REAL" ] || [ ! -e "$REAL" ]; then say "REFUSE port $PORT not found"; FAIL=1
else
  if [ -z "$P3_NO_FUSER" ] && command -v fuser >/dev/null 2>&1; then
    H=$(fuser "$REAL" 2>/dev/null | tr -s ' '); M=fuser
  else
    M=/proc
    H=$(python3 - "$REAL" <<'PY'
import os, sys
t = sys.argv[1]; out = []
for pid in filter(str.isdigit, os.listdir('/proc')):
    try:
        if any(os.path.realpath('/proc/%s/fd/%s' % (pid, fd)) == t for fd in os.listdir('/proc/%s/fd' % pid)):
            out.append(pid)
    except OSError:
        continue
print(' '.join(out))
PY
)
  fi
  if [ -n "$(echo $H)" ]; then say "REFUSE port $REAL held by PID(s):$H (method $M)"; FAIL=1; else say "ok port $REAL free (method $M; other users' fds unreadable without root)"; fi
fi
for L in "$@"; do
  if grep -n "respawn" "$L" >/dev/null 2>&1; then say "REFUSE respawn found in $L: $(grep -n respawn "$L" | head -1)"; FAIL=1; else say "ok no respawn in $L"; fi
done
[ $FAIL = 0 ] && say PASS || say REFUSED
exit $FAIL
