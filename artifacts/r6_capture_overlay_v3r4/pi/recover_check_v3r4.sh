#!/bin/bash
# ARM-SMOOTH R4 P0 (v3r4, Lv3 12-08; Codex R4-D 12-08): run BEFORE a new capture launch after a bus lock / crash.
# Reads only, sends nothing, starts nothing, kills nothing.
# usage: recover_check_v3r4.sh <old_pid_file|-> <opencr_port> <launch_file> [launch_file...]
#  1) the old PID recorded in <old_pid_file> must be gone (/proc/<pid>); no name search, nothing is killed.
#     The file must hold exactly one decimal PID ("-" = no previous process recorded, said explicitly).
#  2) nobody may hold <opencr_port>: fuser when installed, else /proc/*/fd (Lv3 S1: Pi may lack psmisc).
#     "nobody found" and "could not check" are different: a fuser error (exit >1 or any stderr except the
#     no-match case) or a /proc scan error refuses. Unreadable /proc/<pid>/fd of OTHER users is a visibility limit
#     (counted and printed, not an error: needs root).
#  3) every given launch file must exist and be readable, and must not contain "respawn". Pass the launch files
#     that are actually started (the wrapper launch AND every included launch file).
# exit 0 = all pass (prints PASS), 1 = refused (prints each reason), 2 = usage error. Each line: ok|REFUSE|LIMIT.
FAIL=0; say(){ echo "$1"; }
if [ $# -lt 3 ]; then say "REFUSE usage: $0 <old_pid_file|-> <opencr_port> <launch_file>..."; say REFUSED; exit 2; fi
PIDF=$1; PORT=$2; shift 2
# 1) old PID
if [ "$PIDF" = "-" ]; then
  say "ok old PID: none recorded (explicit -)"
elif [ ! -f "$PIDF" ] || [ ! -r "$PIDF" ]; then
  say "REFUSE pid file missing/unreadable: $PIDF"; FAIL=1
else
  P=$(tr -d ' \t\r\n' < "$PIDF")
  if ! [[ "$P" =~ ^[1-9][0-9]{0,9}$ ]]; then say "REFUSE pid file content is not one PID: '$(head -c 40 "$PIDF")'"; FAIL=1
  elif [ -e "/proc/$P" ]; then say "REFUSE old PID $P still alive"; FAIL=1
  else say "ok old PID $P gone"; fi
fi
# 2) port holders
REAL=$(readlink -f -- "$PORT" 2>/dev/null)
if [ -z "$REAL" ] || [ ! -c "$REAL" ]; then
  say "REFUSE port $PORT not found as a character device"; FAIL=1
else
  if [ -z "$P3_NO_FUSER" ] && command -v fuser >/dev/null 2>&1; then
    M=fuser; ERRF=$(mktemp); H=$(LC_ALL=C fuser "$REAL" 2>"$ERRF"); RC=$?
    # fuser prints the file name (and access letters) on stderr; with no holder it exits 1 and prints nothing.
    E=$(sed -e "s#^$REAL:##" -e 's/[[:space:]]//g' "$ERRF" | tr -d 'cefFrm'); rm -f "$ERRF"
    if [ $RC -gt 1 ] || [ -n "$E" ]; then say "REFUSE port check failed (fuser rc=$RC, stderr '$E'): cannot tell"; FAIL=1; H=; CHECK_FAIL=1; fi
    LIM="fuser sees only fds this user may read"
  else
    M=/proc
    OUT=$(python3 - "$REAL" <<'PY'
import errno, os, sys
dev = os.stat(sys.argv[1]).st_rdev; held, invisible, errs = [], 0, []
try:
    pids = [p for p in os.listdir('/proc') if p.isdigit()]
except OSError as e:
    print('ERR listdir /proc %s' % e); sys.exit(0)
for pid in pids:
    try:
        fds = os.listdir('/proc/%s/fd' % pid)
    except OSError as e:
        if e.errno in (errno.EACCES, errno.EPERM): invisible += 1
        elif e.errno not in (errno.ENOENT, errno.ESRCH): errs.append('%s:%s' % (pid, e.errno))
        continue
    for fd in fds:
        try:
            st = os.stat('/proc/%s/fd/%s' % (pid, fd))
        except OSError as e:
            if e.errno in (errno.EACCES, errno.EPERM): invisible += 1
            elif e.errno != errno.ENOENT: errs.append('%s/%s:%s' % (pid, fd, e.errno))
            continue
        if os.major(st.st_rdev) == os.major(dev) and st.st_rdev == dev and (st.st_mode & 0o170000) == 0o020000:
            held.append(pid); break
print('HELD %s' % ' '.join(held)); print('INVISIBLE %d' % invisible); print('ERRORS %s' % ' '.join(errs))
PY
); RC=$?
    H=$(echo "$OUT" | sed -n 's/^HELD //p'); INV=$(echo "$OUT" | sed -n 's/^INVISIBLE //p'); ER=$(echo "$OUT" | sed -n 's/^ERRORS //p')
    if [ $RC -ne 0 ] || echo "$OUT" | grep -q '^ERR ' || [ -n "$(echo $ER)" ] || [ -z "$INV" ]; then
      say "REFUSE port check failed (/proc scan rc=$RC: $(echo "$OUT" | grep -E '^ERR|^ERRORS' | head -2 | tr '\n' ' ')): cannot tell"; FAIL=1; H=; CHECK_FAIL=1
    fi
    LIM="unreadable /proc/<pid>/fd: ${INV:-?} (other users, needs root)"
  fi
  if [ -n "$(echo $H)" ]; then say "REFUSE port $REAL held by PID(s): $(echo $H) (method $M)"; FAIL=1
  elif [ -z "$CHECK_FAIL" ]; then say "ok port $REAL: no holder found (method $M)"; say "LIMIT $LIM"; fi
fi
# 3) launch files: exist, readable, no respawn
for L in "$@"; do
  if [ ! -f "$L" ] || [ ! -r "$L" ]; then say "REFUSE launch file missing/unreadable: $L"; FAIL=1; continue; fi
  G=$(grep -n "respawn" -- "$L"); RC=$?
  if [ $RC -eq 0 ]; then say "REFUSE respawn found in $L: $(echo "$G" | head -1)"; FAIL=1
  elif [ $RC -eq 1 ]; then say "ok no respawn in $L"
  else say "REFUSE respawn check failed on $L (grep rc=$RC)"; FAIL=1; fi
done
[ $FAIL = 0 ] && say PASS || say REFUSED
exit $FAIL
