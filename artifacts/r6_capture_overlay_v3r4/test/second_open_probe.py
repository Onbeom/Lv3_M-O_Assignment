"""T6: a second opener of the same port while the plugin holds it: plain open (TIOCEXCL -> EBUSY for non-root) and flock."""
import errno, fcntl, json, os, sys
link = sys.argv[1]; r = dict(uid=os.getuid())
try:
    fd = os.open(link, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK); r['open'] = 'ok'
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB); r['flock'] = 'ok'
    except OSError as e:
        r['flock'] = errno.errorcode.get(e.errno, str(e.errno))
    os.close(fd)
except OSError as e:
    r['open'] = errno.errorcode.get(e.errno, str(e.errno))
print(json.dumps(r))
