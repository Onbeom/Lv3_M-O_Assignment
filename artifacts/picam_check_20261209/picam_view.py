# Pi IMX219 -> JPEG on stdout (no file saved). Run on Pi via:  ssh pa23@pa23.local 'python3 - [--live] [--no-rot]' < picam_view.py | ffplay -f mjpeg -i -
# --live : 640x480 continuous MJPEG stream.  default: one 1640x1232 frame.  Logs go to stderr.
import fcntl, struct, os, mmap, select, sys
import numpy as np, cv2
LIVE = '--live' in sys.argv; ROT = '--no-rot' not in sys.argv
W, H = (640, 480) if LIVE else (1640, 1232)
def log(*a): print(*a, file=sys.stderr, flush=True)
sd = os.open('/dev/v4l-subdev0', os.O_RDWR)
f = bytearray(88); struct.pack_into('<II', f, 0, 1, 0); fcntl.ioctl(sd, 0xc0585604, f)
struct.pack_into('<II', f, 8, W, H); fcntl.ioctl(sd, 0xc0585605, f)
sw, sh, code = struct.unpack_from('<3I', f, 8)
BAYER = {0x300f: ('pRAA', cv2.COLOR_BayerBG2BGR), 0x300e: ('pgAA', cv2.COLOR_BayerGB2BGR),
         0x300a: ('pGAA', cv2.COLOR_BayerGR2BGR), 0x3007: ('pBAA', cv2.COLOR_BayerRG2BGR)}
pf, cvcode = BAYER[code]
def ctrl(cid, val=None):
    c = bytearray(8); struct.pack_into('<Ii', c, 0, cid, 0 if val is None else val)
    fcntl.ioctl(sd, 0xc008561c if val is not None else 0xc008561b, c); return struct.unpack_from('<i', c, 4)[0]
EXP, AG, VB = 0x00980911, 0x009e0903, 0x009e0901
fd = os.open('/dev/video6', os.O_RDWR | os.O_NONBLOCK)
v = bytearray(208); struct.pack_into('<I', v, 0, 1); fcntl.ioctl(fd, 0xc0d05604, v)
struct.pack_into('<3I', v, 8, sw, sh, struct.unpack('<I', pf.encode())[0]); struct.pack_into('<I', v, 24, 0)
fcntl.ioctl(fd, 0xc0d05605, v)
vw, vh, _, _, bpl, size = struct.unpack_from('<6I', v, 8)
log('picam', vw, vh, pf, 'live' if LIVE else 'one', 'rot180' if ROT else 'raw-orient')
rb = bytearray(20); struct.pack_into('<III', rb, 0, 4, 1, 1); fcntl.ioctl(fd, 0xc0145608, rb)
maps = []
for i in range(struct.unpack_from('<I', rb, 0)[0]):
    b = bytearray(88); struct.pack_into('<II', b, 0, i, 1); struct.pack_into('<I', b, 60, 1); fcntl.ioctl(fd, 0xc0585609, b)
    maps.append(mmap.mmap(fd, struct.unpack_from('<I', b, 72)[0], mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE,
                          offset=struct.unpack_from('<I', b, 64)[0]))
    fcntl.ioctl(fd, 0xc058560f, b)
def grab():
    r, _, _ = select.select([fd], [], [], 3.0)
    if not r: raise SystemExit('timeout: no frame (camera busy or cable?)')
    b = bytearray(88); struct.pack_into('<II', b, 0, 0, 1); struct.pack_into('<I', b, 60, 1); fcntl.ioctl(fd, 0xc0585611, b)
    i = struct.unpack_from('<I', b, 0)[0]
    a = np.frombuffer(maps[i], np.uint8, size).reshape(vh, bpl)[:, :vw * 5 // 4].reshape(vh, vw // 4, 5).astype(np.uint16)
    fcntl.ioctl(fd, 0xc058560f, b)
    px = np.empty((vh, vw // 4, 4), np.uint16)
    for j in range(4): px[..., j] = (a[..., j] << 2) | ((a[..., 4] >> (2 * j)) & 3)
    return px.reshape(vh, vw)
exp_max = 1759 if not LIVE else max(4, vh + ctrl(VB) - 4)
exp, ag = ctrl(EXP), ctrl(AG); wb = None; out = sys.stdout.buffer
def ae(m):  # simple auto exposure toward mean 200 (10-bit above black)
    global exp, ag
    tgt = exp * (256 / (256 - ag)) * 200.0 / max(m, 1.0)   # total exposure = lines * analogue gain
    if tgt <= exp_max: exp, ag = int(max(4, tgt)), 0
    else: exp = exp_max; ag = int(min(232, 256 - 256 / min(tgt / exp_max, 10.0)))
    ctrl(EXP, exp); ctrl(AG, ag)
fcntl.ioctl(fd, 0x40045612, struct.pack('<I', 1))
try:
    n = 0
    while True:
        raw = grab(); n += 1; m = float(raw[::8, ::8].mean()) - 64
        if not 140 <= m <= 280 and n % 3 == 0: ae(m)
        if not LIVE and (n < 6 or not 100 <= m <= 320) and n < 40: continue
        img = (np.clip(raw.astype(np.float32) - 64, 0, None) * (65535 / 959)).astype(np.uint16)
        bgr = cv2.cvtColor(img, cvcode).astype(np.float32) / 65535
        g = bgr[::8, ::8].reshape(-1, 3).mean(0); g = g.mean() / np.maximum(g, 1e-6)
        wb = g if wb is None else .9 * wb + .1 * g
        bgr = np.clip(bgr * wb / max(np.percentile(bgr[::4, ::4], 99), 1e-6), 0, 1) ** (1 / 2.2)
        u8 = (bgr * 255).astype(np.uint8)
        if ROT: u8 = cv2.rotate(u8, cv2.ROTATE_180)
        ok, jpg = cv2.imencode('.jpg', u8, [cv2.IMWRITE_JPEG_QUALITY, 85])
        out.write(jpg.tobytes()); out.flush()
        if not LIVE: log('exp', exp, 'again', ag, 'mean', round(m, 1)); break
except (BrokenPipeError, KeyboardInterrupt):
    pass
finally:
    try: fcntl.ioctl(fd, 0x40045613, struct.pack('<I', 1))
    except OSError: pass
