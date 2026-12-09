# Pi IMX219 one-shot capture via raw V4L2 (no libcamera). Saves to /dev/shm/picam/.
import fcntl, struct, os, mmap, select, sys, time, json
import numpy as np, cv2
W, H = 1640, 1232
OUT = '/dev/shm/picam'; os.makedirs(OUT, exist_ok=True)
sd = os.open('/dev/v4l-subdev0', os.O_RDWR)
f = bytearray(88); struct.pack_into('<II', f, 0, 1, 0); fcntl.ioctl(sd, 0xc0585604, f)
code = struct.unpack_from('<I', f, 16)[0]
print('sensor fmt before', struct.unpack_from('<3I', f, 8), hex(code))
struct.pack_into('<II', f, 8, W, H); fcntl.ioctl(sd, 0xc0585605, f)
sw, sh, code = struct.unpack_from('<3I', f, 8); print('sensor fmt set', sw, sh, hex(code))
BAYER = {0x300f: ('pRAA', 'RGGB'), 0x300e: ('pgAA', 'GRBG'), 0x300a: ('pGAA', 'GBRG'), 0x3007: ('pBAA', 'BGGR')}
pf, order = BAYER[code]
def ctrl(cid, val=None):
    c = bytearray(8); struct.pack_into('<Ii', c, 0, cid, 0 if val is None else val)
    fcntl.ioctl(sd, 0xc008561c if val is not None else 0xc008561b, c); return struct.unpack_from('<i', c, 4)[0]
EXP, AG = 0x00980911, 0x009e0903
print('exposure', ctrl(EXP), 'again', ctrl(AG))
fd = os.open('/dev/video6', os.O_RDWR | os.O_NONBLOCK)
v = bytearray(208); struct.pack_into('<I', v, 0, 1); fcntl.ioctl(fd, 0xc0d05604, v)
struct.pack_into('<3I', v, 8, sw, sh, struct.unpack('<I', pf.encode())[0]); struct.pack_into('<I', v, 24, 0)
fcntl.ioctl(fd, 0xc0d05605, v)
vw, vh, vpf, _, bpl, size = struct.unpack_from('<6I', v, 8); print('video fmt', vw, vh, struct.pack('<I', vpf), bpl, size)
rb = bytearray(20); struct.pack_into('<III', rb, 0, 4, 1, 1); fcntl.ioctl(fd, 0xc0145608, rb)
n = struct.unpack_from('<I', rb, 0)[0]; maps = []
for i in range(n):
    b = bytearray(88); struct.pack_into('<II', b, 0, i, 1); struct.pack_into('<I', b, 60, 1); fcntl.ioctl(fd, 0xc0585609, b)
    off = struct.unpack_from('<I', b, 64)[0]; ln = struct.unpack_from('<I', b, 72)[0]
    maps.append(mmap.mmap(fd, ln, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=off)); fcntl.ioctl(fd, 0xc058560f, b)
fcntl.ioctl(fd, 0x40045612, struct.pack('<I', 1))
def grab(skip):
    last = None
    for k in range(skip + 1):
        r, _, _ = select.select([fd], [], [], 3.0)
        if not r: raise SystemExit('timeout: no frame')
        b = bytearray(88); struct.pack_into('<II', b, 0, 0, 1); struct.pack_into('<I', b, 60, 1); fcntl.ioctl(fd, 0xc0585611, b)
        i = struct.unpack_from('<I', b, 0)[0]; used = struct.unpack_from('<I', b, 8)[0]
        last = bytes(maps[i][:size]); fcntl.ioctl(fd, 0xc058560f, b)
    a = np.frombuffer(last, np.uint8).reshape(vh, bpl)[:, :vw * 5 // 4].reshape(vh, vw // 4, 5).astype(np.uint16)
    px = np.empty((vh, vw // 4, 4), np.uint16)
    for j in range(4): px[..., j] = (a[..., j] << 2) | ((a[..., 4] >> (2 * j)) & 3)
    return px.reshape(vh, vw)
try:
    exp, ag = ctrl(EXP), ctrl(AG); log = []
    for it in range(6):
        raw = grab(6); m = float(np.mean(raw)) - 64; log.append((exp, ag, round(m, 1)))
        if 120 <= m <= 320: break
        tgt = exp * 200.0 / max(m, 1.0)
        mx = 1759
        if tgt <= mx: exp = int(max(4, tgt))
        else:
            exp = mx; need = tgt / mx; ag = int(min(232, 256 - 256 / min(need, 10.0)))
        ctrl(EXP, exp); ctrl(AG, ag)
    print('ae log', log)
finally:
    fcntl.ioctl(fd, 0x40045613, struct.pack('<I', 1))
r = np.clip(raw.astype(np.float32) - 64, 0, None) / (1023 - 64)
img = (r * 65535).astype(np.uint16)
codemap = {'RGGB': cv2.COLOR_BayerBG2BGR, 'GRBG': cv2.COLOR_BayerGB2BGR, 'GBRG': cv2.COLOR_BayerGR2BGR, 'BGGR': cv2.COLOR_BayerRG2BGR}
bgr = cv2.cvtColor(img, codemap[order]).astype(np.float32) / 65535
g = bgr.reshape(-1, 3).mean(0); bgr = bgr * (g.mean() / np.maximum(g, 1e-6))  # gray-world WB
bgr = np.clip(bgr / max(np.percentile(bgr, 99), 1e-6), 0, 1) ** (1 / 2.2)
ts = time.strftime('%y%m%d%H%M')
cv2.imwrite(f'{OUT}/picam_{ts}.jpg', (bgr * 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 92])
np.save(f'{OUT}/picam_{ts}_raw10.npy', raw)
json.dump(dict(sensor='imx219', w=vw, h=vh, order=order, exposure_lines=exp, again_code=ag, ae_log=log, note='no ISP: black 64, gray-world WB, gamma 2.2'), open(f'{OUT}/picam_{ts}.json', 'w'))
print('saved', f'{OUT}/picam_{ts}.jpg')
