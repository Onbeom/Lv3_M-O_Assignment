import fcntl, struct, os, sys
fd = os.open('/dev/video6', os.O_RDWR)
def fourcc(v): return struct.pack('<I', v).decode('latin1')
# QUERYCAP 104 bytes
b = bytearray(104); fcntl.ioctl(fd, 0x80685600, b)
print('driver', b[0:16].rstrip(b'\0'), 'card', b[16:48].rstrip(b'\0'), 'caps', hex(struct.unpack_from('<I', b, 84)[0]), 'devcaps', hex(struct.unpack_from('<I', b, 88)[0]))
i = 0
while True:
    d = bytearray(64); struct.pack_into('<II', d, 0, i, 1)
    try: fcntl.ioctl(fd, 0xc0405602, d)
    except OSError: break
    print('fmt', i, fourcc(struct.unpack_from('<I', d, 44)[0]), d[12:44].rstrip(b'\0'), 'mbus', hex(struct.unpack_from('<I', d, 48)[0])); i += 1
f = bytearray(208); struct.pack_into('<I', f, 0, 1); fcntl.ioctl(fd, 0xc0d05604, f)
w, h, pf, field, bpl, size = struct.unpack_from('<6I', f, 8)
print('cur', w, h, fourcc(pf), bpl, size)
print([p for p in os.listdir('/dev') if p.startswith('v4l-subdev')])
