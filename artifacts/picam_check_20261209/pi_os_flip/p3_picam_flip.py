#!/usr/bin/python3
# Set IMX219 sensor HFLIP/VFLIP from the device-tree mounting rotation (180 -> both on, 0 -> both off).
# Called by udev (99-p3-picam-flip.rules) when the sensor subdev appears; can also be run by hand.
import fcntl, struct, os, sys
dev = sys.argv[1] if len(sys.argv) > 1 else '/dev/v4l-subdev0'
fd = os.open(dev, os.O_RDWR)
def ctrl(cid, val=None):
    c = bytearray(8); struct.pack_into('<Ii', c, 0, cid, 0 if val is None else val)
    fcntl.ioctl(fd, 0xc008561c if val is not None else 0xc008561b, c); return struct.unpack_from('<i', c, 4)[0]
ROTATION, HFLIP, VFLIP = 0x009a0923, 0x00980914, 0x00980915
rot = ctrl(ROTATION); on = 1 if rot == 180 else 0
ctrl(HFLIP, on); ctrl(VFLIP, on)
print(f'p3_picam_flip {dev}: rotation={rot} hflip={ctrl(HFLIP)} vflip={ctrl(VFLIP)}', file=sys.stderr)
