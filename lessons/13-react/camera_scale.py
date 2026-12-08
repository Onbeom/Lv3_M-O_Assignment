"""Lv3 CAMERA-640x360-01 C2: pixel constants written for the 640x480 wrist D435 colour stream, carried to the live
camera_info. One rule (Lv3 condition 4): s = K[0] / 605.850769 (measured 640x480 fx).
  length (pixel distance)  round(c * s)
  count  (pixel area)      round(c * s * s)
  position (u, v)          through the reference K: u' = (u - 324.365814) * s + K[2], v' = (v - 245.139175) * s + K[5]
Corner convention (x' = .75 x + 80 for 640x360). With the reference K (640x480) every helper returns its input unchanged,
so 640x480 behaviour is byte-identical (R1). Missing camera_info, a size that does not fit K, or a scale outside the two
known modes is refused (fail-closed): CameraScaleError.
"""
REF_FX, REF_CX, REF_CY = 605.850769, 324.365814, 245.139175
KNOWN = {(640, 480): 1.0, (640, 360): 0.75}   # image size -> expected s (+-2 %)


class CameraScaleError(ValueError):
    pass


def scale(K, W, H):
    """K (9 list, row-major) and the image size -> s. Raises CameraScaleError (fail-closed)."""
    if K is None or len(K) != 9 or W is None or H is None:
        raise CameraScaleError('camera_info (K, width, height) missing')
    W, H = int(W), int(H)
    if (W, H) not in KNOWN:
        raise CameraScaleError(f'image {W}x{H} is not a reviewed mode {sorted(KNOWN)}')
    fx, cx, cy = float(K[0]), float(K[2]), float(K[5])
    if fx <= 0:
        raise CameraScaleError(f'fx {fx} invalid')
    s = fx / REF_FX
    if abs(s / KNOWN[(W, H)] - 1) > 0.02:
        raise CameraScaleError(f'fx {fx:.2f} does not fit a {W}x{H} image (s {s:.4f}, expected {KNOWN[(W, H)]})')
    if abs(cx - W / 2) > 20 or abs(cy - H / 2) > 20:
        raise CameraScaleError(f'principal point ({cx:.1f},{cy:.1f}) does not fit a {W}x{H} image')
    return s


def _ref(K):
    return abs(float(K[0]) - REF_FX) < 1e-3 and abs(float(K[2]) - REF_CX) < 1e-3 and abs(float(K[5]) - REF_CY) < 1e-3


def length(c, K, W, H):
    s = scale(K, W, H)
    return c if _ref(K) else int(round(c * s))


def count(c, K, W, H):
    s = scale(K, W, H)
    return c if _ref(K) else int(round(c * s * s))


def point(u, v, K, W, H):
    s = scale(K, W, H)
    if _ref(K):
        return u, v
    return (u - REF_CX) * s + float(K[2]), (v - REF_CY) * s + float(K[5])


def box(b, K, W, H):
    """(x0, y0, x1, y1) corners -> moved corners, clipped to the image."""
    if _ref(K):
        scale(K, W, H)
        return b
    x0, y0 = point(b[0], b[1], K, W, H)
    x1, y1 = point(b[2], b[3], K, W, H)
    return (max(0.0, x0), max(0.0, y0), min(float(W), x1), min(float(H), y1))
