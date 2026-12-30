"""USB bandwidth budget for the RealSense D435i streams (pure Python). All capacities are PLANNING ASSUMPTIONS, to be replaced by measurements
on the real Radxa Q6A (its USB 3 port count / controller sharing is UNVERIFIED).
Bytes on the wire (UVC): Z16 depth = 2 B/px, Y8 infrared = 1 B/px, colour is carried as YUYV = 2 B/px even if the ROS image is RGB8, IMU is negligible."""
BYTES_PER_PIXEL = {'Z16': 2, 'Y8': 1, 'YUYV': 2, 'RGB8': 2, 'UYVY': 2, 'BGR8': 2}     # RGB8/BGR8 are converted from YUYV on the host
IMU_BYTES_PER_S = 32 * 400                                                       # ~400 accel+gyro samples/s x 32 B (generous)
CAPACITY_MBPS = {                                                                  # MB/s usable per controller [ASSUMED planning limits]
    'usb3': 320.0,                                                                # ~80 % of a ~400 MB/s sustained USB 3.0 bulk/iso estimate
    'usb2': 28.0,                                                                 # ~80 % of ~35 MB/s
}


def stream_bytes_per_s(width, height, fps, fmt):
    return width * height * fps * BYTES_PER_PIXEL[fmt]


def camera_bandwidth(streams):
    """streams: iterable of dicts {name,enabled,width,height,fps,format}. Returns (total MB/s, per-stream dict)."""
    per = {}
    for s in streams:
        if s.get('enabled', True):
            per[s['name']] = stream_bytes_per_s(s['width'], s['height'], s['fps'], s['format']) / 1e6
    if per:
        per['imu'] = IMU_BYTES_PER_S / 1e6
    return sum(per.values()), per


def check_budget(camera_totals, link='usb3', shared=True):
    """camera_totals: {camera: MB/s}. shared=True means all cameras sit on ONE controller (worst case). Returns (ok, message)."""
    cap = CAPACITY_MBPS[link]
    if shared:
        tot = sum(camera_totals.values())
        return tot <= cap, 'total %.1f MB/s on one %s controller (limit %.0f MB/s)' % (tot, link, cap)
    bad = {k: v for k, v in camera_totals.items() if v > cap}
    return not bad, 'per-controller: ' + ', '.join('%s %.1f/%.0f MB/s' % (k, v, cap) for k, v in camera_totals.items())
