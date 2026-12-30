"""Camera calibration files: schema, validation and a 'may I trust this?' gate (pure Python).
status values: SIMULATION (generated from config/simulation.yaml), UNCALIBRATED (template), FACTORY_ONLY (device factory intrinsics read, not verified),
VERIFIED (own calibration/verification done, rms below threshold). Level 4 (VIO) must refuse anything but SIMULATION (in sim) or VERIFIED."""
import yaml

STREAMS = ('depth', 'color', 'infra1', 'infra2')
STATUSES = ('SIMULATION', 'UNCALIBRATED', 'FACTORY_ONLY', 'VERIFIED')


def load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def validate(c):
    """Return a list of problems (empty = structurally valid)."""
    p = []
    for k in ('camera', 'status', 'serial_no', 'depth_scale', 'streams', 'imu'):
        if k not in c:
            p.append('missing key: ' + k)
    if p:
        return p
    if c['status'] not in STATUSES:
        p.append('bad status %r' % c['status'])
    if not (c['depth_scale'] and c['depth_scale'] > 0):
        p.append('depth_scale must be > 0 (metres per depth unit)')
    for s in STREAMS:
        st = c['streams'].get(s)
        if st is None:
            p.append('missing stream ' + s)
            continue
        for k in ('width', 'height', 'fx', 'fy', 'cx', 'cy', 'source'):
            if k not in st:
                p.append('%s: missing %s' % (s, k))
        if all(k in st for k in ('fx', 'fy', 'width', 'height')) and st['fx'] is not None:
            if st['fx'] <= 0 or st['fy'] <= 0:
                p.append('%s: non-positive focal length' % s)
            if not (0 < st['cx'] < st['width'] and 0 < st['cy'] < st['height']):
                p.append('%s: principal point outside the image' % s)
    if c['status'] == 'VERIFIED':
        for s in STREAMS:
            if c['streams'][s].get('rms_px') is None:
                p.append('VERIFIED but %s has no rms_px' % s)
        if not c.get('serial_no'):
            p.append('VERIFIED but serial_no empty')
    return p


def trusted_for_vio(c, simulation=False):
    """(ok, why). Real-hardware VIO must never start on a template or unverified calibration."""
    if validate(c):
        return False, 'invalid calibration file: ' + '; '.join(validate(c))
    st = c['status']
    if st == 'SIMULATION':
        return (True, 'simulation calibration') if simulation else (False, 'SIMULATION calibration must not be used on hardware')
    if st == 'VERIFIED':
        if c['imu'].get('status') not in ('VERIFIED',):
            return False, 'camera VERIFIED but IMU/extrinsic calibration is %s' % c['imu'].get('status')
        return True, 'verified'
    return False, 'calibration status %s is not trusted for VIO' % st
