"""Camera health state machine (pure Python, injectable time => fully unit-testable; no ROS imports).

One CameraHealthMonitor per camera, so the front and rear cameras are judged independently.
Time `now` is the node clock (simulation time in simulation). Header stamps are the SENSOR stamps and are never modified.

States: STARTING, OK, DEGRADED, STALE, LOST, RECOVERING (see drone_three_interfaces/msg/CameraHealth.msg for their meaning).
Design rules:
  * silence is never OK: a required stream with no frames is STALE then LOST (and never-started is LOST after startup_timeout);
  * after STALE/LOST the camera must be RECOVERING for recovery_hold_s of uninterrupted data before it is OK again;
  * data flowing with reduced quality is DEGRADED (never OK) and says why;
  * missing depth content (lens covered, glass, saturation) is flagged through valid_depth_fraction, not assumed fine.
"""
import collections
import math
from dataclasses import dataclass, field

STARTING, OK, DEGRADED, STALE, LOST, RECOVERING = range(6)
STATE_NAMES = {STARTING: 'STARTING', OK: 'OK', DEGRADED: 'DEGRADED', STALE: 'STALE', LOST: 'LOST', RECOVERING: 'RECOVERING'}

DEFAULTS = dict(
    color_fps=30.0, depth_fps=30.0, imu_hz=200.0,
    stale_timeout_s=0.5, lost_timeout_s=2.0, startup_timeout_s=8.0, recovery_hold_s=2.0,
    min_fps_ratio=0.8, drop_window_s=5.0, max_drops_in_window=3, fps_window_s=2.0,
    min_valid_depth_fraction=0.05, max_sync_skew_s=0.02,
    max_latency_diff_s=0.05,
    max_stamp_future_s=0.1, max_stamp_age_s=1.0, anomaly_window_s=5.0,
    imu_required=False,
    require_pairs=False, pair_timeout_s=1.0,      # node sets require_pairs: both streams flowing but no matched colour/depth pair => not synchronised
)


@dataclass
class StreamStats:
    name: str
    expected_hz: float
    first_recv: float = None
    last_recv: float = None
    last_stamp: float = None
    dropped: int = 0
    anomalies: int = 0
    recv: collections.deque = field(default_factory=lambda: collections.deque(maxlen=2000))
    lat: collections.deque = field(default_factory=lambda: collections.deque(maxlen=2000))             # (time, recv_time - stamp)
    drop_events: collections.deque = field(default_factory=lambda: collections.deque(maxlen=500))      # (time, count)
    anomaly_events: collections.deque = field(default_factory=lambda: collections.deque(maxlen=500))

    def on_frame(self, now, stamp, cfg):
        """Register a frame received at clock time `now` carrying sensor stamp `stamp` (both in seconds)."""
        if self.last_stamp is not None:
            if stamp < self.last_stamp:
                self._anomaly(now)                                         # non-monotonic stamp
            else:
                gap, period = stamp - self.last_stamp, 1.0 / self.expected_hz
                if gap > 1.5 * period:
                    n = max(int(round(gap / period)) - 1, 1)
                    self.dropped += n                                      # cumulative count of missing frames
                    if gap <= cfg['stale_timeout_s']:
                        self.drop_events.append((now, n))                   # short gap = dropped frames (degrades quality)
                    # a gap longer than stale_timeout is an OUTAGE: already reported as STALE/LOST + recovery hold, so it must not
                    # also keep the camera DEGRADED for the whole drop window afterwards
        if stamp > now + cfg['max_stamp_future_s'] or now - stamp > cfg['max_stamp_age_s']:
            self._anomaly(now)                                             # from the future / implausibly old
        self.last_stamp = stamp if self.last_stamp is None or stamp >= self.last_stamp else self.last_stamp
        if self.first_recv is None:
            self.first_recv = now
        self.last_recv = now
        self.recv.append(now)
        self.lat.append((now, now - stamp))

    def _anomaly(self, now):
        self.anomalies += 1
        self.anomaly_events.append(now)

    def age(self, now):
        return math.inf if self.last_recv is None else max(now - self.last_recv, 0.0)

    def rate(self, now, window):
        pts = [t for t in self.recv if now - t <= window]
        if len(pts) < 2:
            return 0.0
        return (len(pts) - 1) / max(pts[-1] - pts[0], 1e-9)

    def latency(self, now, window):
        """Median (arrival - stamp) over the window, or None if fewer than 5 samples."""
        v = sorted(l for t, l in self.lat if now - t <= window)
        return v[len(v) // 2] if len(v) >= 5 else None

    def recent(self, events, now, window, weighted=False):
        return sum((e[1] if weighted else 1) for e in events if now - (e[0] if weighted else e) <= window)


@dataclass
class HealthReport:
    state: int
    reason: str
    color_ok: bool
    depth_ok: bool
    imu_ok: bool
    imu_required: bool
    color_fps: float
    depth_fps: float
    imu_hz: float
    color_age: float
    depth_age: float
    imu_age: float
    color_dropped: int
    depth_dropped: int
    drops_in_window: int
    anomalies: int
    stale_events: int
    valid_depth_fraction: float
    sync_skew: float
    synced_pairs: int
    recovery_remaining: float

    @property
    def name(self):
        return STATE_NAMES[self.state]

    @property
    def data_flowing(self):
        return self.state in (OK, DEGRADED)


class CameraHealthMonitor:
    def __init__(self, cfg=None, t0=0.0):
        self.cfg = dict(DEFAULTS)
        self.cfg.update(cfg or {})
        c = self.cfg
        self.t0 = t0
        self.color = StreamStats('color', c['color_fps'])
        self.depth = StreamStats('depth', c['depth_fps'])
        self.imu = StreamStats('imu', c['imu_hz'])
        self.valid_depth = -1.0
        self.sync_skew = -1.0
        self.pairs = 0
        self.last_pair = None
        self.stale_events = 0
        self._state = STARTING
        self._recover_since = None
        self._was_flowing = False

    # ---- inputs ----
    def on_color(self, now, stamp):
        self.color.on_frame(now, stamp, self.cfg)

    def on_depth(self, now, stamp, valid_fraction=None):
        self.depth.on_frame(now, stamp, self.cfg)
        if valid_fraction is not None:
            self.valid_depth = float(valid_fraction)

    def on_imu(self, now, stamp):
        self.imu.on_frame(now, stamp, self.cfg)

    def on_pair(self, skew, now=None):
        self.sync_skew = float(skew)
        self.pairs += 1
        if now is not None:
            self.last_pair = now

    # ---- evaluation ----
    def evaluate(self, now):
        c = self.cfg
        required = [self.color, self.depth] + ([self.imu] if c['imu_required'] else [])
        ages = [s.age(now) for s in required]
        never = [s.name for s in required if s.last_recv is None]
        worst = max(ages)
        reasons = []
        state = None

        if never and now - self.t0 <= c['startup_timeout_s']:
            state = STARTING
            reasons.append('waiting for first frames: ' + ','.join(never))
        elif never:
            state = LOST
            reasons.append('no frames since start: ' + ','.join(never))
        elif worst > c['lost_timeout_s']:
            state = LOST
            reasons.append('silent > %.1f s: %s' % (c['lost_timeout_s'], ','.join(s.name for s, a in zip(required, ages) if a > c['lost_timeout_s'])))
        elif worst > c['stale_timeout_s']:
            state = STALE
            reasons.append('stale > %.2f s: %s' % (c['stale_timeout_s'], ','.join(s.name for s, a in zip(required, ages) if a > c['stale_timeout_s'])))
        elif now - max(x.first_recv for x in required) < c['fps_window_s']:
            state = STARTING                                               # not enough observation yet to judge rates: never claim OK on two frames
            reasons.append('measuring rates (%.1f s of data so far)' % (now - max(x.first_recv for x in required)))

        if state in (STALE, LOST):
            if self._was_flowing:
                self.stale_events += 1                                      # count transitions only
            self._was_flowing = False
            self._recover_since = None
        elif state is None:
            # all required streams are fresh: quality assessment
            deg = []
            for s in (self.color, self.depth) + ((self.imu,) if c['imu_required'] else ()):
                ratio = s.rate(now, c['fps_window_s']) / s.expected_hz
                if ratio < c['min_fps_ratio'] and now - (s.recv[0] if s.recv else now) >= c['fps_window_s']:
                    deg.append('%s rate %.0f%% of nominal' % (s.name, 100 * ratio))
            drops = self.color.recent(self.color.drop_events, now, c['drop_window_s'], True) + self.depth.recent(self.depth.drop_events, now, c['drop_window_s'], True)
            if drops > c['max_drops_in_window']:
                deg.append('%d dropped frames in %.0f s' % (drops, c['drop_window_s']))
            an = sum(s.recent(s.anomaly_events, now, c['anomaly_window_s']) for s in (self.color, self.depth, self.imu))
            if an:
                deg.append('%d timestamp anomalies in %.0f s' % (an, c['anomaly_window_s']))
            if 0.0 <= self.valid_depth < c['min_valid_depth_fraction']:
                deg.append('depth nearly empty (%.1f%% valid): lens covered, blind, or facing glass / a featureless surface' % (100 * self.valid_depth))
            if self.sync_skew > c['max_sync_skew_s']:
                deg.append('colour/depth skew %.0f ms' % (1000 * self.sync_skew))
            lc, ld = self.color.latency(now, c['fps_window_s']), self.depth.latency(now, c['fps_window_s'])
            if lc is not None and ld is not None and abs(lc - ld) > c['max_latency_diff_s']:
                deg.append('colour/depth latency differ by %.0f ms (stamps disagree about capture time)' % (1000 * abs(lc - ld)))
            if c['require_pairs'] and self.color.first_recv is not None and self.depth.first_recv is not None:
                since = self.last_pair if self.last_pair is not None else max(self.color.first_recv, self.depth.first_recv)
                if now - since > c['pair_timeout_s']:
                    deg.append('no matched colour/depth pair for %.1f s: streams not synchronised' % (now - since))
            if not c['imu_required'] and self.imu.last_recv is not None and self.imu.age(now) > c['stale_timeout_s']:
                deg.append('optional IMU silent')
            # recovery hold
            if not self._was_flowing and self._state in (STALE, LOST, RECOVERING):
                if self._recover_since is None:
                    self._recover_since = now
                if now - self._recover_since < c['recovery_hold_s']:
                    state = RECOVERING
                    reasons.append('recovering: %.1f s of clean data required' % (c['recovery_hold_s'] - (now - self._recover_since)))
                else:
                    self._was_flowing = True
                    self._recover_since = None
            else:
                self._was_flowing = True
            if state is None:
                state = DEGRADED if deg else OK
                reasons += deg

        self._state = state
        rem = 0.0
        if state == RECOVERING and self._recover_since is not None:
            rem = max(c['recovery_hold_s'] - (now - self._recover_since), 0.0)
        imu_ok = self.imu.last_recv is not None and self.imu.age(now) <= c['stale_timeout_s']
        return HealthReport(
            state=state, reason='; '.join(reasons),
            color_ok=self.color.age(now) <= c['stale_timeout_s'], depth_ok=self.depth.age(now) <= c['stale_timeout_s'],
            imu_ok=imu_ok, imu_required=bool(c['imu_required']),
            color_fps=self.color.rate(now, c['fps_window_s']), depth_fps=self.depth.rate(now, c['fps_window_s']), imu_hz=self.imu.rate(now, c['fps_window_s']),
            color_age=self.color.age(now), depth_age=self.depth.age(now), imu_age=self.imu.age(now),
            color_dropped=self.color.dropped, depth_dropped=self.depth.dropped,
            drops_in_window=int(self.color.recent(self.color.drop_events, now, c['drop_window_s'], True) + self.depth.recent(self.depth.drop_events, now, c['drop_window_s'], True)),
            anomalies=self.color.anomalies + self.depth.anomalies + self.imu.anomalies, stale_events=self.stale_events,
            valid_depth_fraction=self.valid_depth, sync_skew=self.sync_skew, synced_pairs=self.pairs, recovery_remaining=rem)
