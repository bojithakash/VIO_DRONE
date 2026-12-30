"""Speed governor (pure python): turns sensor/perception confidence into a speed cap with the reasons that limit it.

Required reductions (spec Level 10): obstacle nearby, glass suspected, VIO confidence decreasing, camera frames stale, narrow passage, moving object entering
the predicted path. 'Available stopping distance insufficient' is enforced inside the MPPI as a hard braking-distance constraint (see local_mppi.py).
The cap decreases immediately and increases at most `rise_rate` m/s per second (no chatter). All numbers are [ASSUMED] placeholders (config/navigation.yaml)."""
from dataclasses import dataclass, field


@dataclass
class GovernorConfig:
    v_max: float = 3.0                    # absolute cap [m/s] (<= the dynamics limits)
    obstacle_slow_dist_m: float = 1.5     # clearance (beyond the vehicle radius) below which speed scales down
    obstacle_min_frac: float = 0.25       # fraction of v_max at zero clearance
    glass_speed: float = 1.0              # cap while suspected glass is within glass_radius_m
    glass_radius_m: float = 4.0
    narrow_width_m: float = 1.6           # corridor width (2 x lateral clearance) below which the narrow cap applies
    narrow_speed: float = 0.8
    vio_ok: float = 0.7                   # tracking quality at/above which VIO does not limit speed
    vio_min: float = 0.3                  # below this: stop
    camera_degraded_frac: float = 0.5     # speed fraction when a camera is not OK
    risk_medium_frac: float = 0.5
    risk_high_frac: float = 0.2
    rise_rate: float = 0.5                # m/s per second the cap may increase
    stale_input_s: float = 0.5            # inputs older than this are treated as lost


@dataclass
class GovernorInputs:
    min_clearance_ahead_m: float = float('inf')      # clearance beyond the vehicle radius along the look-ahead
    corridor_width_m: float = float('inf')           # 2 x smallest lateral clearance ahead
    glass_near: bool = False
    vio_quality: float = None                        # 0..1, None = no VIO quality input available
    front_camera: str = 'OK'                         # OK | DEGRADED | STALE | LOST | RECOVERING | STARTING | UNKNOWN
    rear_camera: str = 'OK'
    front_required: bool = True                      # the front camera is the primary VIO camera
    risk_level: int = 0                              # CollisionRisk level 0..3
    vio_required: bool = False


class SpeedGovernor:
    def __init__(self, cfg: GovernorConfig = None):
        self.cfg = cfg or GovernorConfig()
        self.cap = self.cfg.v_max
        self.reasons = []

    def target(self, i: GovernorInputs):
        c = self.cfg
        cap, why = c.v_max, []
        def lim(v, r):
            nonlocal cap
            if v < cap - 1e-9:
                cap = v
            why.append((v, r))
        if i.min_clearance_ahead_m < c.obstacle_slow_dist_m:
            f = c.obstacle_min_frac + (1 - c.obstacle_min_frac) * max(i.min_clearance_ahead_m, 0.0) / c.obstacle_slow_dist_m
            lim(c.v_max * f, 'obstacle_near')
        if i.glass_near:
            lim(c.glass_speed, 'glass_suspected')
        if i.corridor_width_m < c.narrow_width_m:
            lim(c.narrow_speed, 'narrow_passage')
        if i.vio_quality is None:
            if i.vio_required:
                lim(0.0, 'vio_quality_unavailable')
        elif i.vio_quality < c.vio_min:
            lim(0.0, 'vio_lost')
        elif i.vio_quality < c.vio_ok:
            lim(c.v_max * (i.vio_quality - c.vio_min) / (c.vio_ok - c.vio_min), 'vio_confidence_low')
        bad = {'STALE', 'LOST'}
        f_bad, r_bad = i.front_camera in bad, i.rear_camera in bad
        if f_bad and i.front_required:
            lim(0.0, 'front_camera_%s' % i.front_camera.lower())
        elif f_bad and r_bad:
            lim(0.0, 'both_cameras_lost')
        elif i.front_camera not in ('OK',) or i.rear_camera not in ('OK',):
            lim(c.v_max * c.camera_degraded_frac, 'camera_degraded')
        if i.risk_level >= 3:
            lim(c.v_max * c.risk_high_frac, 'collision_risk_high')
        elif i.risk_level == 2:
            lim(c.v_max * c.risk_medium_frac, 'collision_risk_medium')
        return cap, [r for v, r in why if v <= cap + 1e-9]

    def update(self, dt, i: GovernorInputs):
        t, why = self.target(i)
        if t < self.cap:
            self.cap = t                                   # decrease immediately
        else:
            self.cap = min(t, self.cap + self.cfg.rise_rate * max(dt, 0.0))
        self.reasons = why
        return self.cap, why
