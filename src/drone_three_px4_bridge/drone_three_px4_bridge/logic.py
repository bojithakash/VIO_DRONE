"""Bridge decision logic (pure python): given PX4's state and the latest FlightCommand, decide the effective setpoint mode, which PX4 commands to send now, and any watchdog override.

Watchdogs (spec Level 11):
  * command stream lost (mission manager / autonomy computer dead): armed => brake and HOLD; still lost after `autonomy_loss_land_s` => LAND. The bridge keeps streaming the
    OffboardControlMode heartbeat, so PX4 itself stays in control. If the BRIDGE dies, PX4's own offboard-loss failsafe (COM_OF_LOSS_T / COM_OBL_RC_ACT) takes over.
  * sonar stop (MB1242 front/rear, see sonar_guard.py): armed + FOLLOW => brake and HOLD until the guard releases.
  * frame residual too large (map vs PX4 position disagree): armed => HOLD.
  * arm is refused with a stated reason unless PX4 pre-flight checks and local position are valid; it is never silently skipped.
  * TAKEOFF / FOLLOW are only effective when armed (nothing ramps or tracks on the ground)."""
from dataclasses import dataclass, field

from drone_three_control import setpoints as S


@dataclass
class Px4State:
    connected: bool = False
    armed: bool = False
    landed: bool = True
    nav_state: int = 0
    preflight_ok: bool = False
    local_valid: bool = False


@dataclass
class Command:
    mode: int = S.IDLE
    arm: bool = False
    takeoff_altitude_m: float = 1.5
    stamp: float = -1e9


NAV_OFFBOARD, NAV_AUTO_LAND = 14, 18


@dataclass
class Decision:
    mode: int = S.IDLE
    watchdog: str = ''
    send: list = field(default_factory=list)       # 'offboard' 'arm' 'land' 'disarm'
    result: str = ''


class BridgeLogic:
    def __init__(self, cfg: dict):
        self.c = cfg; self.t_stream0 = None; self.t_cmd_lost = None
        self._last = {}; self.arm_attempts = 0; self.result = ''

    def _due(self, key, now, period):
        if now - self._last.get(key, -1e9) >= period:
            self._last[key] = now; return True
        return False

    def decide(self, now, px4: Px4State, cmd: Command, frame_residual_bad=False, frame_aligned=True, sonar_stop='') -> Decision:
        c = self.c; d = Decision()
        if self.t_stream0 is None:
            self.t_stream0 = now
        age = now - cmd.stamp
        lost = age > c['command_stale_s']
        want = cmd.mode
        if lost:
            if self.t_cmd_lost is None: self.t_cmd_lost = now
            d.watchdog = 'command stream lost (%.1f s)' % age if cmd.stamp > -1e8 else 'no FlightCommand received yet'
            if px4.armed:
                want = S.LAND if now - self.t_cmd_lost >= c['autonomy_loss_land_s'] and cmd.stamp > -1e8 else S.HOLD
                if want == S.LAND: d.watchdog += ' -> landing'
            else:
                want = S.IDLE
            arm = False
        else:
            self.t_cmd_lost = None; arm = cmd.arm
        if px4.armed and frame_residual_bad and want in (S.FOLLOW, S.TAKEOFF):
            want = S.HOLD; d.watchdog = (d.watchdog + '; ' if d.watchdog else '') + 'map/PX4 frames disagree'
        if px4.armed and sonar_stop and want == S.FOLLOW:
            want = S.HOLD; d.watchdog = (d.watchdog + '; ' if d.watchdog else '') + sonar_stop       # glass/obstacle ahead or behind: brake and hold, independent of the planner
        if not px4.armed and want in (S.TAKEOFF, S.FOLLOW, S.HOLD):
            want = S.IDLE                                           # nothing ramps or tracks on the ground
        d.mode = want
        # ---- PX4 commands ----
        if arm and not px4.armed and want == S.IDLE:
            streamed = now - self.t_stream0
            if streamed < 1.0:
                d.result = 'arm: waiting for the offboard heartbeat (%.1f s of 1.0 s)' % streamed
            elif px4.nav_state != NAV_OFFBOARD:
                if self._due('offboard', now, c['arm_retry_s']): d.send.append('offboard')
                d.result = 'arm: engaging offboard'
            elif not px4.connected or not px4.local_valid or not px4.preflight_ok or not frame_aligned:
                why = [n for n, ok in (('px4 link', px4.connected), ('local position', px4.local_valid), ('pre-flight checks', px4.preflight_ok), ('frame alignment', frame_aligned)) if not ok]
                d.result = 'arm: refused (%s not ok)' % ', '.join(why)
            elif self.arm_attempts >= c['arm_max_attempts']:
                d.result = 'arm: gave up after %d attempts' % self.arm_attempts
            elif self._due('arm', now, c['arm_retry_s']):
                self.arm_attempts += 1; d.send.append('arm'); d.result = 'arm: sent (attempt %d)' % self.arm_attempts
            else:
                d.result = 'arm: waiting for PX4'
        if not arm and not px4.armed:
            self.arm_attempts = 0
        if want == S.LAND and px4.armed and not px4.landed and px4.nav_state != NAV_AUTO_LAND and self._due('land', now, c['land_retry_s']):
            d.send.append('land'); d.result = 'land: sent'
        if want == S.LAND and px4.armed and px4.landed and self._due('disarm', now, 1.0):
            d.send.append('disarm'); d.result = 'disarm: sent (landed)'
        if cmd.mode == S.DISARM and px4.armed and px4.landed and self._due('disarm', now, 1.0):
            d.send.append('disarm'); d.result = 'disarm: sent'
        if cmd.mode == S.DISARM and px4.armed and not px4.landed:
            d.result = 'disarm: refused (not landed)'
        if d.result: self.result = d.result
        return d
