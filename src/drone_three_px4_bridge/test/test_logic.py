import pytest
from drone_three_control import setpoints as S
from drone_three_px4_bridge.logic import BridgeLogic, Command, Px4State, NAV_OFFBOARD, NAV_AUTO_LAND

CFG = dict(command_stale_s=1.0, autonomy_loss_land_s=5.0, arm_retry_s=1.0, arm_max_attempts=5, land_retry_s=2.0)


def px(**kw):
    d = dict(connected=True, armed=False, landed=True, nav_state=2, preflight_ok=True, local_valid=True); d.update(kw); return Px4State(**d)


def cmd(now, mode=S.IDLE, arm=False): return Command(mode, arm, 1.5, now)


def test_arm_waits_for_heartbeat_then_engages_offboard_then_arms_with_retry_limit():
    L = BridgeLogic(CFG); t = 0.0
    d = L.decide(t, px(), cmd(t, arm=True)); assert d.send == [] and 'heartbeat' in d.result
    t = 1.5; d = L.decide(t, px(), cmd(t, arm=True)); assert d.send == ['offboard']
    t = 1.6; assert L.decide(t, px(), cmd(t, arm=True)).send == [], 'rate-limited retries'
    t = 2.6; assert L.decide(t, px(nav_state=NAV_OFFBOARD), cmd(t, arm=True)).send == ['arm']
    sent = 1
    for k in range(10):
        t += 1.1; sent += 'arm' in L.decide(t, px(nav_state=NAV_OFFBOARD), cmd(t, arm=True)).send
    assert sent == CFG['arm_max_attempts']
    assert 'gave up' in L.decide(t + 1.1, px(nav_state=NAV_OFFBOARD), cmd(t + 1.1, arm=True)).result


@pytest.mark.parametrize('kw,why', [(dict(preflight_ok=False), 'pre-flight'), (dict(local_valid=False), 'local position'), (dict(connected=False), 'px4 link')])
def test_arm_is_refused_with_a_reason_never_silently(kw, why):
    L = BridgeLogic(CFG); L.decide(0.0, px(), cmd(0.0)); t = 2.0
    d = L.decide(t, px(nav_state=NAV_OFFBOARD, **kw), cmd(t, arm=True)); assert d.send == [] and 'refused' in d.result and why in d.result


def test_refused_when_frames_are_not_aligned():
    L = BridgeLogic(CFG); L.decide(0.0, px(), cmd(0.0)); d = L.decide(2.0, px(nav_state=NAV_OFFBOARD), cmd(2.0, arm=True), frame_aligned=False)
    assert d.send == [] and 'frame alignment' in d.result


def test_nothing_ramps_or_tracks_on_the_ground():
    L = BridgeLogic(CFG)
    for m in (S.TAKEOFF, S.FOLLOW, S.HOLD): assert L.decide(0.0, px(armed=False), cmd(0.0, m)).mode == S.IDLE
    for m in (S.TAKEOFF, S.FOLLOW, S.HOLD): assert L.decide(0.1, px(armed=True, landed=False), cmd(0.1, m, True)).mode == m


def test_command_stream_loss_holds_then_lands_and_recovers_when_commands_return():
    L = BridgeLogic(CFG); a = px(armed=True, landed=False, nav_state=NAV_OFFBOARD)
    assert L.decide(0.0, a, cmd(0.0, S.FOLLOW, True)).mode == S.FOLLOW
    d = L.decide(1.5, a, cmd(0.0, S.FOLLOW, True)); assert d.mode == S.HOLD and 'command stream lost' in d.watchdog and d.send == []
    assert L.decide(5.0, a, cmd(0.0, S.FOLLOW, True)).mode == S.HOLD
    d = L.decide(6.6, a, cmd(0.0, S.FOLLOW, True)); assert d.mode == S.LAND and 'landing' in d.watchdog and d.send == ['land']
    assert L.decide(7.0, a, cmd(0.0, S.FOLLOW, True)).send == [], 'land retry is rate limited'
    assert L.decide(8.7, a, cmd(0.0, S.FOLLOW, True)).send == ['land']
    assert L.decide(8.8, px(armed=True, landed=False, nav_state=NAV_AUTO_LAND), cmd(0.0, S.FOLLOW, True)).send == [], 'PX4 is already landing: do not repeat'
    d = L.decide(9.0, a, cmd(9.0, S.FOLLOW, True)); assert d.mode == S.FOLLOW and d.watchdog == ''


def test_no_command_ever_received_does_not_land_a_vehicle_that_is_not_ours_yet():
    L = BridgeLogic(CFG); d = L.decide(10.0, px(armed=True, landed=False), Command())
    assert d.mode == S.HOLD and 'no FlightCommand' in d.watchdog and d.send == []


def test_lost_commands_never_arm():
    L = BridgeLogic(CFG); L.decide(0.0, px(), cmd(0.0)); d = L.decide(5.0, px(nav_state=NAV_OFFBOARD), cmd(0.0, arm=True))
    assert d.send == [] and d.mode == S.IDLE


def test_frame_disagreement_holds_in_flight():
    L = BridgeLogic(CFG); a = px(armed=True, landed=False, nav_state=NAV_OFFBOARD)
    d = L.decide(0.0, a, cmd(0.0, S.FOLLOW, True), frame_residual_bad=True); assert d.mode == S.HOLD and 'frames disagree' in d.watchdog


def test_land_then_disarm_only_when_landed_and_disarm_refused_in_air():
    L = BridgeLogic(CFG)
    assert L.decide(0.0, px(armed=True, landed=False), cmd(0.0, S.LAND)).send == ['land']
    d = L.decide(3.0, px(armed=True, landed=True), cmd(3.0, S.LAND)); assert d.send == ['disarm']
    d = L.decide(4.0, px(armed=True, landed=False), cmd(4.0, S.DISARM)); assert d.send == [] and 'refused' in d.result
    d = L.decide(5.0, px(armed=True, landed=True), cmd(5.0, S.DISARM)); assert d.send == ['disarm']
    assert L.decide(6.0, px(armed=False, landed=True), cmd(6.0, S.DISARM)).send == []
