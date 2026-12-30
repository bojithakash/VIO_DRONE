import numpy as np
from drone_three_mapping.voxel_map import FREE, OCCUPIED, UNKNOWN, LocalVoxelMap, VoxelMapConfig


def mk(**kw):
    return LocalVoxelMap(VoxelMapConfig(resolution=0.1, size_m=(6, 6, 3), **kw), center=(0, 0, 1))


def wall(x, n=400):
    y, z = np.meshgrid(np.linspace(-1, 1, 20), np.linspace(0.5, 1.5, 20))
    return np.stack([np.full(y.size, x), y.ravel(), z.ravel()], 1)


def test_two_hits_needed_then_free_in_front_unknown_behind():
    m = mk()
    o = np.array([0.0, 0, 1.0])
    p = wall(2.0)
    m.integrate(o, p)
    assert (m.state_at(p) == OCCUPIED).sum() == 0, 'one scan must not confirm an obstacle (temporal filter)'
    m.integrate(o, p)
    assert (m.state_at(p) == OCCUPIED).mean() > 0.95
    assert (m.state_at(np.array([[1.0, 0, 1.0]])) == FREE).all()
    assert (m.state_at(np.array([[2.6, 0, 1.0]])) == UNKNOWN).all(), 'behind the wall is never free'
    assert (m.state_at(np.array([[2.0, 5.0, 1.0]])) == UNKNOWN).all()


def test_missing_returns_change_nothing():
    m = mk()
    m.integrate(np.array([0, 0, 1.0]), np.empty((0, 3)))
    assert m.counts()[0] == 0 and m.counts()[1] == 0


def test_outside_window_is_unknown_not_free():
    m = mk()
    assert (m.state_at(np.array([[100.0, 0, 1], [0, 0, 50.0]])) == UNKNOWN).all()


def test_hit_voxel_never_cleared_in_same_scan_and_moving_obstacle_cleared():
    m = mk()
    o = np.array([0.0, 0, 1.0])
    for _ in range(3):
        m.integrate(o, wall(1.8))
    assert (m.state_at(wall(1.8)) == OCCUPIED).mean() > 0.95
    for _ in range(4):                        # obstacle moved away: the wall is now seen further back, rays cross the old cells
        m.integrate(o, wall(2.7))
    old = wall(1.8)
    shadow = old[(np.abs(old[:, 1]) < 0.55) & (np.abs(old[:, 2] - 1.0) < 0.3)]      # cells the rays to the far wall actually cross (1.8/2.7 of its extent)
    assert len(shadow) > 20 and (m.state_at(shadow) == OCCUPIED).sum() == 0
    outside = old[np.abs(old[:, 1]) > 0.9]                                            # not crossed by any ray: correctly left alone
    assert (m.state_at(outside) == OCCUPIED).mean() > 0.9
    assert (m.state_at(wall(2.7)) == OCCUPIED).mean() > 0.95


def test_ground_points_clear_but_do_not_mark():
    m = mk()
    o = np.array([0.0, 0, 1.0])
    p = wall(2.0)
    for _ in range(3):
        m.integrate(o, p, hit_mask=np.zeros(len(p), bool))
    assert m.counts()[0] == 0 and (m.state_at(np.array([[1.0, 0, 1.0]])) == FREE).all()


def test_memory_is_bounded_while_flying_far():
    m = mk()
    mem = m.memory_bytes
    for i in range(60):
        c = np.array([i * 1.5, i * 0.7, 1.0])
        m.recenter(c)
        m.integrate(c, wall(c[0] + 2.0) + np.array([0, c[1], 0]))
        assert m.memory_bytes == mem and m.L.shape == (60, 60, 30)
    assert m.scrolls > 10


def test_scroll_preserves_overlap_and_forgets_rest():
    m = mk()
    o = np.array([0.0, 0, 1.0])
    for _ in range(3):
        m.integrate(o, wall(2.0))
    m.recenter(np.array([1.0, 0, 1.0]))                       # small move: wall (x=2) still inside, window [-2,4]
    assert (m.state_at(wall(2.0)) == OCCUPIED).mean() > 0.95
    m.recenter(np.array([40.0, 0, 1.0]))                      # far jump: old content gone, everything UNKNOWN
    assert (m.state_at(wall(2.0)) == UNKNOWN).all() and m.counts()[0] == 0


def test_decay_fades_to_unknown_never_to_free():
    m = mk(decay_time_constant_s=10.0)
    o = np.array([0.0, 0, 1.0])
    for _ in range(3):
        m.integrate(o, wall(2.0))
    assert m.counts()[0] > 0
    m.decay(30.0)
    assert m.counts()[0] == 0, 'occupied cells must fade'
    assert (m.state_at(wall(2.0)) == UNKNOWN).all(), 'faded obstacle must be UNKNOWN, not FREE'
    m.decay(200.0)
    assert m.counts()[1] == 0, 'everything fully faded is UNKNOWN'


def test_decay_disabled():
    m = mk(decay_time_constant_s=0.0)
    for _ in range(3):
        m.integrate(np.array([0, 0, 1.0]), wall(2.0))
    n = m.counts()
    m.decay(1e6)
    assert m.counts() == n


def test_sample_cap_bounds_work():
    m = LocalVoxelMap(VoxelMapConfig(resolution=0.05, size_m=(10, 10, 4), max_ray_samples=50_000), center=(0, 0, 1))
    rng = np.random.default_rng(0)
    p = rng.uniform([2, -3, 0], [6, 3, 2], (5000, 3))
    hit, free = m.integrate(np.array([0, 0, 1.0]), p)
    assert hit > 0 and free > 0


def test_free_violation_evidence():
    m = mk()
    o = np.array([0.0, 0, 1.0])
    for _ in range(3):
        m.integrate(o, wall(2.5))                              # repeated clear rays towards a far wall
    ahead = np.array([[1.5, 0.0, 1.0]])                        # in confidently free air, nothing occupied nearby
    assert m.free_violations(ahead)[0]
    assert not m.free_violations(np.array([[2.5, 0.0, 1.0]]))[0], 'a static wall surface is not evidence'
    assert not m.free_violations(np.array([[2.45, 0.0, 1.0]]))[0], 'voxel next to an occupied one is excluded (grazing-ray edge)'
    assert not m.free_violations(np.array([[2.0, 4.0, 1.0]]))[0], 'unknown space is never evidence'
    assert not m.free_violations(np.array([[90.0, 0, 1.0]]))[0], 'outside the window is never evidence'
    m2 = mk(); m2.integrate(o, wall(2.5))
    assert not m2.free_violations(ahead)[0], 'one clear scan (L=-0.4) is not confident enough'


def test_prohibited_layer_overrides_free_survives_rays_decay_and_scroll_reapply():
    m = mk(decay_time_constant_s=5.0)
    o = np.array([0.0, 0, 1.0])
    pan = wall(1.5)
    assert m.set_prohibited(pan) > 0
    assert (m.state_at(pan) == OCCUPIED).all()
    for _ in range(4):
        m.integrate(o, wall(2.5))                              # rays pass straight through the prohibited cells (clear them if they could)
    m.decay(100.0)
    assert (m.state_at(pan) == OCCUPIED).all(), 'glass layer is never cleared by rays or decay'
    c = m.counts(); assert c[0] >= len(np.unique(np.round(pan[:, 1:] / 0.1), axis=0)) // 2
    assert (m.state_at(np.array([[3.0, 0, 1.0]])) == UNKNOWN).all()
    m.recenter(np.array([1.0, 0, 1.0]), hysteresis_voxels=1)   # scroll: layer is cleared until re-applied
    assert (m.state_at(pan) == OCCUPIED).sum() == 0
    m.set_prohibited(pan); assert (m.state_at(pan) == OCCUPIED).all()
    assert m.set_prohibited(np.zeros((0, 3))) == 0 and (m.state_at(pan) == OCCUPIED).sum() == 0


def test_body_volume_is_free_but_occupied_and_glass_voxels_are_never_touched():
    """2026-11-10: the cameras' blind near field left the hovering drone's own cells UNKNOWN, so the planners could not take the first step."""
    vm = LocalVoxelMap(VoxelMapConfig(size_m=(4.0, 4.0, 2.0)), center=(0.0, 0.0, 1.0))
    i_occ = vm.world_to_index([[0.25, 0.0, 1.0]])[0]; vm.L[tuple(i_occ)] = 2.0
    i_gl = vm.world_to_index([[-0.25, 0.0, 1.0]])[0]; vm.P[tuple(i_gl)] = True
    n = vm.clear_body((0.0, 0.0, 1.0), 0.387, 0.2)
    s = vm.state_grid()
    assert n > 100
    assert s[tuple(vm.world_to_index([[0.0, 0.0, 1.0]])[0])] == FREE
    assert s[tuple(vm.world_to_index([[0.0, 0.3, 1.15]])[0])] == FREE
    assert s[tuple(i_occ)] == OCCUPIED and s[tuple(i_gl)] == OCCUPIED, 'occupied / glass untouched'
    assert s[tuple(vm.world_to_index([[0.6, 0.0, 1.0]])[0])] == UNKNOWN, 'outside the footprint stays unknown'
    assert s[tuple(vm.world_to_index([[0.0, 0.0, 1.45]])[0])] == UNKNOWN, 'above the body stays unknown'
