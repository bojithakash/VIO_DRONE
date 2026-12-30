"""Persistent depth-only global 3D map + glass kept out of the viewing maps (2026-11-10: 'map should not drift, clear and stable')."""
import numpy as np
from drone_three_mapping.global_map import FREE, OCC, UNK, GlobalVoxelStore
from drone_three_mapping.voxel_map import LocalVoxelMap, VoxelMapConfig, OCCUPIED
from drone_three_mapping import grid2d


def test_latest_observation_wins_unknown_never_erases_and_scrolling_keeps_everything():
    g = GlobalVoxelStore((-2, 2, -2, 2, 0, 2), 0.1)
    w = np.full((10, 10, 10), OCC, np.uint8)
    g.merge(w, (0.0, 0.0, 0.5), 0.1)
    n_occ = int((g.s == OCC).sum()); assert n_occ == 1000
    g.merge(np.zeros_like(w), (0.0, 0.0, 0.5), 0.1)                       # window moved on / decayed: all UNKNOWN now
    assert int((g.s == OCC).sum()) == n_occ, 'nothing fades or moves'
    g.merge(np.full_like(w, FREE), (0.0, 0.0, 0.5), 0.1)                   # seen through later: a ghost is erased
    assert int((g.s == OCC).sum()) == 0 and int((g.s == FREE).sum()) == 1000
    g.merge(w, (1.5, 1.5, 0.5), 0.1)                                       # partly outside the bounds: clipped, no error
    assert int((g.s == OCC).sum()) == 25 * 10


def test_moving_tracks_are_not_burnt_into_the_global_map_but_free_space_is():
    g = GlobalVoxelStore((-2, 2, -2, 2, 0, 2), 0.1, dynamic_exclusion_m=0.2)
    w = np.full((40, 40, 20), OCC, np.uint8)
    g.merge(w, (-2.0, -2.0, 0.0), 0.1, dynamic=[(0.0, 0.0, 1.0, 0.3)])
    c = tuple(((np.array([0.0, 0.0, 1.0]) - g.origin) / 0.1).astype(int)); far = tuple(((np.array([1.5, 1.5, 1.0]) - g.origin) / 0.1).astype(int))
    assert g.s[c] == UNK and g.s[far] == OCC


def test_glass_layer_stays_out_of_the_viewing_maps_but_in_the_planner_grid():
    vm = LocalVoxelMap(VoxelMapConfig(size_m=(4.0, 4.0, 2.0)), center=(0.0, 0.0, 1.0))
    vm.set_prohibited(np.array([[1.0, 0.0, 1.0]]))
    i = tuple(vm.world_to_index([[1.0, 0.0, 1.0]])[0])
    assert vm.state_grid()[i] == OCCUPIED and vm.state_grid(include_prohibited=False)[i] != OCCUPIED
    assert len(vm.occupied_centers()[0]) == 1 and len(vm.occupied_centers(include_prohibited=False)[0]) == 0
    g_with, _, _ = grid2d.project(vm, 0.6, 1.4); g_without, _, _ = grid2d.project(vm, 0.6, 1.4, include_prohibited=False)
    assert (g_with == 100).sum() == 1 and (g_without == 100).sum() == 0
