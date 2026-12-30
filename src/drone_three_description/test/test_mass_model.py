import numpy as np
import pytest


def expected_mass(cfg):
    c = cfg['components']
    return (c['center_plates']['mass'] + 4 * (c['arm']['mass'] + c['motor']['mass'] + c['esc']['mass'] +
            c['propeller']['mass'] + c['landing_leg']['mass']) + c['battery']['mass'] + c['pixhawk_6x']['mass'] +
            c['sbc_radxa_q6a']['mass'] + 2 * c['d435i']['mass'] + c['downward_tof']['mass'] +
            c['front_sonar']['mass'] + c['rear_sonar']['mass'])


def test_total_mass_equals_sum_of_configured_components(urdf, cfg):
    m, _, _ = urdf.composite()
    assert m == pytest.approx(expected_mass(cfg), rel=1e-12)


def test_every_massive_link_has_positive_physical_inertia(urdf):
    n = 0
    for name in urdf.links:
        r = urdf.inertial(name)
        if r is None:
            continue
        n += 1
        m, _, I = r
        assert m > 0
        w = np.linalg.eigvalsh(I)
        assert (w > 0).all(), name
        # rigid-body triangle inequality on principal moments
        assert w[0] + w[1] >= w[2] * (1 - 1e-9), name
    assert n == 1 + 4 * 5 + 3 + 2 + 1 + 2   # plates, 4x(arm,motor,esc,prop,leg), battery+FC+SBC, 2 cameras, ToF, 2 sonars


def test_composite_inertia_is_physical_and_symmetric(urdf):
    m, com, I = urdf.composite()
    assert np.allclose(I, I.T)
    w = np.linalg.eigvalsh(I)
    assert (w > 0).all() and w[0] + w[1] >= w[2]
    # quad-X with centred payload: roll ~ pitch inertia, yaw is the largest
    assert I[0, 0] == pytest.approx(I[1, 1], rel=0.25)
    assert I[2, 2] > max(I[0, 0], I[1, 1])


def test_centre_of_mass_is_near_the_geometric_centre(urdf):
    _, com, _ = urdf.composite()
    assert abs(com[0]) < 0.01 and abs(com[1]) < 0.01      # symmetric layout: <1 cm off-axis
    assert -0.06 < com[2] < 0.02                           # battery below, computer above


def test_mass_is_in_plausible_range_but_flagged_as_assumption(urdf, cfg):
    m, _, _ = urdf.composite()
    assert 1.0 < m < 3.0   # sanity guard against unit mistakes (g vs kg); NOT a performance claim
    txt = open(__import__('conftest').CONFIG + '/drone_three.yaml').read()
    assert '[ASSUMED]' in txt
