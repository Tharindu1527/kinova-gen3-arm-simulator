import numpy as np
import pytest

from app import kinematics as kin

rng = np.random.default_rng(42)
RANDOM_POSES = [rng.uniform(kin.JOINT_LIMITS[:, 0], kin.JOINT_LIMITS[:, 1]) for _ in range(25)]


def test_zero_pose_points_straight_up():
    p = kin.fk(np.zeros(7))[:3, 3]
    total_height = sum([kin.L1, kin.L2, kin.L5, kin.L6, kin.L9, kin.L10, kin.L11, kin.L12])
    assert p[2] == pytest.approx(total_height, abs=1e-9)
    assert abs(p[0]) < 1e-9


@pytest.mark.parametrize("q", RANDOM_POSES)
def test_hand_derived_htms_match_kinova_dh_table(q):
    """The Maple-derived HTM chain must equal Kinova's published DH model."""
    np.testing.assert_allclose(kin.fk(q), kin.fk_dh(q), atol=1e-12)


@pytest.mark.parametrize("q", RANDOM_POSES[:10])
def test_every_htm_is_a_valid_rigid_transform(q):
    for A in kin.joint_htms(q):
        R = A[:3, :3]
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-12)
        assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-12)


@pytest.mark.parametrize("q", RANDOM_POSES[:10])
def test_jacobian_linear_part_matches_finite_differences(q):
    J = kin.jacobian(q)
    h = 1e-7
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = h
        num = (kin.fk(q + dq)[:3, 3] - kin.fk(q - dq)[:3, 3]) / (2 * h)
        np.testing.assert_allclose(J[:3, i], num, atol=1e-6)


@pytest.mark.parametrize("q", RANDOM_POSES[:10])
def test_jacobian_angular_part_matches_finite_differences(q):
    J = kin.jacobian(q)
    h = 1e-7
    R0 = kin.fk(q)[:3, :3]
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = h
        dR = (kin.fk(q + dq)[:3, :3] - kin.fk(q - dq)[:3, :3]) / (2 * h)
        W = dR @ R0.T  # skew-symmetric angular velocity matrix
        w = np.array([W[2, 1], W[0, 2], W[1, 0]])
        np.testing.assert_allclose(J[3:, i], w, atol=1e-6)


def test_straight_arm_is_singular():
    J = kin.jacobian(np.zeros(7))
    assert kin.singular_values(J)[-1] < 1e-9
    assert kin.manipulability(J) < 1e-9


@pytest.mark.parametrize("q_true", RANDOM_POSES[:12])
def test_position_ik_round_trip(q_true):
    target = kin.fk(q_true)[:3, 3]
    seed = np.radians(kin.PRESETS_DEG["home"])
    q, ok, _, err, _ = kin.ik(target, seed)
    assert ok, f"did not converge, error {err:.2e} m"
    np.testing.assert_allclose(kin.fk(q)[:3, 3], target, atol=1e-4)
    assert np.all(q >= kin.JOINT_LIMITS[:, 0] - 1e-9) and np.all(q <= kin.JOINT_LIMITS[:, 1] + 1e-9)


@pytest.mark.parametrize("q_true", RANDOM_POSES[:8])
def test_full_pose_ik_round_trip(q_true):
    T = kin.fk(q_true)
    rpy = kin.rot_to_rpy(T[:3, :3])
    seed = q_true + rng.normal(0, 0.3, 7)
    q, ok, _, pos_err, rot_err = kin.ik(T[:3, 3], seed, rpy)
    assert ok, f"pos {pos_err:.2e} m, rot {rot_err:.2e} rad"
    np.testing.assert_allclose(kin.fk(q)[:3, :3], T[:3, :3], atol=2e-3)


def test_rpy_round_trip():
    for q in RANDOM_POSES[:10]:
        R = kin.fk(q)[:3, :3]
        np.testing.assert_allclose(kin.rpy_to_rot(kin.rot_to_rpy(R)), R, atol=1e-9)


def test_quintic_trajectory_boundaries():
    q0 = np.radians([0, 10, 20, 30, 40, 50, 60])
    q1 = np.radians([10, -20, 40, -30, 0, 20, -60])
    t, q, qd = kin.quintic_trajectory(q0, q1, duration=3.0, steps=91)
    np.testing.assert_allclose(q[0], q0)
    np.testing.assert_allclose(q[-1], q1, atol=1e-12)
    np.testing.assert_allclose(qd[0], 0, atol=1e-12)
    np.testing.assert_allclose(qd[-1], 0, atol=1e-12)
    assert t[-1] == pytest.approx(3.0)


def test_trajectory_never_leaves_joint_limits():
    q0 = np.radians([170, 0, 0, -130, 0, 0, 0])
    q1 = np.radians([-170, 0, 0, 140, 0, 0, 0])
    _, q, _ = kin.quintic_trajectory(q0, q1, steps=200)
    assert np.all(q[:, 3] >= kin.JOINT_LIMITS[3, 0]) and np.all(q[:, 3] <= kin.JOINT_LIMITS[3, 1])
    # joint 1 is continuous, so it should take the short 20 deg way round
    assert np.ptp(np.degrees(q[:, 0])) == pytest.approx(20, abs=1e-6)
