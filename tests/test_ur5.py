"""The UR5's tool0, checked against its DH values by hand."""

from pathlib import Path
import math

import numpy as np
import pytest
from urdf_fk import Model

UR5 = (Path(__file__).parent / 'ur5_kinematics.urdf').read_text()
NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
         'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
D1, A2, A3, D4, D5, D6 = 0.089159, -0.425, -0.39225, 0.10915, 0.09465, 0.0823


def _pose(q):
    return Model(UR5).pose('tool0', 'base_link', dict(zip(NAMES, q)))


def test_tool0_at_zero():
    # Stretched out along base_link +X: the two arm lengths; to the side
    # the wrist offsets; down by the last wrist link.
    tool0 = _pose([0.0] * 6)
    assert tool0[:3, 3] == pytest.approx([-(A2 + A3), D4 + D6, D1 - D5])


def test_shoulder_pan_turns_the_whole_arm():
    q = [0.0] * 6
    at_zero = _pose(q)
    q[0] = math.pi / 2
    turned = _pose(q)
    rz = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
    assert turned[:3, 3] == pytest.approx(rz @ at_zero[:3, 3])
    assert np.allclose(turned[:3, :3], rz @ at_zero[:3, :3])


def test_arm_straight_up():
    # Shoulder lift -90 deg: upper arm and forearm point up, and the last
    # wrist link, which pointed down, now points along +X.
    tool0 = _pose([0.0, -math.pi / 2, 0.0, 0.0, 0.0, 0.0])
    assert tool0[:3, 3] == pytest.approx([D5, D4 + D6, D1 - (A2 + A3)])


def test_rotation_stays_a_rotation():
    rng = np.random.default_rng(0)
    model = Model(UR5)
    for q in rng.uniform(-math.pi, math.pi, (200, 6)):
        r = model.pose('tool0', 'base_link', dict(zip(NAMES, q)))[:3, :3]
        assert np.allclose(r @ r.T, np.eye(3), atol=1e-12)
        assert np.linalg.det(r) == pytest.approx(1.0)
