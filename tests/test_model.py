"""Forward kinematics from a URDF: what TF would say."""

import math

import numpy as np
import pytest
from urdf_fk import Model

URDF = """<robot name="arm">
  <link name="world"/><link name="base"/><link name="upper"/>
  <link name="lower"/><link name="tcp"/><link name="finger"/>
  <link name="twin"/><link name="loose"/>
  <joint name="mount" type="fixed">
    <parent link="world"/><child link="base"/>
    <origin xyz="1 2 0" rpy="0 0 1.5707963267948966"/>
  </joint>
  <joint name="shoulder" type="revolute">
    <parent link="base"/><child link="upper"/>
    <origin xyz="0 0 0.5"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="elbow" type="continuous">
    <parent link="upper"/><child link="lower"/>
    <origin xyz="0.4 0 0"/><axis xyz="0 1 0"/>
  </joint>
  <joint name="flange" type="fixed">
    <parent link="lower"/><child link="tcp"/><origin xyz="0.3 0 0"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="tcp"/><child link="finger"/><axis xyz="0 0 2"/>
  </joint>
  <joint name="slide_twin" type="prismatic">
    <parent link="tcp"/><child link="twin"/><axis xyz="0 0 1"/>
    <mimic joint="slide" multiplier="-1" offset="0.01"/>
  </joint>
  <joint name="free" type="floating">
    <parent link="world"/><child link="loose"/>
  </joint>
</robot>"""


def test_a_chain_of_joints():
    model = Model(URDF)
    joints = {'shoulder': math.pi / 2, 'elbow': 0.0, 'slide': 0.02}
    # The base turned 90 deg at (1, 2): the arm along base X is along world
    # Y; the shoulder turns it 90 deg more, along world -X.
    tcp = model.pose('tcp', 'world', joints)
    assert tcp[:3, 3] == pytest.approx([1.0 - 0.7, 2.0, 0.5])
    along = tcp[:3, :3] @ [1.0, 0.0, 0.0]
    assert along == pytest.approx([-1.0, 0.0, 0.0], abs=1e-12)
    # The elbow down 90 deg: the forearm points down from the elbow.
    joints['elbow'] = math.pi / 2
    assert model.pose('tcp', 'world', joints)[:3, 3] == pytest.approx(
        [1.0 - 0.4, 2.0, 0.5 - 0.3])
    # A prismatic joint along its axis made a unit long; a mimic follows.
    finger = model.pose('finger', 'tcp', joints)
    assert finger[:3, 3] == pytest.approx([0.0, 0.0, 0.02])
    twin = model.pose('twin', 'tcp', joints)
    assert twin[:3, 3] == pytest.approx([0.0, 0.0, -0.01])
    assert np.allclose(model.pose('world', 'world', {}), np.eye(4))


def test_what_it_cannot_say():
    model = Model(URDF)
    # A joint not heard yet, a frame not in the model, one not below the
    # root asked for, a joint it does not know: None.
    assert model.pose('tcp', 'world', {'shoulder': 0.0}) is None
    assert model.pose('elsewhere', 'world', {}) is None
    assert model.pose('base', 'upper', {}) is None
    assert model.pose('loose', 'world', {}) is None
