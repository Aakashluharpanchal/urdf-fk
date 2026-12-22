"""
Where a frame of a robot model is, from the joint values alone.

It gives the same answer as TF: robot_state_publisher works it out from
the same URDF and the same joint states. But it does not listen to /tf.
On a line of seven robots /tf carries about a hundred messages a second,
each of about seventy frames. Decoding them in Python kept a quarter of a
core busy in each program that only wanted to know where its own tool
was.

    from urdf_fk import Model
    model = Model(open('robot.urdf').read())
    tool = model.pose('tool0', 'base_link', joint_values)   # 4 x 4 or None
"""

import math
from typing import Dict, List, Optional, Tuple
from xml.etree import ElementTree

import numpy as np

MOVING = ('revolute', 'continuous', 'prismatic')


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    """Give roll, pitch, yaw (URDF: fixed axes X, Y, Z) as a 3 x 3."""
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                              math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _numbers(text: Optional[str], default: str) -> np.ndarray:
    return np.array([float(v) for v in (text or default).split()])


def _origin(element) -> np.ndarray:
    m = np.eye(4)
    if element is not None:
        m[:3, :3] = _rpy(*_numbers(element.get('rpy'), '0 0 0'))
        m[:3, 3] = _numbers(element.get('xyz'), '0 0 0')
    return m


def _turn(axis: np.ndarray, angle: float) -> np.ndarray:
    """Give a turn about a unit axis (Rodrigues) as a 4 x 4."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + s * k + (1.0 - c) * (k @ k)
    return m


class Model:
    """A URDF's tree of links, for forward kinematics."""

    def __init__(self, urdf: str):
        root = ElementTree.fromstring(urdf)
        # Each link: the joint above it (name, type, parent link, origin,
        # axis, mimic: (joint, multiplier, offset) or None).
        self.above: Dict[str, Tuple] = {}
        for j in root.findall('joint'):
            child, parent = j.find('child'), j.find('parent')
            if child is None or parent is None:
                continue
            axis = j.find('axis')
            unit = _numbers(None if axis is None else axis.get('xyz'),
                            '1 0 0')
            norm = float(np.linalg.norm(unit))
            mimic = j.find('mimic')
            self.above[str(child.get('link'))] = (
                j.get('name'), j.get('type'), parent.get('link'),
                _origin(j.find('origin')),
                unit / norm if norm > 0.0 else unit,
                None if mimic is None else (
                    mimic.get('joint'),
                    float(mimic.get('multiplier', '1')),
                    float(mimic.get('offset', '0'))))
        self.links = {link.get('name') for link in root.findall('link')}

    def pose(self, frame: str, root: str,
             joints: Dict[str, float]) -> Optional[np.ndarray]:
        """
        Give `frame` in `root` (4 x 4, metres) at these joint values.

        None where the model cannot say: a frame not below `root`, a moving
        joint with no value, or a joint of a kind it does not know.
        """
        chain: List[Tuple] = []
        link = frame
        while link != root:
            if link not in self.above or len(chain) > 500:
                return None
            chain.append(self.above[link])
            link = chain[-1][2]
        m = np.eye(4)
        for name, kind, _parent, origin, axis, mimic in reversed(chain):
            m = m @ origin
            if kind == 'fixed':
                continue
            if kind not in MOVING:
                return None
            if mimic is None:
                q = joints.get(name)
            else:
                q = joints.get(mimic[0])
                q = None if q is None else mimic[1] * q + mimic[2]
            if q is None:
                return None
            if kind == 'prismatic':
                step = np.eye(4)
                step[:3, 3] = axis * q
                m = m @ step
            else:
                m = m @ _turn(axis, q)
        return m
