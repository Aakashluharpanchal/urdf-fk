# urdf-fk

[![CI](https://github.com/Aakashluharpanchal/urdf-fk/actions/workflows/ci.yml/badge.svg)](https://github.com/Aakashluharpanchal/urdf-fk/actions/workflows/ci.yml)
[![Licence: Apache-2.0](https://img.shields.io/badge/licence-Apache--2.0-0275fa.svg)](LICENSE)

Forward kinematics from a URDF in one small file of Python and NumPy. It
tells you where a frame of the robot is from the joint values alone, so a
program does not need to listen to `/tf`.

```python
from urdf_fk import Model

model = Model(open('robot.urdf').read())
tool0 = model.pose('tool0', 'base_link', {'shoulder_pan_joint': 0.3, ...})
# 4 x 4 transform (m), or None when the model cannot say
```

## Why

On a ROS 2 line of seven simulated robots, each cell program needed one
thing: where its own tool was. It got that from a TF listener. A TF
listener decodes every `/tf` message, and there were about a hundred a
second, each of about seventy frames. In Python this kept about a quarter
of a core busy in each program.

`robot_state_publisher` works TF out from the URDF and the joint states.
A program that already has the joint states can do the same sum itself.
Swapping the TF listener for this cut each cell program from about 25 %
to about 7 % of a core, and the line's end-to-end test went from 318 s to
236 s. The poses matched TF's: 117 were compared, with no difference to
0.00001 mm.

## What it covers

- `revolute`, `continuous`, `prismatic` and `fixed` joints. The axis is
  normalised, and a missing axis means X, as in the URDF spec.
- `mimic` joints, with their multiplier and offset.
- Any frame relative to any frame above it in the tree. Each call walks
  up from the frame to the root, so you do not need to name the chain.

It returns `None` when it cannot answer, and never a wrong pose. That
happens when:

- a moving joint on the way has no value;
- the frame is not in the model, or is not below the root;
- a joint is of a kind it does not handle (`floating`, `planar`).

A program can then fall back to TF for that one question.

It reads joint origins and axes only, not meshes, inertia or limits.

## Speed

The UR5's `tool0` from `base_link` takes about 70 µs per call on a laptop
(Intel i5-11300H, `python3 examples/benchmark.py`). Asking a few times a
second costs almost nothing. For thousands of poses at once, batch the
work in NumPy instead.

## Install and test

```bash
pip install .                 # or copy urdf_fk/__init__.py: it needs only NumPy
python3 -m pytest             # 6 tests
```

The tests check these cases:

- a small arm with every joint type;
- the cases where it must return `None`;
- the UR5's `tool0` against values worked out by hand from its published
  DH parameters;
- rotations staying orthonormal.

## Where it comes from

I took this from [Robot Process Studio](https://github.com/Aakashluharpanchal/robot-process-studio),
my ROS 2 software for robot cells, where it fixed the lag in a multi-robot
shift.

## Licence

Apache-2.0 ([LICENSE](LICENSE)). `tests/ur5_kinematics.urdf` holds the
UR5's joint origins as ROS-Industrial's `ur_description` (BSD 3-Clause)
gives them.

---

<sub><picture><source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-dark.png"><img src="https://raw.githubusercontent.com/Aakashluharpanchal/Aakashluharpanchal/main/brand/mark-light.png" width="14" alt=""></picture> <b>Aakash Luharpanchal</b> · robotics engineer · maker of <a href="https://github.com/Aakashluharpanchal/robot-process-studio">Robot Process Studio</a> · <a href="https://aakashluharpanchal.github.io">aakashluharpanchal.github.io</a></sub>
