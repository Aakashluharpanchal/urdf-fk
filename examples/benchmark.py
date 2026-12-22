"""Time Model.pose on the UR5: python3 examples/benchmark.py"""

from pathlib import Path
import time

import numpy as np

from urdf_fk import Model

ROOT = Path(__file__).parent.parent
model = Model((ROOT / 'tests' / 'ur5_kinematics.urdf').read_text())
names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
         'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
qs = np.random.default_rng(0).uniform(-np.pi, np.pi, (20_000, 6))
joints = [dict(zip(names, q)) for q in qs]
start = time.perf_counter()
for j in joints:
    model.pose('tool0', 'base_link', j)
took = time.perf_counter() - start
print(f'{len(joints)} poses of tool0 in {took * 1e3:.0f} ms '
      f'({took / len(joints) * 1e6:.0f} us each)')
