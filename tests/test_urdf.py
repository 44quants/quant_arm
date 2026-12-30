# Copyright (C) 2026 Krzysztof Suchcicki
# SPDX-License-Identifier: AGPL-3.0-or-later
"""The URDF for ROS must describe the same arm as the simulator and the kinematics."""

import re
from pathlib import Path

import mujoco
import numpy as np

from qarm import geometry as g
from qarm import kin, urdf


def test_urdf_matches_the_kinematics():
    text = urdf.build()
    assert urdf.OUT.read_text() == text, "run: python -m qarm.urdf"
    files = set(re.findall(r'filename="([^"]+)"', text))
    assert files and all((urdf.OUT.parent / f).exists() for f in files)
    text = text.replace(urdf.MESH, str(Path(urdf.__file__).parent / "assets/meshes"))
    m = mujoco.MjModel.from_xml_string(text.replace('<robot name="quantarm">', '<robot name="quantarm"><mujoco><compiler fusestatic="false" strippath="false" discardvisual="true"/></mujoco>'))
    d = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = np.radians([rng.uniform(j.lo, j.hi) for j in g.JOINTS])
        for i, v in enumerate(q):
            d.joint(f"j{i + 1}").qpos = v
        mujoco.mj_forward(m, d)
        p, R = kin.fk(q)
        assert np.allclose(d.body("tcp").xpos, p, atol=1e-5) and np.allclose(d.body("tcp").xmat.reshape(3, 3), R, atol=1e-5)
    assert 1.6 < m.body_mass.sum() < 2.6  # without the base, which MuJoCo joins to the world
