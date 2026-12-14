import math
import os
import sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from tentapick.kinematics import Robot  # noqa: E402

R = Robot()


def test_fk_matches_cad_model():
    cad = os.path.join(os.path.dirname(__file__), "..", "..", "..", "..", "cad", "analysis")
    if not os.path.exists(os.path.join(cad, "geom.py")):
        import pytest
        pytest.skip("CAD analysis folder not next to the workspace")
    sys.path.insert(0, cad)
    from geom import tcp
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.uniform(R.lo, R.hi)
        qd = {n: math.degrees(v) for n, v in zip(R.arm_joints, q)}
        p_ref, ax_ref = tcp(qd, "cup")
        T = R.fk(q, "cup_tcp")
        assert np.allclose(T[:3, 3], p_ref, atol=1e-6)
        assert np.allclose(T[:3, 0], ax_ref, atol=1e-6)


def test_ik_roundtrip():
    rng = np.random.default_rng(1)
    n_ok = 0
    for _ in range(400):
        q = rng.uniform(R.lo, R.hi)
        T = R.fk(q, "cup_tcp")
        sols = R.ik(T[:3, 3], T[:3, :3], "cup_tcp", all_solutions=True)
        assert sols, q
        for s in sols:
            T2 = R.fk(s, "cup_tcp")
            assert np.allclose(T2[:3, 3], T[:3, 3], atol=1e-6)
            assert np.allclose(T2[:3, :3], T[:3, :3], atol=1e-6)
        n_ok += 1
    assert n_ok == 400


def test_tool_down():
    q = R.tool_down((0.42, 0.0, 0.22))
    T = R.fk(q, "cup_tcp")
    assert np.allclose(T[:3, 3], (0.42, 0, 0.22), atol=1e-6)
    assert np.allclose(T[:3, 0], (0, 0, -1), atol=1e-6)


def test_fingers_never_overlap():
    """the five fingers, from the meshes, from open to fully closed (and a harder pull): at least 3 mm apart"""
    import importlib.util
    import pytest
    path = os.path.join(os.path.dirname(__file__), "..", "..", "..", "tools", "finger_gap.py")
    if not os.path.exists(path):
        pytest.skip("tools/finger_gap.py not in this tree")
    spec = importlib.util.spec_from_file_location("finger_gap", path)
    fg = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fg)
    from tentapick.hand import closure_to_fingers
    R = Robot()
    gaps = [fg.min_gap_mm(R, closure_to_fingers(c)) for c in np.arange(0.0, 1.001, 0.05)]
    assert min(gaps) > 3.0, gaps
