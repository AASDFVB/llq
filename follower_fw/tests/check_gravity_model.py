#!/usr/bin/env python3
"""Offline ROS/C parity. Source ROS Jazzy, then run this script with python3."""

import ctypes as ct
import os
from pathlib import Path
import shlex
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np
import yaml

FW = Path(__file__).resolve().parents[1]
ROS_SRC = FW.parent / "follower_ws/src"
sys.path.insert(0, str(ROS_SRC / "follower_gravity"))
from follower_gravity.model import GravityModel

Vec6 = ct.c_float * 6


def load_c(directory):
    libpath = Path(directory) / "gravity.so"
    subprocess.run([
        *shlex.split(os.getenv("CC", "cc")), "-std=c11", "-O2", "-Wall", "-Wextra",
        "-Werror", "-pedantic", "-shared", "-fPIC", str(FW / "app/gravity_model.c"),
        "-lm", "-o", str(libpath),
    ], check=True)
    compute = ct.CDLL(str(libpath)).gravity_compute
    compute.argtypes = [ct.POINTER(ct.c_float), ct.c_float, ct.c_float, ct.POINTER(ct.c_float)]
    compute.restype = ct.c_bool
    return compute


def check_parity(compute):
    cfg = yaml.safe_load((ROS_SRC / "follower_gravity/config/follower.gravity.yaml").read_text())
    model = GravityModel(ROS_SRC / "follower_description/urdf" / cfg["model"],
                         gravity=cfg["gravity_vector"], payload=cfg["payload"])
    base_gains = np.asarray(cfg["controller"]["gravity_gains"])
    payload_gains = np.asarray(cfg["payload"]["gravity_gains"])
    poses = np.vstack([np.zeros(6), np.ones(6), -np.ones(6),
                       np.random.default_rng(2026).uniform(-6.28, 6.28, (256, 6))])
    max_error, count = 0.0, 0
    for pose in poses:
        angles = Vec6(*pose)
        for opening in (0.0, -0.029, -0.058):
            opening = ct.c_float(opening).value
            # Compute expected torques at the exact float32 inputs received by C.
            base, payload = model.compute_parts(list(angles), opening)
            for scale in (0.0, 0.125, 0.5, 1.0):
                out = Vec6()
                assert compute(angles, opening, scale, out), (pose, opening, scale)
                expected = base_gains * base + scale * payload_gains * payload
                np.testing.assert_allclose(list(out), expected, atol=2e-5, rtol=0,
                                           err_msg=f"q={pose}, J6L={opening}, scale={scale}")
                max_error = max(max_error, float(np.max(np.abs(out[:] - expected))))
                count += 1
    print(f"ROS Pinocchio vs C: {count} cases, max absolute error {max_error:.3g} Nm")


def check_invalid(compute):
    q = Vec6()
    out = Vec6(1, 2, 3, 4, 5, 6)
    for invalid in (float("nan"), float("inf"), -float("inf")):
        for i in range(6):
            bad_q = Vec6(*q)
            bad_q[i] = invalid
            assert not compute(bad_q, 0, 0, out)
        assert not compute(q, invalid, 0, out)
        assert not compute(q, 0, invalid, out)
    for left in (-0.059, 0.001):
        assert not compute(q, left, 0, out)
    for scale in (-0.001, 1.001):
        assert not compute(q, 0, scale, out)
    assert not compute(None, 0, 0, out)
    assert not compute(q, 0, 0, None)
    assert list(out) == [1, 2, 3, 4, 5, 6]


if __name__ == "__main__":
    subprocess.run([sys.executable, str(FW / "tools/generate_gravity.py"), "--check"], check=True)
    with TemporaryDirectory() as temp:
        compute = load_c(temp)
        check_parity(compute)
        check_invalid(compute)
