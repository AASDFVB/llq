#!/usr/bin/env python3
"""Offline numerical comparison; no ROS nodes, CAN imports, or hardware access.

The caller explicitly supplies the read-only legacy algorithm and current URDF.
The reference module's top level is AST-checked before executing its definitions.
"""
import argparse
import ast
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import random
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--probe', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    source = args.reference.read_text()
    tree = ast.parse(source)
    for item in tree.body:
        if isinstance(item, (ast.FunctionDef, ast.ClassDef)):
            continue
        if isinstance(item, ast.Expr) and isinstance(item.value, ast.Constant) and isinstance(item.value.value, str):
            continue
        if isinstance(item, ast.Import) and all(n.name == 'math' for n in item.names):
            continue
        if isinstance(item, ast.Import) and all(n.name == 'xml.etree.ElementTree' for n in item.names):
            continue
        if isinstance(item, ast.Assign) and all(isinstance(t, ast.Name) and t.id == 'G0' for t in item.targets) and isinstance(item.value, ast.Constant):
            continue
        raise RuntimeError(f'Reference has unexpected top-level statement at line {item.lineno}')
    spec = importlib.util.spec_from_file_location('readonly_legacy_gravity', args.reference)
    reference = importlib.util.module_from_spec(spec)
    # Avoid writing __pycache__ to the reference project.
    exec(compile(source, str(args.reference), 'exec'), reference.__dict__)
    arm = reference.ArmModel(str(args.model))
    if arm.n != 7:
        raise RuntimeError(f'Expected seven-axis reference chain, got {arm.n}')
    rng = random.Random(20261215)
    poses = [[0.0] * 7]
    for axis in range(7):
        for angle in (-1.0, -0.3, 0.3, 1.0):
            pose = [0.0] * 7
            pose[axis] = angle
            poses.append(pose)
    poses += [[rng.uniform(-2.0, 2.0) for _ in range(7)] for _ in range(100)]
    text = ''.join(' '.join(map(str, q)) + '\n' for q in poses)
    process = subprocess.run([str(args.probe.resolve()), str(args.model.resolve())],
                             input=text, text=True, capture_output=True, check=True)
    actual = [[float(x) for x in line.split()] for line in process.stdout.splitlines()]
    expected = [arm.gravity_torque(q) for q in poses]
    if len(actual) != len(poses) or any(len(g) != 7 for g in actual):
        raise RuntimeError('Malformed C++ probe output')
    errors = [[abs(a-b) for a, b in zip(g, r)] for g, r in zip(actual, expected)]
    maximum = max(max(row) for row in errors)
    rms = math.sqrt(sum(e*e for row in errors for e in row) / (len(poses) * 7))
    result = {
        'model': str(args.model.resolve()),
        'model_sha256': hashlib.sha256(args.model.read_bytes()).hexdigest(),
        'reference': str(args.reference.resolve()),
        'reference_sha256': hashlib.sha256(source.encode()).hexdigest(),
        'reference_top_level': 'Verified: docstring, math/XML imports, G0 constant, class/function definitions only; no hardware test executed',
        'comparison': 'C++ GravityModel Pinocchio generalized gravity vs legacy ArmModel.gravity_torque; URDF coordinates, no motor signs/offsets/gain',
        'poses': len(poses), 'random_seed': 20261215, 'tolerance_nm': 1e-10,
        'max_absolute_error_nm': maximum, 'rms_error_nm': rms,
        'max_axis_errors_nm': [max(row[i] for row in errors) for i in range(7)],
        'passed': maximum <= 1e-10,
        'zero_pose_pinocchio_nm': actual[0], 'zero_pose_reference_nm': expected[0],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
