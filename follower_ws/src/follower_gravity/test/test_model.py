"""Offline model verification; no ROS graph, serial port or CAN bus is used."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import pytest

from follower_gravity import GravityModel, compute_outputs


URDF = Path(__file__).resolve().parents[2] / "follower_description/urdf/follower.urdf"


def write_robot(tmp_path, mutate=None):
    """Six scalar arm joints; only J0 carries a 2 kg, 0.4 m pendulum."""
    root = ET.Element("robot", name="analytical_pendulum")
    ET.SubElement(root, "link", name="base")
    for i in range(6):
        link = ET.SubElement(root, "link", name=f"link{i}")
        if i == 0:
            inertial = ET.SubElement(link, "inertial")
            ET.SubElement(inertial, "origin", xyz="0.4 0 0")
            ET.SubElement(inertial, "mass", value="2")
            ET.SubElement(inertial, "inertia", ixx="0.01", iyy="0.02", izz="0.02",
                          ixy="0", ixz="0", iyz="0")
        joint = ET.SubElement(root, "joint", name=f"J{i}", type="revolute")
        ET.SubElement(joint, "parent", link="base" if i == 0 else f"link{i - 1}")
        ET.SubElement(joint, "child", link=f"link{i}")
        ET.SubElement(joint, "axis", xyz="0 1 0")
        ET.SubElement(joint, "limit", lower="-6.3", upper="6.3", effort="100", velocity="10")
    for suffix in ("L", "R"):
        ET.SubElement(root, "link", name=f"finger{suffix}")
        joint = ET.SubElement(root, "joint", name=f"J6{suffix}", type="prismatic")
        ET.SubElement(joint, "parent", link="link5")
        ET.SubElement(joint, "child", link=f"finger{suffix}")
        ET.SubElement(joint, "axis", xyz="0 1 0")
        ET.SubElement(joint, "limit", lower="-0.1", upper="0.1", effort="10", velocity="1")
        if suffix == "R":
            ET.SubElement(joint, "mimic", joint="J6L", multiplier="-1", offset="0")
    if mutate:
        mutate(root)
    path = tmp_path / "pendulum.urdf"
    ET.ElementTree(root).write(path, encoding="unicode")
    return path


@pytest.mark.parametrize("angle", [-2.1, -0.8, 0.0, 0.6, 2.8])
def test_analytical_pendulum(tmp_path, angle):
    model = GravityModel(write_robot(tmp_path))
    # Positive rotation about +Y lowers the COM: U=-m*g*l*sin(q).
    assert model.compute([angle, 0, 0, 0, 0, 0]) == pytest.approx(
        [-2 * 9.81 * 0.4 * np.cos(angle), 0, 0, 0, 0, 0], abs=1e-12)


def test_analytical_custom_gravity_and_zero_gravity(tmp_path):
    path = write_robot(tmp_path)
    q = [0.4, 0, 0, 0, 0, 0]
    assert GravityModel(path, gravity=(0, 0, 0)).compute(q) == [0] * 6
    assert GravityModel(path, gravity=(0, 0, -2)).compute(q)[0] == pytest.approx(
        -2 * 2 * 0.4 * np.cos(0.4))


@pytest.mark.parametrize("gripper", [0, -0.031, -0.058])
def test_original_urdf_against_potential_gradient(gripper):
    gravity = np.array([0.4, -0.8, -9.7])
    model = GravityModel(URDF, gravity=gravity, gripper_position=gripper)
    independent = pin.buildModelFromUrdf(str(URDF))
    data = independent.createData()
    rng = np.random.default_rng(73021)

    def potential(positions):
        q = pin.neutral(independent)
        for i, value in enumerate(positions):
            q[independent.joints[independent.getJointId(f"J{i}")].idx_q] = value
        q[independent.joints[independent.getJointId("J6L")].idx_q] = gripper
        q[independent.joints[independent.getJointId("J6R")].idx_q] = -gripper
        pin.forwardKinematics(independent, data, q)
        # Compute potential independently from world COM positions, rather than
        # invoking the generalized-gravity algorithm again.
        return -sum(inertia.mass * gravity.dot(placement.act(inertia.lever))
                    for inertia, placement in zip(independent.inertias, data.oMi))

    for _ in range(15):
        q = rng.uniform(-2.5, 2.5, 6)
        gradient = []
        for axis in range(6):
            delta = np.zeros(6)
            delta[axis] = 1e-6
            gradient.append((potential(q + delta) - potential(q - delta)) / 2e-6)
        assert model.compute(q) == pytest.approx(gradient, abs=2e-8, rel=2e-7)


def test_explicit_gripper_coordinates_and_repeatability():
    model = GravityModel(URDF, gripper_position=-0.025)
    first = model.compute([0.2] * 6)
    assert model._q[model._q_indices["J6L"]] == -0.025
    assert model._q[model._q_indices["J6R"]] == 0.025
    model.compute([-0.8] * 6)
    assert model.compute([0.2] * 6) == first
    assert isinstance(first, list) and all(isinstance(t, float) for t in first)


def test_joint_mapping_uses_names_not_document_order(tmp_path):
    # Put J1 before J0 in a branched tree so Pinocchio's internal order changes.
    def branch(root):
        for i in range(1, 6):
            root.find(f"joint[@name='J{i}']/parent").set("link", "base")
        root.find("joint[@name='J0']").set("name", "temporary")
        root.find("joint[@name='J1']").set("name", "J0")
        root.find("joint[@name='temporary']").set("name", "J1")
    model = GravityModel(write_robot(tmp_path, branch))
    result = model.compute([0.1, 0.7, -0.2, 0.4, 0.6, -0.1])
    assert result == pytest.approx([0, -2 * 9.81 * 0.4 * np.cos(0.7), 0, 0, 0, 0])


class FixedModel:
    def __init__(self, values):
        self.values = values

    def compute(self, positions):
        return self.values


def test_conversion_gain_limits_and_saturation():
    result = compute_outputs(FixedModel([2, -3, 4, -5, 0, 2]), [0] * 6,
                             [2, 1, 0.5, -1, 1, 0], [3, 3, 8, 4, 0, 1],
                             [1, -1, -1, 1, 1, -1], [2, 3, 4, 5, 1, 6])
    assert result == {"raw_joint": [2, -3, 4, -5, 0, 2],
                      "joint": [3, -3, 2, 4, 0, 0],
                      "motor": [1.5, 1, -0.5, 0.8, 0, 0],
                      "saturated": [True, False, False, True, False, False]}
    assert all(type(value) is bool for value in result["saturated"])


@pytest.mark.parametrize("bad", [[0] * 5, [0] * 7, [[0]] * 6,
                                 [0, 0, np.nan, 0, 0, 0], [np.inf] * 6,
                                 [-np.inf] * 6, None, "123456", ["bad"] * 6])
def test_invalid_positions(bad):
    with pytest.raises(ValueError):
        GravityModel(URDF).compute(bad)


@pytest.mark.parametrize("parameter", ["positions", "gains", "limits", "directions", "ratios"])
@pytest.mark.parametrize("bad", [[1] * 5, [[1]] * 6, [np.nan] * 6, [np.inf] * 6])
def test_output_vectors_must_be_six_finite_numbers(parameter, bad):
    kwargs = dict(positions=[0] * 6, gains=[1] * 6, limits=[10] * 6,
                  directions=[1] * 6, ratios=[2] * 6)
    kwargs[parameter] = bad
    with pytest.raises(ValueError):
        compute_outputs(FixedModel([1] * 6), **kwargs)


@pytest.mark.parametrize("parameter,bad", [
    ("limits", [-1] * 6), ("directions", [0] * 6),
    ("directions", [0.5] * 6), ("ratios", [0] * 6), ("ratios", [-1] * 6),
])
def test_output_parameter_constraints(parameter, bad):
    kwargs = dict(positions=[0] * 6, gains=[1] * 6, limits=[10] * 6,
                  directions=[1] * 6, ratios=[2] * 6)
    kwargs[parameter] = bad
    with pytest.raises(ValueError):
        compute_outputs(FixedModel([1] * 6), **kwargs)


@pytest.mark.parametrize("raw", [[np.nan] * 6, [np.inf] * 6, [1] * 5])
def test_invalid_computed_torques(raw):
    with pytest.raises(ValueError):
        compute_outputs(FixedModel(raw), [0] * 6, [1] * 6, [10] * 6, [1] * 6, [1] * 6)


def test_overflow_is_rejected():
    with pytest.raises(ValueError, match="overflow"):
        compute_outputs(FixedModel([1e308] * 6), [0] * 6, [2] * 6,
                        [10] * 6, [1] * 6, [1] * 6)
    with pytest.raises(ValueError, match="overflow"):
        compute_outputs(FixedModel([10] * 6), [0] * 6, [1] * 6,
                        [10] * 6, [1] * 6, [1e-320] * 6)


@pytest.mark.parametrize("gravity", [[0, 0], [0, np.nan, -9.81], [0, 0, np.inf]])
def test_invalid_gravity(gravity):
    with pytest.raises(ValueError):
        GravityModel(URDF, gravity=gravity)


@pytest.mark.parametrize("position", [np.nan, np.inf, 0.001, -0.059])
def test_invalid_gripper(position):
    with pytest.raises(ValueError):
        GravityModel(URDF, gripper_position=position)


@pytest.mark.parametrize("target,attribute,value", [
    ("link/inertial/mass", "value", "nan"),
    ("link/inertial/mass", "value", "-1"),
    ("link/inertial/mass", "value", "0"),
    ("link/inertial/inertia", "ixx", "inf"),
    ("link/inertial/inertia", "ixx", "-0.01"),
    ("link/inertial/inertia", "izz", "1"),
    ("link/inertial/inertia", "ixy", "1"),
    ("link/inertial/origin", "xyz", "0 nan 0"),
    ("joint/axis", "xyz", "0 0 0"),
    ("joint/axis", "xyz", "0 2 0"),
    ("joint/limit", "lower", "nan"),
    ("joint/limit", "upper", "-10"),
    ("joint/limit", "effort", "-1"),
    ("joint/limit", "velocity", "inf"),
    ("joint[@name='J6R']/mimic", "multiplier", "1"),
    ("joint[@name='J6R']/mimic", "offset", "0.01"),
    ("joint[@name='J6R']/mimic", "joint", "J5"),
    ("joint[@name='J6L']", "type", "revolute"),
    ("joint[@name='J5']", "name", "visual_j6"),
])
def test_invalid_model_values(tmp_path, target, attribute, value):
    path = write_robot(tmp_path, lambda root: root.find(target).set(attribute, value))
    with pytest.raises(ValueError):
        GravityModel(path)


def test_missing_and_malformed_urdf(tmp_path):
    with pytest.raises(ValueError):
        GravityModel(tmp_path / "missing.urdf")
    path = tmp_path / "bad.urdf"
    path.write_text("<robot>")
    with pytest.raises(ValueError):
        GravityModel(path)
