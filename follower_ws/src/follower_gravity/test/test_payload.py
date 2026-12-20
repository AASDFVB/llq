from pathlib import Path
import numpy as np
import pinocchio as pin
import pytest
from follower_gravity.model import GravityModel


URDF = Path(__file__).resolve().parents[2] / 'follower_description/urdf/follower.urdf'


def test_optional_payload_adds_gravity_torque_from_mass_and_com():
    com = [0.01, -0.02, 0.06]
    payload = {'mass_kg': 2.2, 'com_in_frame_m': com, 'frame': 'j5_Link'}
    base = GravityModel(URDF)
    loaded = GravityModel(URDF, payload=payload)
    q = [0.2, -0.5, 0.8, 0.3, -0.4, 0.2]
    gravity = np.array([0., 0., -9.81])
    independent = pin.buildModelFromUrdf(str(URDF))
    data = independent.createData()
    frame_id = independent.getFrameId('j5_Link')

    def payload_potential(pos):
        q_full = pin.neutral(independent)
        for i, value in enumerate(pos):
            q_full[independent.joints[independent.getJointId(f'J{i}')].idx_q] = value
        pin.forwardKinematics(independent, data, q_full)
        pin.updateFramePlacements(independent, data)
        world_com = data.oMf[frame_id].act(np.asarray(com))
        return -2.2 * gravity.dot(world_com)

    gradient = []
    for i in range(6):
        delta = np.zeros(6)
        delta[i] = 1e-6
        gradient.append((payload_potential(np.asarray(q) + delta)
                         - payload_potential(np.asarray(q) - delta)) / 2e-6)
    delta_torque = np.asarray(loaded.compute(q)) - np.asarray(base.compute(q))
    assert delta_torque == pytest.approx(gradient, abs=2e-7, rel=2e-6)
    assert np.all(np.isfinite(delta_torque))
    assert loaded.payload == payload


def test_payload_is_optional_and_disabled_by_default():
    base = GravityModel(URDF)
    explicit = GravityModel(URDF, payload=None)
    q = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    assert base.compute(q) == explicit.compute(q)
    assert base.payload is None and explicit.payload is None


def test_payload_validation():
    with pytest.raises(ValueError):
        GravityModel(URDF, payload={'mass_kg': 2.2})
    with pytest.raises(ValueError):
        GravityModel(URDF, payload={'mass_kg': -1, 'com_in_frame_m': [0, 0, 0]})
    with pytest.raises(ValueError):
        GravityModel(URDF, payload={'mass_kg': 2.2, 'com_in_frame_m': [0, 0, 0],
                                   'frame': 'not_a_frame'})


def test_zero_mass_payload_has_no_effect():
    base = GravityModel(URDF)
    zero = GravityModel(URDF, payload={'mass_kg': 0.0, 'com_in_frame_m': [0, 0, 0]})
    q = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6]
    assert zero.compute(q) == pytest.approx(base.compute(q))


def test_payload_scale_blends_between_unloaded_and_loaded():
    payload = {'mass_kg': 2.2, 'com_in_frame_m': [0.01, -0.02, 0.06]}
    base = GravityModel(URDF)
    loaded = GravityModel(URDF, payload=payload)
    q = [0.2, -0.5, 0.8, 0.3, -0.4, 0.2]
    g0 = np.asarray(base.compute(q))
    g1 = np.asarray(loaded.compute(q, payload_scale=1.0))
    assert loaded.compute(q, payload_scale=0.0) == pytest.approx(g0)
    assert loaded.compute(q, payload_scale=0.5) == pytest.approx((g0 + g1) / 2)
    with pytest.raises(ValueError):
        loaded.compute(q, payload_scale=1.1)


def test_payload_parts_and_independent_gain_weighting():
    from follower_gravity.control import weighted_gravity
    payload = {'mass_kg': 2.2, 'com_in_frame_m': [0.01, -0.02, 0.06]}
    model = GravityModel(URDF, payload=payload)
    q = [0.2, -0.5, 0.8, 0.3, -0.4, 0.2]
    base, load = model.compute_parts(q)
    assert model.compute(q, payload_scale=0.5) == pytest.approx(
        [b + 0.5 * p for b, p in zip(base, load)])
    normal = [0.0, 1.15, 1.0, 1.2, 1.0, 0.0]
    payload_gains = [0.0, 0.5, 2.0, 1.0, 0.0, 1.0]
    weighted = weighted_gravity(base, load, normal, payload_gains, 0.5)
    assert weighted == pytest.approx(
        [base[i]*normal[i] + 0.5*load[i]*payload_gains[i] for i in range(6)])
