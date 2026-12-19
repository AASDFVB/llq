from pathlib import Path
import copy
import xml.etree.ElementTree as ET
import pytest
import yaml
from dual_arm_bringup.configuration import compose, validate, NAMES

ROOT = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((ROOT/'config/mock.yaml').read_text())
MODEL = ROOT.parent/'dual_arm_description/urdf/leader.urdf'


def test_reference_runtime_composes_same_policy_and_preserves_gains():
    cfg = copy.deepcopy(CFG)
    cfg['reference_runtime'] = True
    cfg['controller']['kp'] = [0.3]*7
    xml, manager, params = compose(MODEL.read_text(), cfg, MODEL)
    root = ET.fromstring(xml)
    assert root.find('ros2_control/hardware/param[@name="reference_runtime"]').text == 'true'
    assert params['reference_runtime'] is True
    assert params['kp'] == [0.3]*7
    assert params['kd'] == cfg['controller']['kd']
    assert manager['update_rate'] == 200


@pytest.mark.parametrize('value', ['false', 1, None])
def test_reference_runtime_must_be_boolean(value):
    cfg = copy.deepcopy(CFG)
    cfg['reference_runtime'] = value
    with pytest.raises(ValueError):
        validate(cfg)


def test_reference_runtime_refuses_serial_transport():
    cfg = copy.deepcopy(CFG)
    cfg.update(transport='damiao', device='/not-opened', reference_runtime=True)
    with pytest.raises(ValueError):
        validate(cfg, real=True)


def test_mock_composition():
    xml, manager, params = compose(MODEL.read_text(), CFG, MODEL)
    root = ET.fromstring(xml)
    assert len(root.findall('ros2_control/joint')) == 7
    assert manager['update_rate'] == 200
    assert params['joints'] == NAMES
    assert 'lower_limits' not in params and 'upper_limits' not in params
    assert params['kp'] == [0.0]*7
    assert params['kd'] == CFG['controller']['kd']
    for joint in root.findall('ros2_control/joint'):
        assert [c.attrib['name'] for c in joint.findall('command_interface')] == ['position','velocity','kp','kd','effort']
        assert joint.find('param[@name="soft_upper"]') is None
    assert root.find('ros2_control/hardware/param[@name="transport"]').text == 'mock'


def test_real_checklist_is_informational():
    real = yaml.safe_load((ROOT/'config/hardware.uncommissioned.yaml').read_text())
    assert real['commissioned'] is False
    real['device'] = '/not-opened-pure-validation'
    validate(real, real=True)
    real['device'] = ''
    with pytest.raises(ValueError):
        validate(real, real=True)


def test_real_home_requires_explicit_standalone_verified_strict_profile():
    cfg = yaml.safe_load((ROOT/'config/hardware.uncommissioned.yaml').read_text())
    cfg.update(transport='socketcan', device='can0', reference_runtime=False)
    args = MODEL.read_text(), cfg, MODEL
    assert not compose(*args, real=True, with_follower=False)[2]['home_enabled']
    with pytest.raises(ValueError, match='verified commissioning'):
        compose(*args, real=True, with_follower=False, enable_home=True)
    cfg['commissioning'] = dict.fromkeys((
        'motor_ranges_verified', 'calibration_verified', 'mechanical_limits_verified',
        'motor_timeout_verified', 'support_and_power_cut_ready'), True)
    assert compose(*args, real=True, with_follower=False, enable_home=True)[2]['home_enabled']
    with pytest.raises(ValueError, match='standalone leader'):
        compose(*args, real=True, with_follower=True, enable_home=True)
    cfg['reference_runtime'] = True
    with pytest.raises(ValueError, match='strict runtime'):
        compose(*args, real=True, with_follower=False, enable_home=True)


@pytest.mark.parametrize('key,value', [('scale', 0), ('direction', 0), ('offset', float('nan')), ('effort_limit', 100)])
def test_invalid_joint(key, value):
    cfg = copy.deepcopy(CFG)
    cfg['joints'][0][key] = value
    with pytest.raises(ValueError):
        validate(cfg)


def test_mock_cannot_open_device():
    cfg = copy.deepcopy(CFG)
    cfg['transport'] = 'damiao'
    with pytest.raises(ValueError):
        validate(cfg)


def test_model_resources_and_seven_dof():
    root = ET.parse(MODEL).getroot()
    assert [j.attrib['name'] for j in root.findall('joint')] == NAMES
    for mesh in root.findall('.//mesh'):
        uri = mesh.attrib['filename']
        assert uri.startswith('package://dual_arm_description/')
        assert (MODEL.parents[1]/uri.split('package://dual_arm_description/')[1]).is_file()


@pytest.mark.parametrize('old_key', ['damping','hold_kp','hold_kd','soft_limit_gain'])
def test_removed_modes_rejected(old_key):
    cfg = copy.deepcopy(CFG)
    cfg['controller'][old_key] = 0.0
    with pytest.raises(ValueError):
        validate(cfg)


def test_motor_side_gain_limit():
    cfg = copy.deepcopy(CFG)
    cfg['joints'][0]['scale'] = 2.0
    cfg['controller']['kd'][0] = 2.0
    with pytest.raises(ValueError):
        validate(cfg)


def test_motor_timeout_confirmation_is_not_a_launch_gate():
    cfg = yaml.safe_load((ROOT/'config/hardware.uncommissioned.yaml').read_text())
    cfg['commissioned'] = True
    cfg['device'] = '/not-opened-pure-validation'
    cfg['commissioning'] = {k: True for k in cfg['commissioning']}
    cfg['commissioning']['motor_timeout_verified'] = False
    assert validate(cfg, real=True)['commissioning']['motor_timeout_verified'] is False
    cfg['commissioning'].pop('motor_timeout_verified')
    validate(cfg, real=True)
    cfg['commissioning']['support_and_power_cut_ready'] = False
    validate(cfg, real=True)
    cfg['device'] = ''
    with pytest.raises(ValueError):
        validate(cfg, real=True)


def test_hold_axes_preserved():
    mirror = yaml.safe_load((ROOT/'config/mirror.yaml').read_text())
    assert mirror['mirror_node']['ros__parameters']['hold_joints'] == [4, 6]
