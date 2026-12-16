"""Construct launch actions only. Never execute nodes or open hardware."""
from pathlib import Path
import copy
import yaml
import pytest
from launch import LaunchContext
from launch_ros.actions import Node
from dual_arm_bringup.launching import _control

ROOT = Path(__file__).resolve().parents[1]


def context(profile):
    ctx = LaunchContext()
    ctx.launch_configurations.update(profile=str(profile), rviz='false')
    return ctx


def test_leader_only_no_follower_arguments_or_node(tmp_path):
    cfg = yaml.safe_load((ROOT/'config/hardware.uncommissioned.yaml').read_text())
    cfg['commissioned'] = True
    cfg['device'] = '/not-opened-in-this-test'
    cfg['commissioning'] = {k: True for k in cfg['commissioning']}
    profile = tmp_path/'profile.yaml'
    profile.write_text(yaml.safe_dump(cfg))
    # Deliberately no follower_port/mirror_profile substitutions in context.
    actions = _control(context(profile), real=True, with_follower=False)
    nodes = [a for a in actions if isinstance(a, Node)]
    assert len(nodes) == 5
    assert all(a.node_package != 'dual_arm_teleop' for a in nodes)
    # Invoke only the registered cleanup callback's filesystem seam through
    # captured launch actions is unnecessary: temp YAML is harmless evidence.


def test_leader_only_accepts_uncommissioned_metadata_without_running_nodes(tmp_path):
    cfg = yaml.safe_load((ROOT/'config/hardware.uncommissioned.yaml').read_text())
    cfg['device'] = '/not-opened-in-this-test'
    profile = tmp_path/'uncommissioned.yaml'
    profile.write_text(yaml.safe_dump(cfg))
    actions = _control(context(profile), real=True, with_follower=False)
    assert len([a for a in actions if isinstance(a, Node)]) == 5


def test_usb_profile_is_explicit_seven_axis_and_matches_firmware_placeholders():
    from dual_arm_teleop.core import MirrorCore
    p = yaml.safe_load((ROOT/'config/mirror.usb.yaml').read_text())['mirror_node']['ros__parameters']
    assert p['mock'] is False
    assert p['follower_transport'] == 'usb_cdc'
    assert p['follower_port'] == ''  # no implicit hardware selection
    assert p['hold_joints'] == []
    assert len(p['joint_names']) == len(p['follower_joint_names']) == 7
    core = MirrorCore(clock=lambda: 0.,
                      follower_lo=p['follower_limit_lo'], follower_hi=p['follower_limit_hi'],
                      hold_joints=p['hold_joints'], max_velocity=p['max_velocity'], max_step=p['max_step'])
    assert core.follower_lo == (-3.,) * 7
    assert core.follower_hi == (3.,) * 7
    assert p['follower_target_hz'] == 50.
    assert p['follower_status_hz'] == 20.
    assert p['leader_timeout'] == p['follower_timeout'] == .2
