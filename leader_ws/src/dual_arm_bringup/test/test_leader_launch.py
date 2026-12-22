"""Construct launch actions only. Never execute nodes or open hardware."""
from pathlib import Path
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


def test_leader_only_nodes(tmp_path):
    cfg = yaml.safe_load((ROOT/'config/hardware.uncommissioned.yaml').read_text())
    cfg['commissioned'] = True
    cfg['device'] = '/not-opened-in-this-test'
    cfg['commissioning'] = {k: True for k in cfg['commissioning']}
    profile = tmp_path/'profile.yaml'
    profile.write_text(yaml.safe_dump(cfg))
    # Deliberately no follower_port/mirror_profile substitutions in context:
    # the legacy mirror path no longer exists.
    actions = _control(context(profile), real=True)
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
    actions = _control(context(profile), real=True)
    assert len([a for a in actions if isinstance(a, Node)]) == 5


def test_mock_launch_has_no_follower_node(tmp_path):
    cfg = yaml.safe_load((ROOT/'config/mock.yaml').read_text())
    profile = tmp_path/'mock.yaml'
    profile.write_text(yaml.safe_dump(cfg))
    actions = _control(context(profile), real=False)
    nodes = [a for a in actions if isinstance(a, Node)]
    assert len(nodes) == 5
    assert all(a.node_package != 'dual_arm_teleop' for a in nodes)
