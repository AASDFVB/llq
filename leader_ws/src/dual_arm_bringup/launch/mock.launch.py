"""No devices: deterministic mock transport; no follower path, no automatic follow."""
from dual_arm_bringup.launching import control_launch


def generate_launch_description():
    return control_launch(real=False)
