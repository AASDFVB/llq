"""Real leader only; explicit device required; hardware/controller start inactive."""
from dual_arm_bringup.launching import control_launch


def generate_launch_description():
    return control_launch(real=True, with_follower=False)
