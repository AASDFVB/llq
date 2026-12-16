"""Explicit real profile only; hardware/controller start inactive, never auto-enable."""
from dual_arm_bringup.launching import control_launch


def generate_launch_description():
    return control_launch(real=True)
