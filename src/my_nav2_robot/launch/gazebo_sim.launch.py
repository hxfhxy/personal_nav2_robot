"""Run only the simulation using config/launch.json."""

from my_nav2_robot.launch_setup import launch_robot


def generate_launch_description():
    return launch_robot('simulation')
