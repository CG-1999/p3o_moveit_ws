from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_moveit_rviz_launch


def generate_launch_description():
    moveit_config = (MoveItConfigsBuilder("c3po", package_name="robot_moveit_config")
    .robot_description(mappings={"use_gazebo": "true"})
    .to_moveit_configs()
    )
    return generate_moveit_rviz_launch(moveit_config)
