import os
from launch.actions import TimerAction
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("c3po", package_name="robot_moveit_config")
        .robot_description(mappings={"use_gazebo": "true"})
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )
    ld = generate_move_group_launch(moveit_config)

    script = os.path.expanduser("/home/chandan_gupta/scripts/scene.py")
    ld.add_action(TimerAction(
        period=5.0,  
        actions=[Node(package="robot_moveit_config", executable="scene.py",
                  arguments=["add"], output="screen")],
    ))
    return ld
