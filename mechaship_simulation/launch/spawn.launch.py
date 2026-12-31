import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile


def generate_launch_description():
    # 파라미터 폴더
    pkg_share_dir_param = os.path.join(
        get_package_share_directory("mechaship_simulation"), "param"
    )

    world_name = os.environ.get("WORLD_NAME", "empty")
    spawn_path = os.path.join(pkg_share_dir_param, f"spawn_{world_name}.yaml")
    if not os.path.isfile(spawn_path):
        spawn_path = os.path.join(pkg_share_dir_param, "spawn.yaml")

    spawn_parameter = LaunchConfiguration("spawn_parameter", default=spawn_path)
    spawn_launch_arg = DeclareLaunchArgument(
        "spawn_parameter", default_value=spawn_parameter
    )

    # YAML 파일 내 환경변수(WORLD_NAME, MODEL_NAME) 치환
    spawn_params = ParameterFile(spawn_parameter, allow_substs=True)

    # Gazebo에 로봇 불러오기
    spawn_entity_node = Node(
        executable="create",
        package="ros_gz_sim",
        name="create",
        namespace="",
        parameters=[spawn_params],
        emulate_tty=True,
        # output="screen", # debug
    )

    # Gazebo reset 시 로봇 모델 respawn
    respawn_manager_node = Node(
        executable="respawn_manager_node.py",
        package="mechaship_simulation",
        name="respawn_manager",
        namespace="",
        parameters=[spawn_params],
        emulate_tty=True,
        # output="screen", # debug
    )

    return LaunchDescription(
        [spawn_launch_arg, spawn_entity_node, respawn_manager_node]
    )
