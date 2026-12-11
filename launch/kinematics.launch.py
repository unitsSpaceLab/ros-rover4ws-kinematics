import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Launch arguments
    arg_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation time"
    )
    arg_python_venv_prefix = DeclareLaunchArgument(
        "env",
        default_value=TextSubstitution(text=(os.path.join(os.environ['HOME'],"p314Venv/bin/python3"))),
        description="Absolute path to the python environment to use"
    )
    arg_kinematics_ns = DeclareLaunchArgument(
        "ns_kinematic",
        default_value=TextSubstitution(text="Archimede"),
        description="Namespace of the kinematics node"
    )
    arg_msg_type = DeclareLaunchArgument(
        "use_dynamixel_msg",
        default_value="false",
        description="Use DynamixelParameters1 (true) or Actuators (false) message type for cmd_vel_motors topic"
    )
    arg_param_file = DeclareLaunchArgument(
        "param_file",
        default_value=TextSubstitution(text=os.path.join(get_package_share_directory('robot4ws_kinematics'),'config','config.yaml')),
        description="Path to the parameter file"
    )

    # Node launcher
    kinematic_node = Node(
        name='kinematic_node',
        package='robot4ws_kinematics',
        namespace=LaunchConfiguration('ns_kinematic'),
        executable='rover_kinematic_node.py',
        parameters=[LaunchConfiguration('param_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'use_dynamixel_msg': LaunchConfiguration('use_dynamixel_msg')}],
        prefix=[LaunchConfiguration('env')],
        output='screen',
        emulate_tty = True,
        respawn=False,
    )

    return LaunchDescription([
        arg_python_venv_prefix,
        arg_kinematics_ns,
        arg_param_file,
        arg_use_sim_time,
        arg_msg_type,
        kinematic_node,
    ])
