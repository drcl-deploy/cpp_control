"""G1 keyframe PD: viser scrubber pushes a keyframe, A ramps the joints to it.

    ros2 launch cpp_control g1_keyframe_pd.launch.py motion:=/path/to/motion.npz
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gains = os.path.join(get_package_share_directory('cpp_control'), 'config', 'locomotion', 'g1.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('motion', description='motion.npz to scrub'),
        DeclareLaunchArgument('map', default_value='', description="joint map json ('' = map.json beside the npz, else motor order)"),
        DeclareLaunchArgument('config_path', default_value=gains, description='kps/kds (same as nominal pose)'),
        DeclareLaunchArgument('interp_time', default_value='3.0', description='ramp seconds after A'),
        DeclareLaunchArgument('port', default_value='8080', description='viser port'),
        DeclareLaunchArgument('offset', default_value='',
                              description="deg on top of the clip, e.g. 'left_wrist_yaw_joint=90,right_wrist_roll_joint=-10'"),
        DeclareLaunchArgument('viewer', default_value='true'),

        Node(package='cpp_control', executable='g1_keyframe_pd_node', name='g1_keyframe_pd_node',
             output='screen',
             parameters=[{'config_path': Arg('config_path'), 'interp_time': ParameterValue(Arg('interp_time'), value_type=float)}]),
        Node(package='cpp_control', executable='keyframe_viewer.py', name='keyframe_viewer',
             output='screen', condition=IfCondition(Arg('viewer')),
             arguments=[Arg('motion'), '--map', Arg('map'), '--port', Arg('port'), '--offset', Arg('offset')]),
    ])
