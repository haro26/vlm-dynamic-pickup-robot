"""detector_node와 tracker_node를 켠다."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default = os.path.join(get_package_share_directory('vdp_perception'),
                           'config', 'perception.yaml')
    cfg = LaunchConfiguration('config')
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    frame = {'target_frame': LaunchConfiguration('target_frame')}
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default, description='설정 파일 경로'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('target_frame', default_value='odom',
                              description='출력 좌표계 (SLAM이 있으면 map)'),
        Node(package='vdp_perception', executable='detector_node', name='detector_node',
             output='screen', parameters=[cfg, sim]),
        Node(package='vdp_perception', executable='tracker_node', name='tracker_node',
             output='screen', parameters=[cfg, sim, frame]),
    ])
