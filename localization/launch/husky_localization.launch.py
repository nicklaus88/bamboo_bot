"""GPS localization (navsat_transform + global EKF) for Husky a200-0305.

Run on the robot after Clearpath's services are up:
    source /etc/clearpath/setup.bash
    ros2 launch ./launch/husky_localization.launch.py
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROOT = Path(__file__).resolve().parents[1]  # module root


def generate_launch_description():
    namespace = 'a200_0305'
    params = str(ROOT / 'config' / 'husky_localization.yaml')
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true when replaying a bag with --clock'),
        DeclareLaunchArgument('manual_heading_deg', default_value='nan',
                              description='TEST ONLY: assumed ENU heading (0 = east, 90 = north) for a parked robot'),
        Node(
            executable=str(ROOT / 'nodes' / 'gps_heading_init.py'),
            name='gps_heading_init', namespace=namespace,
            parameters=[params, sim_time, {'manual_heading_deg': ParameterValue(
                LaunchConfiguration('manual_heading_deg'), value_type=float)}],
            remappings=[('gps/fix', 'sensors/gps_0/fix'),
                        ('gps/vel', 'sensors/gps_0/vel'),
                        ('odometry/filtered', 'platform/odom/filtered')],
            output='screen',
        ),
        Node(
            package='robot_localization', executable='navsat_transform_node',
            name='navsat_transform', namespace=namespace,
            parameters=[params, sim_time],
            remappings=tf_remaps + [('imu', 'gps_heading/imu'),
                                    ('gps/fix', 'sensors/gps_0/fix'),
                                    ('odometry/filtered', 'odometry/global')],
            output='screen',
        ),
        Node(
            package='robot_localization', executable='ekf_node',
            name='ekf_global', namespace=namespace,
            parameters=[params, sim_time],
            remappings=tf_remaps + [('odometry/filtered', 'odometry/global')],
            output='screen',
        ),
    ])
