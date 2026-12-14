from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = 'a200_0305'
    root = Path(__file__).resolve().parents[1]  # module root
    params_file = str(root / 'config' / 'husky_nav2.yaml')
    bt_dir = root / 'config' / 'behavior_trees'
    # Default Nav2 trees minus the BackUp recovery (see the XML files).
    bt_params = {
        'default_nav_to_pose_bt_xml':
            str(bt_dir / 'navigate_to_pose_w_replanning_and_recovery.xml'),
        'default_nav_through_poses_bt_xml':
            str(bt_dir / 'navigate_through_poses_w_replanning_and_recovery.xml'),
    }
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    servers = [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_smoother', 'smoother_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_waypoint_follower', 'waypoint_follower'),
    ]
    nodes = []
    for package, name in servers:
        remaps = tf_remaps
        if name in ('controller_server', 'behavior_server'):
            remaps = tf_remaps + [('cmd_vel', cmd_vel_topic)]
        if name == 'waypoint_follower':
            # Jazzy's GPS waypoint client calls the absolute /fromLL; navsat_transform is namespaced.
            remaps = tf_remaps + [('/fromLL', 'fromLL')]
        nodes.append(Node(
            package=package,
            executable=name,
            name=name,
            namespace=namespace,
            parameters=[params_file] + ([bt_params] if name == 'bt_navigator' else []),
            remappings=remaps,
            output='screen',
        ))

    return LaunchDescription([
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='nav2_test_cmd_vel',
            description='Velocity output. Use cmd_vel to send commands to the Husky.',
        ),
        DeclareLaunchArgument(
            'bond_timeout',
            default_value='20.0',
            description='Lifecycle bond timeout in seconds.',
        ),
        *nodes,
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            namespace=namespace,
            parameters=[{
                'autostart': True,
                'bond_timeout': ParameterValue(
                    LaunchConfiguration('bond_timeout'), value_type=float
                ),
                'node_names': [name for _, name in servers],
            }],
            output='screen',
        ),
        # Latched nav2/mode ("drive" when velocity goes to cmd_vel, else "test") for the GUI goal
        # relay. It lives exactly as long as Nav2, so a missing mode means Nav2 is not running.
        ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '-r', '1', '--qos-durability', 'transient_local',
                 '--qos-depth', '1', f'/{namespace}/nav2/mode', 'std_msgs/msg/String',
                 ['{data: ', PythonExpression(
                     ["'drive' if '", cmd_vel_topic, "' == 'cmd_vel' else 'test'"]), '}']],
            output='log',
        ),
    ])
