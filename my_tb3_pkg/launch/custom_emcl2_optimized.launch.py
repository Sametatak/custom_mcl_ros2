import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    os.environ['TURTLEBOT3_MODEL'] = 'waffle'

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_file = LaunchConfiguration('map')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    emcl2_params_file = LaunchConfiguration('emcl2_params_file')
    emcl2_supervisor_params_file = LaunchConfiguration(
        'emcl2_supervisor_params_file')
    icp_quality_params_file = LaunchConfiguration('icp_quality_params_file')
    rviz_on_start = LaunchConfiguration('rviz_on_start')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    nav2_on_start = LaunchConfiguration('nav2_on_start')
    initial_pose_on_start = LaunchConfiguration('initial_pose_on_start')
    simple_reset_on_start = LaunchConfiguration('simple_reset_on_start')
    use_icp_quality = LaunchConfiguration('use_icp_quality')
    use_emcl2_supervisor = LaunchConfiguration('use_emcl2_supervisor')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    tb3_nav2_dir = get_package_share_directory('turtlebot3_navigation2')
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    my_tb3_pkg_dir = get_package_share_directory('my_tb3_pkg')

    default_map_path = os.path.join(
        my_tb3_pkg_dir, 'maps', 'tb3_house_cartographer.yaml')

    default_nav2_params_path = os.path.join(
        tb3_nav2_dir, 'param', os.environ.get('ROS_DISTRO', ''), 'waffle.yaml')
    if not os.path.exists(default_nav2_params_path):
        default_nav2_params_path = os.path.join(
            tb3_nav2_dir, 'param', 'waffle.yaml')

    default_emcl2_params_path = os.path.join(
        my_tb3_pkg_dir, 'config', 'emcl2_tb3_optimized.yaml')

    default_icp_quality_params_path = os.path.join(
        my_tb3_pkg_dir, 'config', 'als_icp_quality_optimized.yaml')

    default_emcl2_supervisor_params_path = os.path.join(
        my_tb3_pkg_dir, 'config', 'emcl2_icp_supervisor_optimized.yaml')

    rviz_config_path = os.path.join(
        my_tb3_pkg_dir, 'rviz', 'tb3_house_nav_emcl2.rviz')

    world_path = os.path.join(
        tb3_gazebo_dir, 'worlds', 'turtlebot3_house.world')

    robot_state_publisher_launch = os.path.join(
        tb3_gazebo_dir, 'launch', 'robot_state_publisher.launch.py')

    custom_model_path = os.path.join(
        my_tb3_pkg_dir, 'models', 'turtlebot3_waffle_custom', 'model.sdf')

    nav2_navigation_launch_file = os.path.join(
        nav2_bringup_dir, 'launch', 'navigation_launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=default_map_path),
        DeclareLaunchArgument(
            'nav2_params_file', default_value=default_nav2_params_path),
        DeclareLaunchArgument(
            'emcl2_params_file', default_value=default_emcl2_params_path),
        DeclareLaunchArgument(
            'icp_quality_params_file',
            default_value=default_icp_quality_params_path),
        DeclareLaunchArgument(
            'emcl2_supervisor_params_file',
            default_value=default_emcl2_supervisor_params_path),
        DeclareLaunchArgument('rviz_on_start', default_value='false'),
        DeclareLaunchArgument('gazebo_gui', default_value='false'),
        DeclareLaunchArgument('nav2_on_start', default_value='true'),
        DeclareLaunchArgument('initial_pose_on_start', default_value='true'),
        DeclareLaunchArgument('simple_reset_on_start', default_value='false'),
        DeclareLaunchArgument('use_icp_quality', default_value='true'),
        DeclareLaunchArgument('use_emcl2_supervisor', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='-3.0'),
        DeclareLaunchArgument('y_pose', default_value='1.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world_path}.items()
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(gazebo_gui)
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_state_publisher_launch),
            launch_arguments={'use_sim_time': use_sim_time}.items()
        ),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-entity', 'waffle_custom_lidar',
                '-file', custom_model_path,
                '-x', x_pose,
                '-y', y_pose,
                '-z', '0.01'
            ],
            output='screen'
        ),

        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'yaml_filename': map_file}
            ],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static')
            ]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map_server',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': True},
                {'node_names': ['map_server']}
            ]
        ),

        Node(
            package='emcl2',
            executable='emcl2_node',
            name='emcl2',
            output='screen',
            parameters=[
                emcl2_params_file,
                {'use_sim_time': use_sim_time}
            ],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static')
            ]
        ),

        Node(
            package='my_tb3_pkg',
            executable='icp_scan_match_quality_node.py',
            name='emcl2_icp_scan_match_quality',
            output='screen',
            parameters=[
                icp_quality_params_file,
                {'use_sim_time': use_sim_time}
            ],
            condition=IfCondition(use_icp_quality),
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static')
            ]
        ),

        Node(
            package='my_tb3_pkg',
            executable='emcl2_icp_supervisor_node.py',
            name='emcl2_icp_supervisor',
            output='screen',
            parameters=[
                emcl2_supervisor_params_file,
                {'use_sim_time': use_sim_time}
            ],
            condition=IfCondition(use_emcl2_supervisor)
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_navigation_launch_file),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': nav2_params_file,
                'use_composition': 'False',
                'autostart': 'true'
            }.items(),
            condition=IfCondition(nav2_on_start)
        ),

        ExecuteProcess(
            cmd=[
                'bash',
                '-lc',
                'env -u SNAP -u SNAP_NAME -u SNAP_VERSION -u SNAP_REVISION '
                '-u SNAP_ARCH -u SNAP_INSTANCE_NAME -u SNAP_COMMON '
                '-u SNAP_DATA -u SNAP_USER_DATA -u SNAP_USER_COMMON '
                '-u SNAP_REAL_HOME -u SNAP_CONTEXT -u SNAP_COOKIE '
                '-u SNAP_LIBRARY_PATH -u GTK_EXE_PREFIX -u GTK_PATH '
                '-u GIO_MODULE_DIR -u GTK_IM_MODULE_FILE '
                '/opt/ros/humble/lib/rviz2/rviz2 -d "' + rviz_config_path + '"'
            ],
            condition=IfCondition(rviz_on_start),
            output='screen'
        ),

        TimerAction(
            period=10.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'ros2',
                        'topic',
                        'pub',
                        '--rate',
                        '1',
                        '--times',
                        '3',
                        '/initialpose',
                        'geometry_msgs/msg/PoseWithCovarianceStamped',
                        '{header: {frame_id: "map"}, pose: {pose: {position: '
                        '{x: -3.0, y: 1.0, z: 0.0}, orientation: '
                        '{x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, covariance: '
                        '[0.25, 0.0, 0.0, 0.0, 0.0, 0.0, '
                        '0.0, 0.25, 0.0, 0.0, 0.0, 0.0, '
                        '0.0, 0.0, 0.0, 0.0, 0.0, 0.0, '
                        '0.0, 0.0, 0.0, 0.0, 0.0, 0.0, '
                        '0.0, 0.0, 0.0, 0.0, 0.0, 0.0, '
                        '0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]}}'
                    ],
                    condition=IfCondition(initial_pose_on_start),
                    output='screen'
                )
            ]
        ),

        TimerAction(
            period=16.0,
            actions=[
                ExecuteProcess(
                    cmd=[
                        'bash',
                        '-lc',
                        'timeout 10s ros2 service call '
                        '/global_localization std_srvs/srv/Empty {}'
                    ],
                    condition=IfCondition(simple_reset_on_start),
                    output='screen'
                )
            ]
        ),
    ])
