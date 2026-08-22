import os
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Package Directory
    pkg_share = get_package_share_directory('agrospot_sim')

    # Path to world file — preprocess to resolve package:// URIs into file:// paths
    # so gz-sim's SDF parser can locate meshes without a ROS URI resolver plugin.
    world_file_src = os.path.join(pkg_share, 'worlds', 'crop_field.sdf')
    with open(world_file_src, 'r') as f:
        world_sdf = f.read()
    world_sdf = world_sdf.replace(
        'package://agrospot_sim/',
        f'file://{pkg_share}/'
    )
    tmp_world = tempfile.NamedTemporaryFile(
        mode='w', suffix='.sdf', delete=False, prefix='crop_field_resolved_'
    )
    tmp_world.write(world_sdf)
    tmp_world.flush()
    world_file = tmp_world.name

    # Path to URDF file
    urdf_file = os.path.join(pkg_share, 'urdf', 'agrospot.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description_content = infp.read()

    # Path to RViz config
    rviz_config = os.path.join(pkg_share, 'config', 'agrospot.rviz')

    # Include Gazebo Launch (from ros_gz_sim)
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    # Robot State Publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': True}]
    )

    # Spawn Robot Entity in Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'agrospot',
            '-string', robot_description_content,
            '-x', '0.0',
            '-y', '-0.30',
            '-z', '0.0'
        ]
    )

    # ROS-Gazebo Parameter Bridge
    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'
        ]
    )

    # RViz2 Node (disabled: world-building mode — add back to LaunchDescription when needed)
    # rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
    #             arguments=['-d', rviz_config], parameters=[{'use_sim_time': True}])

    # Custom Autonomy & Perception Nodes
    weed_detector = Node(
        package='agrospot_sim',
        executable='weed_detector',
        name='weed_detector',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # ── Autonomy nodes (disabled: world-building mode) ──────────────────────
    # Uncomment the nodes below and add them back to LaunchDescription when
    # robot behaviour is needed again.
    #
    # spray_controller = Node(package='agrospot_sim', executable='spray_controller', ...)
    # spray_visualizer = Node(package='agrospot_sim', executable='spray_visualizer', ...)
    # row_navigator    = Node(package='agrospot_sim', executable='row_navigator', ...)
    # weed_detector    = Node(package='agrospot_sim', executable='weed_detector', ...)

    return LaunchDescription([
        gazebo,
        rsp,
        spawn_robot,
        gz_bridge,
        # rviz disabled — world-building mode
        # autonomy nodes disabled — re-enable when ready
    ])
