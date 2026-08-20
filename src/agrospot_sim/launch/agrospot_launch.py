import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Package Directory
    pkg_share = get_package_share_directory('agrospot_sim')
    
    # Path to world file
    world_file = os.path.join(pkg_share, 'worlds', 'crop_field.sdf')
    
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
            '-y', '0.0',
            '-z', '0.22'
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

    # RViz2 Node
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}]
    )

    # Custom Autonomy & Perception Nodes
    weed_detector = Node(
        package='agrospot_sim',
        executable='weed_detector',
        name='weed_detector',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )
    
    spray_controller = Node(
        package='agrospot_sim',
        executable='spray_controller',
        name='spray_controller',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )
    
    spray_visualizer = Node(
        package='agrospot_sim',
        executable='spray_visualizer',
        name='spray_visualizer',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )
    
    row_navigator = Node(
        package='agrospot_sim',
        executable='row_navigator',
        name='row_navigator',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        gazebo,
        rsp,
        spawn_robot,
        gz_bridge,
        rviz,
        weed_detector,
        spray_controller,
        spray_visualizer,
        row_navigator
    ])
