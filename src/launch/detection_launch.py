from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    row_navigator = Node(
        package='agrospot_sim',
        executable='row_navigator',
        name='row_navigator',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    weed_detector = Node(
        package='agrospot_sim',
        executable='weed_detector',
        name='weed_detector',
        output='screen',
        parameters=[{'use_sim_time': True, 'show_window': True}]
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

    return LaunchDescription([
        row_navigator,
        weed_detector,
        spray_controller,
        spray_visualizer,
    ])
