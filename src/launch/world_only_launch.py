import os
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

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

    # Include Gazebo Launch (from ros_gz_sim)
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    return LaunchDescription([
        gazebo
    ])
