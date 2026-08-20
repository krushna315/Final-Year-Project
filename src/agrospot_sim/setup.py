from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'agrospot_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        # Install URDF files
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        # Install world files
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        # Install config files
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krushna',
    maintainer_email='krushnarenge3152004@gmail.com',
    description='AgroSpot Precision Weed Control Simulation',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'weed_detector = agrospot_sim.weed_detector:main',
            'spray_controller = agrospot_sim.spray_controller:main',
            'spray_visualizer = agrospot_sim.spray_visualizer:main',
            'row_navigator = agrospot_sim.row_navigator:main',
        ],
    },
)
