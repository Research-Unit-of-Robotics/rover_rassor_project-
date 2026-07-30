from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'rover_teleop_joy'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # FIXED: Changed from *.launch.py to *launch.py to match standard ROS 2 naming
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.py')),
        # Captures twist_mux.yaml and any joy_config.yaml automatically
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='you@example.com',
    description='Xbox One controller teleop node publishing TwistStamped with twist_mux support',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joy_teleop_node = rover_teleop_joy.joy_teleop_node:main',
            'dance_choreographer = rover_teleop_joy.dance_choreographer:main'
        ],
    },
)