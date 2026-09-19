from setuptools import find_packages, setup

package_name = 'rassor_kinematics'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='josjacrosales@gmail.com',
    description=(
        'Kinematics bridge for the RASSOR rover. '
        'Computes wheel differential-drive commands and publishes '
        'rassor_interfaces/JointCommand to the Micro-ROS agent.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rassor_kinematics_node = rassor_kinematics.rassor_kinematics_node:main',
        ],
    },
)
