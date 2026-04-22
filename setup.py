from setuptools import setup
from glob import glob
import os

package_name = 'my_robot_sim_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # ✅ THIS IS THE MISSING PART
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lissiwan',
    maintainer_email='you@example.com',
    description='My robot sim controller',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_bridge_node = my_robot_sim_controller.imu_joint_bridge:main'
        ],
    },
)