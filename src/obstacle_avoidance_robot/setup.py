from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'obstacle_avoidance_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # ← THIS LINE is what installs launch files
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.py'))),

        # Install URDF files
        (os.path.join('share', package_name, 'urdf'),
            glob(os.path.join('urdf', '*'))),

        # Install world files
        (os.path.join('share', package_name, 'worlds'),
            glob(os.path.join('worlds', '*'))),

        # Install config files
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your@email.com',
    description='Autonomous obstacle avoiding robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_avoidance_node = obstacle_avoidance_robot.obstacle_avoidance_node:main',
        ],
    },
)