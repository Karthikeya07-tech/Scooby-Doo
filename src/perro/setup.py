from glob import glob
from os.path import join

from setuptools import find_packages, setup

package_name = 'perro'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (join('share', package_name, 'config'), glob('config/*')),
        (join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (join('share', package_name, 'meshes'), glob('meshes/*')),
        (join('share', package_name, 'urdf'), glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='velmugilan',
    maintainer_email='velmugilansenthilkumar@gmail.com',
    description='Gazebo simulation and gait control for the Perro quadruped.',
    license='Proprietary',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gait_player = perro.gait_player:main',
            'export_gait = perro.export_gait:main',
            'teleop_gait = perro.teleop_gait:main',
            'make_actions = perro.pose_actions:main',
            'action_player = perro.action_player:main',
        ],
    },
)
