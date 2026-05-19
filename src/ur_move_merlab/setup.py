from glob import glob

from setuptools import find_packages, setup

package_name = 'ur_move_merlab'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'urx', 'math3d'],
    zip_safe=True,
    maintainer='bcalli',
    maintainer_email='bcalli@wpi.edu',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ur_move_simple_interface = ur_move_merlab.ur_move_simple_interface:main',
            'pick_and_lift_test = ur_move_merlab.pick_and_lift_test:main',
            'pick_and_lift_simple_grasping = ur_move_merlab.pick_and_lift_simple_grasping:main',
            'pick_and_lift_pc_processing = ur_move_merlab.pick_and_lift_pc_processing:main',
            'get_object_pose = ur_move_merlab.get_object_pose:main',
            'real_click_pick_place = ur_move_merlab.real_click_pick_place:main',
            'real_pc_pick_place = ur_move_merlab.real_pc_pick_place:main',
            'real_yolo_pc_pick_place = ur_move_merlab.real_yolo_pc_pick_place:main',
            'ensure_ur_controllers = ur_move_merlab.ensure_ur_controllers:main',
            'ur_test_node = ur_move_merlab.ur_test_node:main',
        ],
    },
)
