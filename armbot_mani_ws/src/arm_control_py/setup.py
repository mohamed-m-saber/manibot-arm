from setuptools import find_packages, setup
from setuptools import setup
import os
from glob import glob

package_name = 'arm_control_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={
        'arm_control_py': [
            'keypoint_classifier/*.tflite',
            'keypoint_classifier/*.csv',
        ],
    },
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'assets'), glob('assets/*.npz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='saber',
    maintainer_email='mohamed.m.sabir@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'ppc_action_client= arm_control_py.ppc_action_client:main',
        'ppc_action_server= arm_control_py.ppc_action_server:main',
        'fk=arm_control_py.fk:main',
        'hand_gesture=arm_control_py.hand_gesture:main',
        'gesture_controller=arm_control_py.gesture_controller:main',
        ],
    },
)
