from glob import glob

from setuptools import find_packages, setup


package_name = 'bar_teleop_vr'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'PyYAML'],
    zip_safe=True,
    maintainer='TeamLite DeepCybo',
    maintainer_email='teamlite@example.com',
    description='ROS 2 Lite VR retargeting, kinematic simulation, and isolated RViz preview',
    license='BSD-3-Clause',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'vr_teleop = bar_teleop_vr.vr_teleop:main',
            'vr_policy_source = bar_teleop_vr.abc_policy_source_node:main',
            'calibrate_vr = bar_teleop_vr.calibration:main',
        ],
    },
)
