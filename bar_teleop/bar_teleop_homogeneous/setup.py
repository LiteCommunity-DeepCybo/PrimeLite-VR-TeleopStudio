from setuptools import find_packages, setup

package_name = 'bar_teleop'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='BAR Dev',
    maintainer_email='bar-dev@berkeley.edu',
    description='Dual Lite master-slave teleoperation bridge',
    license='BSD-3-Clause',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'master_slave_bridge = bar_teleop.master_slave_bridge:main',
            'slave_master_force_feedback = '
            'bar_teleop.slave_master_force_feedback:main',
            'single_lite_gripper_mirror = bar_teleop.single_lite_gripper_mirror:main',
        ],
    },
)
