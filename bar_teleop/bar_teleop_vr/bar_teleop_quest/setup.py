from glob import glob
from setuptools import find_packages, setup

package_name = 'bar_teleop_quest'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'LICENSE',
                                 'LICENSE.oculus_reader', 'NOTICE']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy', 'pure-python-adb'],
    zip_safe=True,
    maintainer='DeepCybo',
    maintainer_email='support@deepcybo.com',
    description='Meta Quest 3 / 3S native ROS 2 controller input',
    license='Proprietary; Apache-2.0 for Oculus reader adaptation',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': ['quest_input = bar_teleop_quest.quest_input:main']},
)
