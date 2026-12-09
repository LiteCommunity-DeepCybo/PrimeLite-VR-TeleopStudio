from glob import glob
from pathlib import Path

from setuptools import find_packages, setup

package_name = 'bar_teleop_pico'


def vendor_source_files():
    """Install SDK sources without packaging a local SDK build or wheel."""
    excluded_directories = {
        'build', 'dist', '__pycache__', '.pytest_cache', '.mypy_cache', '.ruff_cache', '.git',
    }
    source_suffixes = {
        '.py', '.cpp', '.hpp', '.h', '.c', '.cc', '.cxx', '.txt', '.md', '.in',
        '.toml', '.cfg', '.cmake', '.json', '.yaml', '.yml', '.sh',
    }
    notice_names = {'LICENSE', 'NOTICE', 'COPYING', 'AUTHORS', 'CHANGELOG', 'Makefile'}
    for path in sorted(Path('vendor').rglob('*')):
        directories = path.parts[:-1]
        if not path.is_file() or any(
                part in excluded_directories or part.endswith(('.egg-info', '.dist-info'))
                for part in directories):
            continue
        if path.suffix.lower() in source_suffixes or path.name in notice_names:
            yield path


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'LICENSE']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ] + [
        ('share/' + package_name + '/' + str(path.parent), [str(path)])
        for path in vendor_source_files()
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='DeepCybo',
    maintainer_email='support@deepcybo.com',
    description='PICO headset and controller input for ROS 2',
    license='Proprietary',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': ['pico_input = bar_teleop_pico.pico_input:main']},
)
