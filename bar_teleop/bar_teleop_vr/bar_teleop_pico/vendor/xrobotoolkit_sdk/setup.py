"""Build only the needed SDK snapshot extension for the active ROS Python."""
import os
from pathlib import Path

from setuptools import Extension, setup
import pybind11

root = Path(__file__).resolve().parent
candidates = [
    os.environ.get('XROBOTOOLKIT_SDK_LIB_DIR', ''),
    '/opt/apps/roboticsservice/SDK/x64',
    '/opt/xrobotoolkit/roboticsservice/SDK/x64',
    '/usr/local/opt/roboticsservice/SDK/x64',
    '/usr/local/lib', '/usr/lib',
]
library_dirs = [path for path in candidates if path and (Path(path) / 'libPXREARobotSDK.so').is_file()]
if not library_dirs:
    raise RuntimeError('Install PC-Service SDK, then set XROBOTOOLKIT_SDK_LIB_DIR to the directory containing libPXREARobotSDK.so')

setup(
    name='xrobotoolkit_sdk', version='1.0.2.post2',
    description='XRoboToolkit Lite ROS atomic snapshot extension',
    license='MIT',
    ext_modules=[Extension(
        'xrobotoolkit_sdk', [str(root / 'bindings.cpp')],
        depends=[str(root / 'include' / 'snapshot.hpp')],
        include_dirs=[pybind11.get_include(), str(root / 'include')],
        libraries=['PXREARobotSDK'], library_dirs=library_dirs,
        runtime_library_dirs=library_dirs,
        language='c++', extra_compile_args=['-std=c++17'],
    )],
    python_requires='>=3.10',
)
