"""Exercise the real C++ snapshot store without requiring a PICO/native SDK."""
from pathlib import Path
import shutil
import subprocess

import pytest


def test_native_atomic_snapshot_and_per_controller_freshness(tmp_path):
    compiler = shutil.which('c++')
    if not compiler:
        pytest.skip('C++ compiler unavailable')
    package = Path(__file__).resolve().parents[1]
    output = tmp_path / 'native_snapshot_test'
    subprocess.run([
        compiler, '-std=c++17', '-pthread', '-O1',
        str(package / 'test/native_snapshot_test.cpp'),
        '-I' + str(package / 'vendor/xrobotoolkit_sdk/include'), '-o', str(output),
    ], check=True, timeout=60, capture_output=True, text=True)
    subprocess.run([str(output)], check=True, timeout=10, capture_output=True, text=True)
