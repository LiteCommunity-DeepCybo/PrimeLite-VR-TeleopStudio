"""SDK installation must retain sources and notices, not local build outputs."""

from pathlib import Path
import runpy

import setuptools


def test_vendor_installation_excludes_sdk_build_outputs(tmp_path, monkeypatch):
    setup_path = Path(__file__).resolve().parents[1] / 'setup.py'
    expected = {
        'vendor/xrobotoolkit_sdk/setup.py',
        'vendor/xrobotoolkit_sdk/bindings.cpp',
        'vendor/xrobotoolkit_sdk/include/snapshot.hpp',
        'vendor/xrobotoolkit_sdk/include/nlohmann/json.hpp',
        'vendor/xrobotoolkit_sdk/README.md',
        'vendor/xrobotoolkit_sdk/LICENSE',
        'vendor/xrobotoolkit_sdk/NOTICE',
        'vendor/xrobotoolkit_sdk/MANIFEST.in',
    }
    excluded = {
        'vendor/xrobotoolkit_sdk/build/lib/sdk.so',
        'vendor/xrobotoolkit_sdk/build/include/generated.hpp',
        'vendor/xrobotoolkit_sdk/dist/source.py',
        'vendor/xrobotoolkit_sdk/sdk.egg-info/PKG-INFO',
        'vendor/xrobotoolkit_sdk/sdk.dist-info/NOTICE',
        'vendor/xrobotoolkit_sdk/__pycache__/source.py',
        'vendor/xrobotoolkit_sdk/sdk.cpython-312-x86_64-linux-gnu.so',
        'vendor/xrobotoolkit_sdk/sdk.so.1',
        'vendor/xrobotoolkit_sdk/sdk.o',
        'vendor/xrobotoolkit_sdk/sdk.a',
        'vendor/xrobotoolkit_sdk/sdk.dll',
        'vendor/xrobotoolkit_sdk/sdk.whl',
        'vendor/xrobotoolkit_sdk/snapshot_test',
    }
    for name in expected | excluded:
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('fixture')
    captured = {}
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(setuptools, 'setup', lambda **kwargs: captured.update(kwargs))
    runpy.run_path(str(setup_path))
    installed = {
        source for _, sources in captured['data_files']
        for source in sources if source.startswith('vendor/')
    }
    assert installed == expected
    for destination, sources in captured['data_files']:
        for source in sources:
            if source.startswith('vendor/'):
                assert destination == 'share/bar_teleop_pico/' + str(Path(source).parent)
