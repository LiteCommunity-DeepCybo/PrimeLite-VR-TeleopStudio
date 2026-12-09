"""Run the public shell entry in disposable workspaces with a local installer double."""

import json
from pathlib import Path
import shutil
import subprocess

import pytest


SCRIPTS = Path(__file__).resolve().parent
ROOT = SCRIPTS.parents[2]


@pytest.fixture
def workspace(tmp_path):
    scripts = tmp_path / 'bar_teleop/bar_teleop_vr/scripts'
    scripts.mkdir(parents=True)
    shutil.copy2(ROOT / 'start_vr.sh', tmp_path)
    for name in ('vr_arguments.py', 'vr_devices.py', 'vr_paths.py'):
        shutil.copy2(SCRIPTS / name, scripts)
    (scripts / 'env.sh').write_text(
        'export LITE_VR_PY=/usr/bin/python3\ncd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.."\n')
    (scripts / 'check_env.py').write_text(
        "import pathlib, sys\n"
        "needs_pico = sys.argv[sys.argv.index('--device') + 1] in ('pico', 'both')\n"
        "sys.exit(not pathlib.Path('common.ok').exists() or (needs_pico and not pathlib.Path('pico.ok').exists()))\n")
    (scripts / 'vr_launcher.py').write_text(
        "import json, pathlib, sys\n"
        "if '--check' in sys.argv:\n"
        "    print('check workspace')\n"
        "    sys.exit(not pathlib.Path('common.ok').exists())\n"
        "print(json.dumps(sys.argv[1:]))\n")
    installer = tmp_path / 'install_vr.sh'
    installer.write_text("""#!/bin/bash
set -e
cd -- "$(dirname -- "$0")"
printf '%s\\n' "$*" >> install.calls
if [[ -f fail-install ]]; then exit 23; fi
mkdir -p .venv-vr/bin install-vr
ln -sf /usr/bin/python3 .venv-vr/bin/python
touch install-vr/setup.bash common.ok
if [[ "$1" == --with-pico ]]; then touch pico.ok; fi
""")
    installer.chmod(0o755)
    return tmp_path


def run(root, *args):
    return subprocess.run([str(root / 'start_vr.sh'), *args], text=True, capture_output=True)


@pytest.mark.parametrize('args,installer_args', [
    ([], '--with-pico'), (['--serial', 'quest3'], '--with-pico'),
    (['pico5', '--mode', 'simulation'], '--with-pico'), (['quest3s'], ''),
    (['--serial', 'pico5', 'quest3'], ''), (['hardware', 'scan'], ''),
])
def test_installs_for_actual_device_and_then_reuses_environment(workspace, args, installer_args):
    for _ in range(2):
        result = run(workspace, *args)
        assert result.returncode == 0, result.stderr
        assert json.loads(result.stdout.splitlines()[-1]) == args
    assert (workspace / 'install.calls').read_text().splitlines() == [installer_args]


def test_profiles_preserve_family_but_explicit_cli_wins(workspace):
    profile = workspace / 'saved.json'
    profile.write_text(json.dumps({'format': 'lite_ros2_vr_gui', 'version': 1, 'device': 'quest3'}))
    assert run(workspace, '--profile', str(profile)).returncode == 0
    assert run(workspace, 'pico4u', '--profile', str(profile)).returncode == 0
    assert (workspace / 'install.calls').read_text().splitlines() == ['', '--with-pico']


@pytest.mark.parametrize('args', [
    ['--help'], ['hardware', '--help'], ['hardware', 'ports', '--help'],
    ['hardware', 'bind', '--help'], ['hardware', 'scan', '--help'],
    ['hardware', 'can-up', '--help'], ['hardware', 'calibrate', '--help'],
])
def test_help_needs_no_overlay_and_creates_no_logs(workspace, args):
    result = run(workspace, *args)
    assert result.returncode == 0 and 'usage:' in result.stdout
    assert not (workspace / 'log-vr').exists()
    assert not (workspace / 'install.calls').exists()


def test_missing_or_old_build_is_only_repaired_on_a_normal_start(workspace):
    result = run(workspace, 'quest3', '--check')
    assert result.returncode == 1 and '尚未构建' in result.stderr
    assert not (workspace / 'log-vr').exists()
    (workspace / '.venv-vr/bin').mkdir(parents=True)
    (workspace / '.venv-vr/bin/python').symlink_to('/usr/bin/python3')
    (workspace / 'install-vr').mkdir()
    (workspace / 'install-vr/setup.bash').touch()
    result = run(workspace, 'quest3', '--check')
    assert result.returncode == 1 and 'check workspace' in result.stdout
    assert not (workspace / 'install.calls').exists()
    assert run(workspace, 'quest3').returncode == 0
    assert (workspace / 'install.calls').read_text().splitlines() == ['']


def test_installer_failure_stops_launch_and_can_be_retried(workspace):
    (workspace / 'fail-install').touch()
    result = run(workspace, 'quest')
    assert result.returncode == 23 and '["quest"]' not in result.stdout
    (workspace / 'fail-install').unlink()
    assert run(workspace, 'quest').returncode == 0


def test_invalid_cli_cannot_start_install(workspace):
    result = run(workspace, 'not-a-device')
    assert result.returncode != 0 and not (workspace / 'install.calls').exists()


def test_concurrent_first_starts_share_one_install(workspace):
    cmd = [str(workspace / 'start_vr.sh'), 'quest3']
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as first:
        second = run(workspace, 'quest3')
        first.communicate(timeout=10)
        assert first.returncode == second.returncode == 0
    assert (workspace / 'install.calls').read_text().splitlines() == ['']
