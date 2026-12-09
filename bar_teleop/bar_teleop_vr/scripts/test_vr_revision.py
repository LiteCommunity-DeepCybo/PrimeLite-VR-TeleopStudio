"""The session log must name the source tree it actually ran."""

import subprocess
import shutil
import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    'tested_vr_session', Path(__file__).resolve().parent / 'vr_session.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

GIT = shutil.which('git')
pytestmark = pytest.mark.skipif(GIT is None, reason='git is not installed')


def git(root, *arguments):
    return subprocess.run([GIT, '-C', str(root), *arguments],
                          capture_output=True, text=True, check=True)


@pytest.fixture
def repository(tmp_path):
    root = tmp_path / 'repo'
    root.mkdir()
    git(root, 'init', '-q')
    git(root, 'config', 'user.email', 'test@example.invalid')
    git(root, 'config', 'user.name', 'Test')
    (root / 'tracked.py').write_text('value = 1\n', encoding='utf-8')
    git(root, 'add', 'tracked.py')
    git(root, 'commit', '-q', '-m', 'initial')
    return root


def test_clean_tree_is_named_by_its_revision(repository):
    revision = git(repository, 'rev-parse', '--short', 'HEAD').stdout.strip()
    reported = module.code_revision(repository)
    assert reported.startswith(revision)
    assert '干净' in reported


def test_uncommitted_work_is_reported_instead_of_hidden(repository):
    # The VR packages are symlink-installed, so an edit takes effect with no
    # rebuild and no version change: the log has to say so.
    (repository / 'tracked.py').write_text('value = 2\n', encoding='utf-8')
    (repository / 'untracked.py').write_text('value = 3\n', encoding='utf-8')
    reported = module.code_revision(repository)
    assert '已跟踪修改 1 项' in reported
    assert '未跟踪文件 1 项' in reported


def test_a_directory_that_is_not_a_repository_is_reported_as_unknown(tmp_path):
    assert module.code_revision(tmp_path) == '未知（该目录不是 git 工作区）'


def test_a_missing_git_binary_cannot_break_the_session(monkeypatch, tmp_path):
    def unavailable(*_args, **_kwargs):
        raise OSError('git is not installed')

    monkeypatch.setattr(module.subprocess, 'run', unavailable)
    assert module.code_revision(tmp_path) == '未知（无法读取 git 状态）'
