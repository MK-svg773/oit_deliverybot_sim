"""Unit tests for E-03 (clean commit) and E-05 (isolated install + SHM warning)."""
import io
from pathlib import Path
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from run_experiments import (  # noqa: E402
    check_fastdds_shm_leftovers,
    check_final_run_guards,
    warn_fastdds_shm_leftovers,
)


def init_temp_repo(repo_dir):
    """Initialize a minimal clean git repository in repo_dir."""
    subprocess.run(['git', 'init', '-q'], cwd=repo_dir, check=True)
    subprocess.run(['git', 'config', 'user.email', 'test@example.com'], cwd=repo_dir, check=True)
    subprocess.run(['git', 'config', 'user.name', 'Test'], cwd=repo_dir, check=True)
    (repo_dir / 'tracked.txt').write_text('clean\n')
    subprocess.run(['git', 'add', 'tracked.txt'], cwd=repo_dir, check=True)
    subprocess.run(['git', 'commit', '-q', '-m', 'init'], cwd=repo_dir, check=True)


def test_final_run_rejects_dirty_repo_unless_allow_dirty(tmp_path):
    """Block --seed_set final on dirty git trees unless --allow-dirty is passed."""
    repo = tmp_path / 'repo'
    repo.mkdir()
    init_temp_repo(repo)
    isolated = '/tmp/isolated_worktree/install/oit_deliverybot_sim:/opt/ros/jazzy'

    # Clean tree passes.
    check_final_run_guards('final', repo_dir=repo, ament_prefix_path=isolated)

    # Dirty tree is rejected for final runs, allowed for development or --allow-dirty.
    (repo / 'tracked.txt').write_text('modified\n')
    check_final_run_guards('development', repo_dir=repo, ament_prefix_path=isolated)
    with pytest.raises(RuntimeError, match='allow-dirty'):
        check_final_run_guards('final', repo_dir=repo, ament_prefix_path=isolated)
    check_final_run_guards(
        'final', allow_dirty=True, repo_dir=repo, ament_prefix_path=isolated)


def test_final_run_rejects_shared_install_unless_allowed(tmp_path):
    """Block --seed_set final from shared ros2_ws/install unless explicitly overridden."""
    repo = tmp_path / 'repo'
    repo.mkdir()
    init_temp_repo(repo)
    shared = '/home/ubuntu/ros2_ws/install/oit_deliverybot_sim:/opt/ros/jazzy'
    isolated = '/home/ubuntu/ros2_ws_branches/exp/install/oit_deliverybot_sim:/opt/ros/jazzy'

    check_final_run_guards('final', repo_dir=repo, ament_prefix_path=isolated)
    check_final_run_guards('development', repo_dir=repo, ament_prefix_path=shared)
    with pytest.raises(RuntimeError, match='allow-shared-install'):
        check_final_run_guards('final', repo_dir=repo, ament_prefix_path=shared)
    check_final_run_guards(
        'final', allow_shared_install=True, repo_dir=repo, ament_prefix_path=shared)


def test_fastdds_shm_warning_counts_without_deleting(tmp_path):
    """Warn on leftover fastrtps_* SHM files without deleting them automatically."""
    buf = io.StringIO()
    assert check_fastdds_shm_leftovers(tmp_path) == 0
    assert warn_fastdds_shm_leftovers(tmp_path, stream=buf) == 0
    assert buf.getvalue() == ''

    (tmp_path / 'fastrtps_port7412').write_bytes(b'x')
    (tmp_path / 'fastrtps_port7413').write_bytes(b'y')
    (tmp_path / 'other_file').write_bytes(b'z')

    assert check_fastdds_shm_leftovers(tmp_path) == 2
    assert warn_fastdds_shm_leftovers(tmp_path, stream=buf) == 2
    assert 'fastdds shm clean' in buf.getvalue()
    assert (tmp_path / 'fastrtps_port7412').is_file()
    assert (tmp_path / 'fastrtps_port7413').is_file()
