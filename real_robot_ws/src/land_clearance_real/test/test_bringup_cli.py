import os
from pathlib import Path
import subprocess

import pytest

SCRIPT = Path(__file__).parents[1]/'scripts/bringup_match.sh'


@pytest.mark.parametrize('args', [[], ['--live'], ['--dry-fire', '--map'], ['--unknown']])
def test_invalid_or_live_cli_refuses_before_any_launch(args):
    result = subprocess.run(['bash', str(SCRIPT), *args], capture_output=True,
                            text=True, timeout=5)
    assert result.returncode == 2


def test_wrong_ros_version_refuses_before_graph_or_hardware():
    env = dict(os.environ, ROS_DISTRO='jazzy')
    result = subprocess.run(['bash', str(SCRIPT), '--dry-fire', '--map', '/map',
        '--nav-params', '/nav', '--config-dir', '/cfg'], env=env,
        capture_output=True, text=True, timeout=5)
    assert result.returncode == 2 and 'Source ROS 2 Humble' in result.stderr


@pytest.mark.parametrize('domain', ['', 'abc', '233', '-1'])
def test_missing_or_invalid_domain_refuses_before_hardware(domain):
    env = dict(os.environ, ROS_DISTRO='humble', ROS_DOMAIN_ID=domain)
    result = subprocess.run(['bash', str(SCRIPT), '--dry-fire', '--map', '/map',
        '--nav-params', '/nav', '--config-dir', '/cfg'], env=env,
        capture_output=True, text=True, timeout=5)
    assert result.returncode == 2 and 'Set ROS_DOMAIN_ID' in result.stderr
