"""Only synthetic data on the workspace guard's private /mock topics."""
import os
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize('args', [[], ['--sensor']], ids=['box', 'range'])
def test_guard_loopback(args, tmp_path):
    script = Path(__file__).resolve().parents[1] / 'examples/workspace_guard/tests/test_isolated_ros.py'
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='196', ROS_HOME=str(tmp_path))
    env.pop('ROS_DISCOVERY_SERVER', None)
    subprocess.run([sys.executable, script, *args], env=env, check=True, timeout=30)
