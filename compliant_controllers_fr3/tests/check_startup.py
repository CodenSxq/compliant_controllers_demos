"""Reject inconsistent snapshots before a mock controller manager can start."""

import os
from pathlib import Path
import signal
import subprocess
import tempfile


def check():
    if not __debug__ or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '192':
        raise SystemExit('Use localhost domain 192 with assertions enabled')
    launch = ['ros2', 'launch', 'compliant_controllers_fr3', 'local.launch.xml']
    with tempfile.TemporaryDirectory() as folder:
        log = Path(folder) / 'launch.log'

        def run(args, until_rejected=False):
            process = subprocess.Popen(
                launch + args, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True
            )
            if not until_rejected:
                return process
            try:
                process.wait(timeout=35)
            finally:
                stop(process)

        def stop(process):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()

        with log.open('w') as stream:
            model = run(['component:=model', 'assembly:=hand'])
            try:
                for requested in ('assembly:=bare', 'assembly:=hand tcp:=fr3_link8'):
                    offset = log.stat().st_size
                    run(['component:=robot', 'hardware:=mock', *requested.split()], True)
                    output = log.read_bytes()[offset:].decode()
                    assert 'received hand at fr3_hand_tcp' in output, output
                    assert 'ros2_control_node' not in output, output
                    assert 'configure_tool_controller.py' not in output, output
                    print('PASS rejected', requested, 'before starting the arm')
            finally:
                stop(model)


if __name__ == '__main__':
    check()
