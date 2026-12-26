#!/usr/bin/env python3
"""Resolve this host's two Xense capture devices before Compose creates the service."""

import argparse
import os
from pathlib import Path
import subprocess


def resolve(serial):
    matches = []
    for video in Path('/sys/class/video4linux').glob('video*'):
        usb = (video / 'device').resolve().parent
        if not (usb / 'serial').is_file() or (usb / 'serial').read_text().strip() != serial:
            continue
        if (video / 'index').read_text().strip() != '0':
            continue
        device = Path('/dev') / video.name
        number = device.stat().st_rdev
        record = Path(f'/run/udev/data/c{os.major(number)}:{os.minor(number)}')
        if ':capture:' not in record.read_text():
            continue
        bus, address = (int((usb / key).read_text()) for key in ('busnum', 'devnum'))
        port = Path(f'/dev/bus/usb/{bus:03d}/{address:03d}')
        matches.append((device, port))
    if len(matches) != 1:
        raise SystemExit(f'Expected one capture interface for {serial}, found {len(matches)}')
    return matches[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibrate', action='store_true', required=True,
                        help='Confirm both fingertips are unloaded for session calibration')
    parser.parse_args()
    os.chdir(Path(__file__).resolve().parent)
    variables = subprocess.check_output(
        ['docker', 'compose', 'config', '--environment'], text=True)
    config = dict(line.split('=', 1) for line in variables.splitlines() if '=' in line)
    sides = ('LEFT', 'RIGHT')
    serials = [config.get(f'XENSE_{side}_SERIAL', '').strip() for side in sides]
    if not all(serials) or serials[0] == serials[1]:
        parser.error('Set distinct XENSE_LEFT_SERIAL and XENSE_RIGHT_SERIAL in .env')
    groups = set()
    for side, serial in zip(sides, serials):
        video, usb = resolve(serial)
        os.environ[f'XENSE_{side}_VIDEO'] = str(video)
        os.environ[f'XENSE_{side}_USB'] = str(usb)
        groups.add(usb.stat().st_gid)
    if len(groups) != 1:
        parser.error('Both Xense USB devices must share one access group')
    os.environ['XENSE_USB_GID'] = str(groups.pop())
    os.environ['XENSE_CALIBRATE'] = 'true'
    os.execvp('docker', ['docker', 'compose', 'up', '-d', '--force-recreate', 'xense'])


if __name__ == '__main__':
    main()
