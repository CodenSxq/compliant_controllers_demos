#!/usr/bin/env python3
"""Export pinned package sources without touching the input checkouts."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import yaml

HERE = Path(__file__).resolve().parent
PACKAGES = {
    'tool_changer': ['tool_change_interfaces', 'tool_change_manager'],
    'manipulation_pipeline': ['manipulation_pipeline_interfaces'],
    'realsense-ros': ['realsense2_description'],
    'ros2_controllers': ['parallel_gripper_controller'],
    'ros2_net_ft_driver': ['net_ft_description'],
    'ros2_robotiq_gripper': ['robotiq_description'],  # Shared model assets only.
}


def export(name, repo, roots, target, offline, require_records=False):
    rev = repo['version']
    # Keep provenance inside the exported directory so a rename publishes both.
    stamp = '.fr3-source'
    source = f"{repo['url']}\n{rev}\n"
    # The official repositories contain several packages or a standalone SDK.
    manifest = {'robotiq-ros': 'grippers/robotiq_driver/package.xml',
                'robotiq-sdk': 'VERSION'}.get(name, 'package.xml')
    missing = []
    for package in PACKAGES.get(name, [name]):
        dest = target / package
        if dest.is_symlink():
            raise SystemExit(f'Refusing symlink destination: {dest}')
        if not dest.exists():
            missing.append(package)
            continue
        if not (dest / manifest).is_file():
            raise SystemExit(f'Incomplete package at {dest}, move it aside before retrying')
        marker = dest / stamp
        if not marker.exists():
            if require_records:
                raise SystemExit(f'Unverified export at {dest}. Choose a fresh FR3_DEPS directory.')
            print(f'Warning: keeping {package} (unverified legacy export)', file=sys.stderr)
        elif marker.read_text() != source:
            raise SystemExit(
                f'{package} source changed (requested {rev}). '
                'Use a new destination or move the existing package aside.'
            )
        else:
            print(f'Skipping {package} (exported at {rev})')
    if not missing:
        return

    src = next(
        (
            r / name
            for r in roots
            if (r / name / '.git').exists()
            and subprocess.run(
                ['git', '-C', r / name, 'cat-file', '-e', rev + '^{commit}'],
                stderr=subprocess.DEVNULL,
            ).returncode
            == 0
        ),
        None,
    )
    with tempfile.TemporaryDirectory(dir=target) as tmp:
        if src is None:
            if offline:
                raise SystemExit(f'Missing {name} {rev} in the specified checkouts')
            src = Path(tmp) / 'checkout'
            subprocess.run(['git', 'init', '-q', src], check=True)
            subprocess.run(['git', '-C', src, 'fetch', '--depth=1', repo['url'], rev], check=True)
        tree = Path(tmp) / 'tree'
        tree.mkdir()
        archive = Path(tmp) / 'source.tar'
        paths = missing if name in PACKAGES else []
        subprocess.run(
            ['git', '-C', src, 'archive', '-o', archive, rev, *paths], check=True
        )
        subprocess.run(['tar', '-xf', archive, '-C', tree], check=True)
        if 'tool_change_manager' in paths:
            # A parent worktree can make git apply silently skip every patch path.
            subprocess.run(
                ['git', 'apply', '--no-index', HERE / 'humble.patch'],
                cwd=tree, check=True, env={**os.environ, 'GIT_CEILING_DIRECTORIES': str(tree.parent)},
            )
        for package in missing:
            staged = tree / package if paths else tree
            if staged.is_symlink() or not (staged / manifest).is_file():
                raise SystemExit(f'Missing {manifest} for {package} at {rev}')
            with (staged / stamp).open('x') as marker:
                marker.write(source)
            staged.rename(target / package)
            print(f'Exported {package} at {rev}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--sources', nargs='*', type=Path, default=[])
    parser.add_argument('--offline', action='store_true')
    parser.add_argument('--require-records', action='store_true',
                        help='refuse legacy packages without export provenance')
    args = parser.parse_args()
    target = args.destination.resolve()
    target.mkdir(parents=True, exist_ok=True)
    repos = {}
    for path in [HERE.parents[1] / 'repositories.yaml', HERE / 'repositories.yaml']:
        repos.update(yaml.safe_load(path.read_text())['repositories'])
    for name, repo in repos.items():
        export(name, repo, args.sources, target, args.offline, args.require_records)


if __name__ == '__main__':
    main()
