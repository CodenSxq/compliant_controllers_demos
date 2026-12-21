#!/usr/bin/env python3
"""Export pinned package sources without touching the input checkouts."""
import argparse
from pathlib import Path
import subprocess
import tempfile
import yaml

HERE = Path(__file__).resolve().parent
PACKAGES = {
    'tool_changer': ['tool_change_interfaces', 'tool_change_manager'],
    'manipulation_pipeline': ['manipulation_pipeline_interfaces'],
    'realsense-ros': ['realsense2_description'],
    'ros2_net_ft_driver': ['net_ft_description'],
    'ros2_robotiq_gripper': ['robotiq_description', 'robotiq_driver', 'robotiq_controllers'],
}


def export(name, repo, roots, target, offline):
    rev = repo['version']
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
        subprocess.run(
            ['git', '-C', src, 'archive', '-o', archive, rev, *PACKAGES.get(name, [])], check=True
        )
        subprocess.run(['tar', '-xf', archive, '-C', tree], check=True)
        if name == 'tool_changer':
            subprocess.run(
                ['git', 'apply', '--no-index', HERE / 'humble.patch'], cwd=tree, check=True
            )
        if name in PACKAGES:
            for package in PACKAGES[name]:
                (tree / package).rename(target / package)
        else:
            tree.rename(target / name)
        print(name, rev)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--sources', nargs='*', type=Path, default=[])
    parser.add_argument('--offline', action='store_true')
    args = parser.parse_args()
    target = args.destination.resolve()
    target.mkdir(parents=True, exist_ok=False)
    repos = {}
    for path in [HERE.parents[1] / 'repositories.yaml', HERE / 'repositories.yaml']:
        repos.update(yaml.safe_load(path.read_text())['repositories'])
    for name, repo in repos.items():
        export(name, repo, args.sources, target, args.offline)


if __name__ == '__main__':
    main()
