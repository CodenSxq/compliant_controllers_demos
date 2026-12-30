#!/usr/bin/env python3
"""Prepare local sensor inputs or verify and install them in the tools image."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile

import yaml

TOOLS = Path(__file__).resolve().parents[1]


def run(*args):
    subprocess.run(args, check=True)


def download(url, dest):
    run('curl', '--fail', '--location', '--retry', '2', '--output', dest, url)


def checked(path, spec, fetch=None):
    def verify(file):
        with file.open('rb') as stream:
            digest = hashlib.sha256()
            for block in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(block)
        if digest.hexdigest() != spec['sha256']:
            raise SystemExit(f'SHA256 mismatch for {path}: {digest.hexdigest()}')

    if path.is_symlink():
        raise SystemExit(f'Refusing symlink: {path}')
    if not path.exists():
        if not fetch:
            raise SystemExit(f'Missing {path}. Run scripts/prepare.py again.')
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=path.parent) as tmp:
            stage = Path(tmp) / path.name
            fetch(stage)
            verify(stage)
            stage.replace(path)
    else:
        verify(path)
    print('Verified', path.name)
    return path


def camera(directory, packages, fetch, install):
    files = []
    for name, spec in packages.items():
        filename = f"{name}_{spec['version']}_amd64.deb"
        url = f"{spec['pool']}/{filename}"
        file = checked(directory / filename, spec, (lambda dest: download(url, dest)) if fetch else None)
        fields = subprocess.check_output(
            ['dpkg-deb', '--show', '--showformat=${Package} ${Version} ${Architecture}', file], text=True)
        if fields != f"{name} {spec['version']} amd64":
            raise SystemExit(f'Unexpected package metadata: {fields}')
        files.append(file)
    if install:
        run('dpkg', '-i', *files)


def export_driver(spec, dest):
    rev = spec['version']
    repo = TOOLS.parents[1] / 'xense_tac_driver'
    if not repo.is_dir() or subprocess.run(
            ['git', '-C', repo, 'cat-file', '-e', rev + '^{commit}'], stderr=subprocess.DEVNULL).returncode:
        repo = dest.parent / 'driver'
        run('git', 'init', '-q', repo)
        run('git', '-C', repo, 'fetch', '--depth=1', spec['url'], rev)
    run('git', '-C', repo, '-c', 'tar.umask=0002', 'archive', '--format=tar',
        '-o', dest, rev, 'CMakeLists.txt', 'package.xml', 'cmake', 'include', 'launch', 'meshes', 'rviz', 'src', 'urdf', 'xense_msgs')


def xense(directory, pins, sdk_archive, install):
    repo = pins['repositories']['xense_tac_driver']
    sdk = pins['sdks']['xensesdk-cpp']
    url = sdk['url'].format(version=sdk['version'])

    def get_sdk(dest):
        if sdk_archive:
            shutil.copyfile(sdk_archive, dest)
        else:
            download(url, dest)

    driver = checked(directory / f"driver-{repo['version']}.tar", repo,
                     None if install else lambda dest: export_driver(repo, dest))
    archive = checked(directory / Path(url).name, sdk, None if install else get_sdk)
    trt = pins['sdks']['tensorrt-cu12-libs']
    trt_url = trt['url'].format(version=trt['version'])
    wheel = checked(directory / Path(trt_url).name, trt,
                    None if install else lambda dest: download(trt_url, dest))
    if install:
        src = Path('/tools_ws/src/xense_tac_driver')
        src.mkdir()
        run('tar', '-xf', driver, '-C', src)
        root = Path('/opt/xensesdk')
        root.mkdir()
        run('tar', '-xzf', archive, '-C', root, '--strip-components=1', '--wildcards',
            '*/VERSION', '*/assets/*', '*/env/*', '*/include/*', '*/lib/*')
        if (root / 'VERSION').read_text().strip() != sdk['version']:
            raise SystemExit('Wrong SDK version')

        # The C++ SDK only needs the native runtime and Linux engine builder.
        root = Path('/opt/tensorrt')
        root.mkdir()
        version = trt['version'].rsplit('.', 1)[0]
        with zipfile.ZipFile(wheel) as package:
            for name in ('libnvinfer.so.10', f'libnvinfer_builder_resource.so.{version}'):
                with package.open(f'tensorrt_libs/{name}') as source, (root / name).open('xb') as dest:
                    shutil.copyfileobj(source, dest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path, nargs='?', default=TOOLS / '.deps')
    parser.add_argument('--sdk-archive', type=Path, help='Use a local SDK tar.gz instead of downloading')
    parser.add_argument('--target', choices=['camera', 'xense'], help='Prepare only this image')
    parser.add_argument('--install', choices=['camera', 'xense'], help=argparse.SUPPRESS)
    args = parser.parse_args()
    pins = yaml.safe_load((TOOLS / 'repositories.yaml').read_text())
    deps = args.destination.resolve()
    target = args.install or args.target
    if target != 'xense':
        directory = deps / 'debs/camera'
        if args.install and not directory.exists():
            # FR3 deploy/build.bash can supply a source-only dependencies context.
            with tempfile.TemporaryDirectory() as tmp:
                camera(Path(tmp), pins['packages'], fetch=True, install=True)
        else:
            camera(directory, pins['packages'], fetch=not args.install, install=bool(args.install))
    if target != 'camera':
        xense(deps / 'xense', pins, args.sdk_archive, bool(args.install))


if __name__ == '__main__':
    main()
