"""Exercise sensor dependency checks without devices or network access."""
import hashlib
from pathlib import Path
import runpy
import sys

import pytest

TOOLS = Path(__file__).resolve().parents[1] / 'compliant_controllers_tools'
prepare = runpy.run_path(str(TOOLS / 'scripts/prepare.py'))


def test_verify_download_and_cache(tmp_path):
    path = tmp_path / 'archive'
    spec = {'sha256': hashlib.sha256(b'good').hexdigest()}
    checked = prepare['checked']
    with pytest.raises(SystemExit, match='SHA256 mismatch'):
        checked(path, spec, lambda dest: dest.write_bytes(b'bad'))
    assert not path.exists()
    checked(path, spec, lambda dest: dest.write_bytes(b'good'))
    assert checked(path, spec) == path
    path.write_bytes(b'changed')
    with pytest.raises(SystemExit, match='SHA256 mismatch'):
        checked(path, spec)


@pytest.mark.parametrize('target', ['camera', 'xense'])
def test_incomplete_install_fails(tmp_path, monkeypatch, target):
    (tmp_path / 'debs/camera').mkdir(parents=True)
    monkeypatch.setattr(sys, 'argv', ['prepare.py', str(tmp_path), '--install', target])
    with pytest.raises(SystemExit, match='Missing'):
        prepare['main']()


def test_camera_source_only_context(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(sys, 'argv', ['prepare.py', str(tmp_path), '--install', 'camera'])
    monkeypatch.setitem(prepare['main'].__globals__, 'camera',
                        lambda directory, packages, **kwargs: calls.append(kwargs))
    prepare['main']()
    assert calls == [{'fetch': True, 'install': True}]
    assert not (tmp_path / 'xense').exists()
