"""Exercise incremental FR3 exports without network access or a ROS install."""
from pathlib import Path
import runpy
import shutil
import subprocess
import sys

import pytest
import yaml


def commit_fixture(source):
    def git(*args):
        return subprocess.check_output(['git', '-C', source, *args], text=True).strip()

    git('init', '-q')
    git('add', '.')
    git('-c', 'user.email=test@example.org', '-c', 'user.name=Test', 'commit', '-qm', 'fixture')
    return {'url': source.as_uri(), 'version': git('rev-parse', 'HEAD')}


def test_incremental_export(tmp_path):
    deploy = tmp_path / 'fr3/deploy'
    deploy.mkdir(parents=True)
    script = deploy / 'prepare.py'
    shutil.copy(Path(__file__).resolve().parents[1] / 'compliant_controllers_fr3/deploy/prepare.py', script)
    (tmp_path / 'repositories.yaml').write_text('repositories: {}')
    # The export destination can be nested inside a workspace's Git repository.
    subprocess.run(['git', 'init', '-q', tmp_path], check=True)
    (deploy / 'humble.patch').write_text("""--- a/tool_change_manager/package.xml
+++ b/tool_change_manager/package.xml
@@ -1 +1 @@
-tool_change_manager
+patched
""")
    source = tmp_path / 'tool_changer'
    source.mkdir()
    packages = ('tool_change_manager', 'tool_change_interfaces')
    for name in packages:
        (source / name).mkdir()
        (source / name / 'package.xml').write_text(name + '\n')

    repo = commit_fixture(source)
    dest = tmp_path / 'deps'

    def run(*args, success=True):
        (deploy / 'repositories.yaml').write_text(yaml.safe_dump({'repositories': {source.name: repo}}))
        result = subprocess.run([sys.executable, script, dest, '--offline', *args],
                                capture_output=True, text=True)
        assert (result.returncode == 0) == success, result.stderr
        return result.stderr

    run('--sources', tmp_path)
    local = dest / packages[0] / 'package.xml'
    assert local.read_text().strip() == 'patched'
    local.write_text('customized')
    run()  # No checkout is available for the second run.
    (dest / packages[1]).rename(tmp_path / 'saved')
    assert 'Missing tool_changer' in run(success=False)
    assert not (dest / packages[1]).exists()
    run('--sources', tmp_path)
    assert (dest / packages[1] / 'package.xml').read_text().strip() == packages[1]
    (dest / packages[0] / '.fr3-source').unlink()
    assert 'unverified legacy export' in run()
    assert 'Unverified export' in run('--require-records', success=False)
    repo['version'] = 'f' * 40
    assert 'source changed' in run(success=False)
    assert local.read_text() == 'customized'


@pytest.mark.parametrize('name,entry,output', [
    ('robotiq-ros', 'grippers/robotiq_driver/package.xml', 'robotiq-ros'),
    ('robotiq-sdk', 'VERSION', 'robotiq-sdk'),
    ('ros2_robotiq_gripper', 'robotiq_description/package.xml', 'robotiq_description'),
])
def test_robotiq_exports(tmp_path, name, entry, output):
    prepare = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'compliant_controllers_fr3/deploy/prepare.py'))
    source = tmp_path / name
    (source / entry).parent.mkdir(parents=True)
    (source / entry).write_text('pinned')
    repo = commit_fixture(source)
    dest = tmp_path / 'deps'
    dest.mkdir()
    prepare['export'](name, repo, [tmp_path], dest, offline=True, require_records=True)
    assert list(dest.iterdir()) == [dest / output]
    prepare['export'](name, repo, [], dest, offline=True, require_records=True)
    exported = dest / (entry if name == 'ros2_robotiq_gripper' else Path(output) / entry)
    assert exported.read_text() == 'pinned'
    exported.unlink()
    with pytest.raises(SystemExit, match='Incomplete package'):
        prepare['export'](name, repo, [], dest, offline=True, require_records=True)
