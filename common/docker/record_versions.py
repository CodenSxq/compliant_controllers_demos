"""Record installed Debian packages and source overlays in a Docker image."""

from importlib.metadata import distributions
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def installed_packages():
    fields = r'${db:Status-Status}\t${binary:Package}\t${Version}\t${Architecture}\n'
    output = subprocess.check_output(['dpkg-query', '-W', '-f', fields], text=True)
    for line in output.splitlines():
        status, name, version, arch = line.split('\t')
        if status == 'installed':
            yield 'deb', name, version, arch

    # Include both merged and isolated colcon installs. Keep overlays distinct.
    for prefix in Path('/').glob('*/install'):
        for pattern in ('share/*/package.xml', '*/share/*/package.xml'):
            for path in prefix.glob(pattern):
                package = ET.parse(path)
                yield 'ros', package.findtext('name'), package.findtext('version'), str(prefix)

    paths = [Path('/opt/python-deps'), *Path('/opt').glob('*/lib/python*/site-packages')]
    for path in paths:
        for dist in distributions(path=[str(path)]):
            yield 'pip', dist.name, dist.version, str(path)


if __name__ == '__main__':
    with Path('/package-versions.tsv').open('w') as manifest:
        print('source', 'package', 'version', 'architecture_or_prefix', sep='\t', file=manifest)
        for row in sorted(installed_packages()):
            print(*row, sep='\t', file=manifest)
