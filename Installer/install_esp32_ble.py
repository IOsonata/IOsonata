#!/usr/bin/env python3
"""Install the Espressif controller archives and ROM maps used by IOsonata."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
from tempfile import NamedTemporaryFile
from urllib.request import urlopen


def install_file(url, target, digest):
    if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest() == digest:
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with NamedTemporaryFile(dir=target.parent, delete=False) as out:
            temp = Path(out.name)
            with urlopen(url, timeout=60) as src:
                shutil.copyfileobj(src, out)
        if hashlib.sha256(temp.read_bytes()).hexdigest() != digest:
            raise ValueError('SHA-256 mismatch for ' + url)
        os.replace(temp, target)
        print('Installed', target)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def main():
    script = Path(__file__).resolve()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', choices=['esp32c3', 'esp32c6'], action='append',
                        help='install one chip (default: both)')
    parser.add_argument('--output', type=Path,
                        default=script.parents[2] / 'external/esp32-ble',
                        help='package directory (default: external/esp32-ble beside IOsonata)')
    args = parser.parse_args()
    manifest = json.loads(script.with_name('esp32_ble_files.json').read_text())
    for repo, group in manifest.items():
        for source, item in group['files'].items():
            path = Path(item['path'])
            if args.target and len(path.parts) > 1 and path.parts[0] not in args.target:
                continue
            url = f'https://raw.githubusercontent.com/espressif/{repo}/{group["commit"]}/{source}'
            install_file(url, args.output / path, item['sha256'])


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(str(error))
