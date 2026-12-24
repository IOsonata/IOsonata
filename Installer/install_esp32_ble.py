#!/usr/bin/env python3
"""Install the Espressif controller archives and ROM maps used by IOsonata."""
import argparse
import json
from pathlib import Path
import sys

from esp32_archive import install_file


def main():
    script = Path(__file__).resolve()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', choices=['esp32c3', 'esp32c5', 'esp32c6', 'esp32c61'], action='append',
                        help='install one chip (default: all)')
    parser.add_argument('--output', type=Path,
                        default=script.parents[2] / 'external/esp32-ble',
                        help='package directory (default: external/esp32-ble beside IOsonata)')
    args = parser.parse_args()
    manifest = json.loads(script.with_name('esp32_ble_files.json').read_text())
    for repo, group in manifest.items():
        for source, item in group['files'].items():
            url = f'https://raw.githubusercontent.com/espressif/{repo}/{group["commit"]}/{source}'
            # A file shared by two chips is installed beside each one.
            for path in map(Path, [item['path']] + item.get('copies', [])):
                if args.target and len(path.parts) > 1 and path.parts[0] not in args.target:
                    continue
                install_file(url, args.output / path, item['sha256'])


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(str(error))
