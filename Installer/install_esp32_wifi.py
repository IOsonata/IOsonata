#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Install the ESP32-C6 station archives and ROM maps without the ESP-IDF SDK."""
import argparse
import json
from pathlib import Path
import sys

from esp32_archive import install_file


def main():
    script = Path(__file__).resolve()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=script.parents[2] / 'external/esp32-wifi',
                        help='package directory (default: external/esp32-wifi beside IOsonata)')
    parser.add_argument('--source', type=Path,
                        help='offline directory containing esp32-wifi-lib, esp-phy-lib and esp-idf checkouts')
    args = parser.parse_args()
    manifest = json.loads(script.with_name('esp32_wifi_files.json').read_text())
    for repo, group in manifest.items():
        base = f'https://raw.githubusercontent.com/espressif/{repo}/{group["commit"]}'
        if args.source:
            base = (args.source / repo).resolve().as_uri()
        for source, item in group['files'].items():
            install_file(f'{base}/{source}', args.output / item['path'], item['sha256'])


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as error:
        sys.exit(str(error))
