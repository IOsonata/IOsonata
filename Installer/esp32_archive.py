# SPDX-License-Identifier: MIT
"""Download pinned Espressif radio files and verify them before replacement."""
import hashlib
import os
from pathlib import Path
import shutil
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
