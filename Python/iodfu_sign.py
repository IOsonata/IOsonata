"""Sign an IOsonata firmware release using its version as the release identifier."""
from pathlib import Path
import sys
import tempfile

from iodfu_host import DfuError, DfuRelease, ReleaseVersion, Run, VerifyRelease


def SignRelease(source, output, key, version, slot_size, header_size=0x20, align=4,
                run=Run):
    source = Path(source)
    output = Path(output)
    key = Path(key)
    version = ReleaseVersion(version)
    if source.suffix.lower() not in (".hex", ".bin") or not source.is_file():
        raise DfuError("Select an existing unsigned HEX or BIN firmware")
    if output.suffix.lower() != ".bin" or output.exists():
        raise DfuError("Select a new signed BIN output file")
    if not key.is_file():
        raise DfuError("Product signing key not found")
    if slot_size <= header_size or header_size < 32:
        raise DfuError("Invalid image header or slot size")

    with tempfile.TemporaryDirectory(prefix="iodfu-sign-", dir=output.parent) as directory:
        image = Path(directory) / output.name
        run([sys.executable, "-m", "imgtool.main", "sign", "--key", str(key),
             "--version", version,
             "--header-size", str(header_size), "--pad-header", "--align", str(align),
             "--slot-size", str(slot_size), str(source), str(image)])
        release = VerifyRelease(image, key, run)
        if release.Version != version:
            raise DfuError("Signed firmware version does not match the requested version")
        # Publish only after verification, without replacing an existing release.
        with output.open("xb") as destination:
            destination.write(image.read_bytes())
    return DfuRelease(output, release.Version, release.Digest)
