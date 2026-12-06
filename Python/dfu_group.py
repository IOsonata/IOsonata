#!/usr/bin/env python3
"""Assemble a primary binary and its companion images before imgtool signing."""
import argparse
import struct
from pathlib import Path


def assemble(primary, members):
    if len(primary) < 8 or not members:
        raise ValueError("supply an application and at least one companion")
    result = bytearray(primary)
    entries = bytearray()
    previous = -1
    for target, data in sorted(members, key=lambda member: member[0]):
        if not previous < target <= 0xffffffff or not data:
            raise ValueError("companion IDs must be unique uint32 values with nonempty images")
        entries.extend(struct.pack("<III", target, len(result), len(data)))
        result.extend(data)
        previous = target
    result.extend(entries)
    result.extend(struct.pack("<II", 0x52474f49, len(members)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("application", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--member", nargs=2, action="append", required=True,
                        metavar=("ID", "BINARY"))
    args = parser.parse_args()
    try:
        members = [(int(target, 0), Path(path).read_bytes()) for target, path in args.member]
        result = assemble(args.application.read_bytes(), members)
    except (OSError, ValueError, struct.error) as error:
        parser.error(str(error))
    args.output.write_bytes(result)


if __name__ == "__main__":
    main()
