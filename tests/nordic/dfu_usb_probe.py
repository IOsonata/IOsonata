"""Send one read-only SMP request and inspect the DK while that callout is open."""
import argparse
import asyncio
import base64
import binascii
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import termios
import time
import tty

import dfu_macos_usb


READ_REQUESTS = {
    "parameters": ("OS parameters", bytes.fromhex("0800000100003106a0")),
    "image-state": ("image state", bytes.fromhex("0800000100013100a0")),
}


def port_probe(port, operation="parameters"):
    label, request = READ_REQUESTS[operation]
    packet = request + binascii.crc_hqx(request, 0).to_bytes(2, "big")
    frame = b"\x06\x09" + base64.b64encode(len(packet).to_bytes(2, "big") + packet) + b"\n"
    print(f"Opening {port}", flush=True)
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        print("Setting raw mode", flush=True)
        tty.setraw(fd, termios.TCSANOW)
        print(f"Writing {len(frame)} bytes", flush=True)
        sent = os.write(fd, frame)
        print(f"Mac accepted {sent}/{len(frame)} bytes", flush=True)
        if sent != len(frame):
            raise ValueError("Short CDC write")
        print(f"Waiting for the {label} reply", flush=True)
        pending = bytearray()
        raw = bytearray()
        expected = None
        while expected is None or len(raw) < expected:
            while b"\n" not in pending:
                select.select([fd], [], [])
                data = os.read(fd, 512)
                if not data:
                    raise ValueError("CDC port disconnected")
                pending.extend(data)
                if len(pending) > 4096:
                    raise ValueError("Oversized serial reply")
            line, _, tail = pending.partition(b"\n")
            pending = bytearray(tail)
            marker = b"\x06\x09" if not raw else b"\x04\x14"
            if not line.startswith(marker):
                raise ValueError(f"Unexpected serial frame {line.hex()}")
            raw.extend(base64.b64decode(line[2:].rstrip(b"\r"), validate=True))
            if expected is None and len(raw) >= 2:
                expected = int.from_bytes(raw[:2], "big") + 2
                if not 12 <= expected <= 4096:
                    raise ValueError("Invalid serial reply size")
        if (len(raw) != expected
                or binascii.crc_hqx(raw[2:], 0) or raw[2:4] != b"\x09\x00"
                or int.from_bytes(raw[4:6], "big") != len(raw) - 12
                or raw[6:10] != request[4:8]):
            raise ValueError(f"Invalid {label} reply {raw.hex()}")
        print(f"Device replied to sequence 0x31, payload {raw[10:-2].hex()}", flush=True)
    finally:
        print("Closing the CDC port", flush=True)
        os.close(fd)
    print("CDC port closed", flush=True)


def capture(snr):
    import pylink
    from dfu_counter_bench import read_core_register, read_pc

    link = pylink.JLink()
    link.open(serial_no=int(snr))
    try:
        link.set_tif(pylink.enums.JLinkInterfaces.SWD)
        link.connect("NRF52840_XXAA", speed=1000)
        halted_on_attach = link.halted()
        print(f"CPU halted after J-Link connect={halted_on_attach}", flush=True)
        # Read peripheral state before halting. USB frames and transfers can
        # continue independently of the CPU, even while the debugger reads.
        frame = link.memory_read32(0x40027520, 1)[0]
        time.sleep(0.025)
        print(f"USB frame {frame} -> {link.memory_read32(0x40027520, 1)[0]}", flush=True)
        for label, addr, words in (
                ("HFCLKSTAT", 0x4000040c, 1), ("USBREGSTATUS", 0x40000438, 1),
                ("USBD ENABLE/PULLUP", 0x40027500, 2), ("USBD LOWPOWER", 0x4002752c, 1),
                ("EPINEN/EPOUTEN", 0x40027510, 2), ("HALTED.EPOUT2", 0x4002744c, 1),
                ("EPSTATUS/EPDATASTATUS/USBADDR", 0x40027468, 3),
                ("Last SETUP", 0x40027480, 8), ("OUT sizes EP0..2", 0x400274a0, 3),
                ("EP0 OUT DMA", 0x40027700, 3), ("EP2 OUT DMA", 0x40027728, 3),
                ("EP2 IN DMA", 0x40027628, 3), ("USBD INTEN", 0x40027300, 1),
                ("EasyDMA lock", 0x40027c1c, 1), ("ICSR", 0xe000ed04, 1),
                ("CFSR/HFSR", 0xe000ed28, 2), ("MMFAR/BFAR", 0xe000ed34, 2)):
            values = link.memory_read32(addr, words)
            print(label, *(f"{value:08x}" for value in values), flush=True)
        was_halted = link.halted()
        try:
            if not was_halted:
                link.halt()
            print(f"PC={read_pc(link):#010x} XPSR={read_core_register(link, 'XPSR'):#010x} "
                  f"PRIMASK={read_core_register(link, 'PRIMASK'):#010x}",
                  flush=True)
        finally:
            if not was_halted and link.halted() and not link.restart():
                raise ValueError("Could not resume the DK after sampling PC")
    finally:
        link.close()


def capture_with_dependencies(snr):
    from dfu_package_bench import bench_python
    with tempfile.TemporaryDirectory() as work:
        python = bench_python(True, Path(work), jlink=True)
        if python == Path(sys.executable):
            return capture(snr)
        subprocess.run([str(python), __file__, "--snr", snr, "--snapshot"], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snr", help="Enable SWD diagnostics with this J-Link serial number")
    parser.add_argument("--enter-recovery", action="store_true",
                        help="If the callout is absent, reset the selected DK into stage 0 recovery over SWD")
    parser.add_argument("--refresh-boot", action="store_true",
                        help="Clean-build and flash the Release bootloader, enter recovery and check CDC")
    parser.add_argument("--snapshot", action="store_true",
                        help="Read the DK in its current state without opening CDC or entering recovery")
    parser.add_argument("--image-state", action="store_true",
                        help="Read image state instead of OS parameters")
    args = parser.parse_args()
    if (args.enter_recovery or args.refresh_boot or args.snapshot) and not args.snr:
        parser.error("--enter-recovery, --refresh-boot and --snapshot require --snr")
    if args.snapshot and (args.refresh_boot or args.enter_recovery):
        parser.error("--snapshot takes no recovery or flash options")
    if args.snapshot:
        return capture_with_dependencies(args.snr)
    devices = dfu_macos_usb.registry()
    ports = dfu_macos_usb.recovery_ports(devices)
    if args.refresh_boot or (not ports and args.enter_recovery):
        from dfu_package_bench import bench_python, select_probe
        with tempfile.TemporaryDirectory() as work:
            python = bench_python(True, Path(work), jlink=True)
            if python != Path(sys.executable):
                return subprocess.call([str(python), __file__, *sys.argv[1:]])
            from dfu_usb_recovery import enter_recovery
            probe = select_probe(args.snr)
            if args.refresh_boot:
                from dfu_counter_bench import refresh_boot
                refresh_boot(Path(work), probe)
            print("Entering the installed DfuBoot through J-Link. Leave the buttons released.", flush=True)
            ports = [asyncio.run(enter_recovery(probe))]
    if ports is None:
        dfu_macos_usb.report(devices)
        raise ValueError("Hold BUTTON1 while resetting the DK to enter native USB recovery.")
    if not ports:
        dfu_macos_usb.report(devices)
        raise ValueError("macOS sees IOsonata DFU (1915:5300) but has no serial callout for it.")
    if len(ports) > 1:
        raise ValueError("Multiple native DFU callouts: " + ", ".join(ports))
    operation = "image-state" if args.image_state else "parameters"
    process = subprocess.Popen([sys.executable, __file__, "--port-worker",
                                ports[0], operation])
    try:
        return process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        if not args.snr:
            raise ValueError("Native CDC request timed out at the last printed operation (USB only)") from None
        print("Port check still running after 5 seconds. Reading DK registers now.", flush=True)
        capture_with_dependencies(args.snr)
        if process.poll() is None:
            raise ValueError("Port check timed out at the last printed operation")
        return process.returncode
    finally:
        if process.poll() is None:
            process.kill()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                print("macOS has not released the CDC worker after SIGKILL.", file=sys.stderr)


if __name__ == "__main__":
    try:
        if len(sys.argv) == 4 and sys.argv[1] == "--port-worker":
            port_probe(sys.argv[2], sys.argv[3])
        else:
            sys.exit(main())
    except (OSError, ValueError, subprocess.TimeoutExpired) as exc:
        sys.exit(str(exc))
