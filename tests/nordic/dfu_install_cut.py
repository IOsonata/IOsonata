"""Interrupt the native slot 0 copy by removing the DK's only power supply."""
import time

import pylink
from bleak import BleakScanner
from serial.tools import list_ports
from smpclient import SMPClient
from smpclient.generics import success
from smpclient.requests.image_management import ImageStatesWrite
from smpclient.transport.ble import SMPBLETransport

from dfu_ble_interrupt import check_slots, image_digest
from dfu_counter_bench import (APP, COUNTER, DONE, PENDING, RECORD, STAGE, check_install,
                               counter_page, record_body)
from dfu_package_bench import readback, require, select_probe

PAGE = 4096
ERASED = b"\xff" * 4


def probe_visible(serial):
    return any(port.vid == 0x1366 and (port.serial_number or "").lstrip("0") == serial.lstrip("0")
               for port in list_ports.comports())


def wait_for_probe(serial, present):
    deadline = time.monotonic() + 180
    while time.monotonic() < deadline:
        if probe_visible(serial) == present:
            return
        time.sleep(0.25)
    raise RuntimeError(f"Timed out waiting for probe {serial} to {'return' if present else 'disappear'}")


def check_copy(read, payload):
    require(read(APP, PAGE) == payload[:PAGE], "First slot 0 page does not match the candidate")
    end = APP + len(payload)
    require(payload[-8:] != b"\xff" * 8 and read(end - 8, 8) == b"\xff" * 8,
            "Slot 0 tail was not erased at the interruption point")
    require(read(RECORD, 4) == ERASED and read(PENDING, 4) == b"PEND" and read(DONE, 4) == ERASED,
            "Expected erased install record, pending candidate and erased done marker")
    require(read(COUNTER, PAGE) == counter_page([1, 2, 3]), "Counter 3 was not committed")


async def stage(device, expected, candidate, read):
    async with SMPClient(SMPBLETransport(), device, timeout_s=30) as client:
        digest = image_digest(candidate)
        await check_slots(client, expected, staging_hash=digest)
        last = 0
        async for offset in client.upload(candidate):
            require(last < offset <= len(candidate), f"Unexpected upload offset {offset}")
            last = offset
        require(last == len(candidate), "Candidate upload incomplete")
        require(read(STAGE, len(candidate)) == candidate, "BLE upload and SWD slot 1 differ")
        reply = await client.request(ImageStatesWrite(hash=digest, confirm=False))
        require(success(reply) and any(s.slot == 1 and s.hash == digest and s.pending
                                       for s in reply.images), f"Candidate was not marked pending: {reply}")


async def start_and_find(link, read, device):
    require(read(COUNTER, PAGE) == counter_page([1, 2]), "Expected stored counters 1 and 2")
    require(read(RECORD, 4) == b"DREC", "Missing installed application record before BLE discovery")
    if read(PENDING, 4) == b"PEND" and read(DONE, 4) == ERASED:
        # Reset would install the candidate before the watchpoint was armed.
        if link.halted():
            require(link.restart(), "Could not resume the application with an image pending")
        print("Candidate already pending. Scanning without reset.", flush=True)
    else:
        link.reset(halt=False)
        print("Started the counter 2 application after SWD inspection.", flush=True)

    print(f"Scanning for {device}", flush=True)
    if device == "IOsonataOTA":
        target = await BleakScanner.find_device_by_name(device, timeout=30)
    else:
        target = await BleakScanner.find_device_by_address(device, timeout=30)
    if target is None:
        halted = link.halted()
        if not halted:
            link.halt()
        try:
            pc = link.register_read("PC")
        finally:
            if not halted:
                link.restart()
        state = "halted" if halted else "running"
        raise ValueError(f"No BLE advertisement from {device} within 30 seconds. "
                         f"CPU was {state}, sampled PC 0x{pc:08x}.")
    return target.address


async def install_power_cut(out, args, expected, payload, candidate):
    require(len(payload) > 2 * PAGE, "Need at least two application pages for the copy check")
    probe = select_probe(args.snr)
    serial = probe[-1]
    require(probe_visible(serial), "Connect the DK by its on-board J-Link debug USB port")
    link = pylink.JLink()
    link.open(serial_no=int(serial))
    try:
        link.set_tif(pylink.enums.JLinkInterfaces.SWD)
        link.connect("NRF52840_XXAA", speed=1000)
        # Stage 0 changes the counter page we read before the install.
        link.exec_command("SetAllowFlashCache = 0")

        def read(addr, size):
            return bytes(link.memory_read8(addr, size))

        device = await start_and_find(link, read, args.install_power_cut)
        print(f"Uploading the counter 3 image to {device}", flush=True)
        await stage(device, expected, candidate, read)
        link.reset(halt=True)
        require(link.halted(), "Could not halt the DK at reset")
        link.watchpoint_set(APP + PAGE, data_mask=0xffffffff, write=True)
        require(link.restart(), "Could not start stage 0")
        deadline = time.monotonic() + 45
        while not link.halted() and time.monotonic() < deadline:
            time.sleep(0.05)
        require(link.halted(), "Stage 0 did not halt on the slot 0 write watchpoint")
        check_copy(read, payload)
        print("Copy stopped. First 4096 bytes verified, tail erased, counter 3 committed.\n"
              "Unplug the DK debug USB now. Leave it disconnected until prompted.", flush=True)
        wait_for_probe(serial, False)
        time.sleep(2)
        require(not probe_visible(serial), "Probe returned before the power-off check completed")
    finally:
        link.close()

    print("Reconnect the DK debug USB now.", flush=True)
    wait_for_probe(serial, True)
    # The application must answer before the debugger touches the target again.
    async with SMPClient(SMPBLETransport(), device, timeout_s=45) as client:
        await check_slots(client, image_digest(candidate))
    check_install(readback(probe, out), (payload, record_body(payload, candidate)), [1, 2, 3])
    print(f"Install power cut PASS. Active {image_digest(candidate).hex()}, stored counter 3.")
