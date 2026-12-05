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
from dfu_counter_bench import (APP, COUNTER, DONE, PENDING, RECORD, STAGE, UNIT, check_install,
                               counter_page, record_body, sign_fixture)
from dfu_package_bench import readback, require, select_probe

PAGE = 4096
ERASED = b"\xff" * 4


def probe_visible(serial):
    return any(port.vid == 0x1366 and (port.serial_number or "").lstrip("0") == serial.lstrip("0")
               for port in list_ports.comports())


def wait_for_probe(serial, present):
    while probe_visible(serial) != present:
        time.sleep(0.25)


def bench_counter(page):
    entries = [page[i:i + UNIT] for i in range(0, PAGE, UNIT)]
    count = next((i for i, entry in enumerate(entries) if entry == b"\xff" * UNIT), len(entries))
    require(2 <= count < PAGE // UNIT and page == counter_page(range(1, count + 1)),
            "Expected consecutive native bench counters starting at 1 and space for another entry")
    return count


def fixture_name(counter):
    if counter == 2:
        return "two-peer"
    return "install-cut" if counter == 3 else f"install-cut-{counter}"


def check_copy(read, payload, counter):
    require(read(APP, PAGE) == payload[:PAGE], "First slot 0 page does not match the candidate")
    end = APP + len(payload)
    require(payload[-8:] != b"\xff" * 8 and read(end - 8, 8) == b"\xff" * 8,
            "Slot 0 tail was not erased at the interruption point")
    require(read(RECORD, 4) == ERASED and read(PENDING, 4) == b"PEND" and read(DONE, 4) == ERASED,
            "Expected erased install record, pending candidate and erased done marker")
    require(read(COUNTER, PAGE) == counter_page(range(1, counter + 1)), f"Counter {counter} was not committed")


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


async def start_and_find(link, read, device, counter, previous, candidate):
    pending = read(PENDING, 4) == b"PEND" and read(DONE, 4) == ERASED
    if pending:
        # ECDSA signatures vary between runs. Compare the signed region,
        # including the payload and protected counter, before restarting.
        def staged_matches(image):
            header = int.from_bytes(image[8:10], "little")
            protected = int.from_bytes(image[10:12], "little")
            payload = int.from_bytes(image[12:16], "little")
            size = header + payload + protected
            return read(STAGE, size) == image[:size]

        if counter >= 3 and staged_matches(previous):
            print(f"Completing the previous counter {counter} install before the retry.", flush=True)
            link.reset(halt=False)
        else:
            require(staged_matches(candidate), "Unexpected pending image in slot 1")
            require(read(RECORD, 4) == b"DREC", "Missing installed record before BLE staging")
            if link.halted():
                require(link.restart(), "Could not resume the application with an image pending")
            print("Next candidate already pending. Scanning without reset.", flush=True)
    else:
        require(read(RECORD, 4) == b"DREC", "Missing installed application record before BLE discovery")
        link.reset(halt=False)
        print(f"Started the counter {counter} application after SWD inspection.", flush=True)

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


async def install_power_cut(out, args, app):
    require(len(app) > 2 * PAGE, "Need at least two application pages for the copy check")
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

        current = bench_counter(read(COUNTER, PAGE))
        counter = current + 1
        _, previous = sign_fixture(out, app, fixture_name(current), current)
        payload, candidate = sign_fixture(out, app, fixture_name(counter), counter)
        device = await start_and_find(link, read, args.install_power_cut, current, previous, candidate)
        print(f"Uploading the counter {counter} image to {device}", flush=True)
        await stage(device, image_digest(previous), candidate, read)
        link.reset(halt=True)
        require(link.halted(), "Could not halt the DK at reset")
        link.watchpoint_set(APP + PAGE, data_mask=0xffffffff, write=True)
        require(link.restart(), "Could not start stage 0")
        deadline = time.monotonic() + 45
        while not link.halted() and time.monotonic() < deadline:
            time.sleep(0.05)
        require(link.halted(), "Stage 0 did not halt on the slot 0 write watchpoint")
        check_copy(read, payload, counter)
        print(f"Copy stopped. First 4096 bytes verified, tail erased, counter {counter} committed.\n"
              "Unplug the DK debug USB now. Waiting for unplug. Reconnect only when prompted.", flush=True)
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
    check_install(readback(probe, out), (payload, record_body(payload, candidate)), range(1, counter + 1))
    print(f"Install power cut PASS. Active {image_digest(candidate).hex()}, stored counter {counter}.")
