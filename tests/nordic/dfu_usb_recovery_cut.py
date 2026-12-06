"""Interrupt native USB recovery on the DK left at counter 4 by the install bench."""
import asyncio
import hashlib
import subprocess

from intelhex import IntelHex

from smp.image_management import IMG_MGMT_ERR
from smpclient import SMPClient
from smpclient.generics import error, success
from smpclient.requests.image_management import ImageStatesRead, ImageUploadWrite
from smpclient.requests.os_management import ResetWrite
from smpclient.transport.ble import SMPBLETransport
from smpclient.transport.serial import SMPSerialTransport

from dfu_usb_recovery import enter_recovery, ports, report_host_usb, wait_ports
from dfu_ble_interrupt import check_slots, device_address, image_digest
from build_managed_power_clock import build_projects, locate_eclipse
from dfu_counter_bench import (APP, BOOT, COUNTER, DONE, RECORD, STAGE, UNIT, boot_code, counter_page,
                               record_body, release_hex, sign_fixture)
from dfu_package_bench import MCU, readback, require, run, select_probe

PREFIX = 4352
PAGE = 4096


async def recovery_port(probe, timeout):
    try:
        return await asyncio.wait_for(wait_ports(probe[-1], True), timeout)
    except asyncio.TimeoutError:
        native, debug = ports(probe[-1])
        print(f"After {timeout}s: native CDC 1915:5300 = {native}, J-Link CDC = {debug}", flush=True)
        report_host_usb()
        if debug:
            for label, addr, size in (("PSELRESET[0..1]", "0x10001200", "8"),
                                      ("Recovery request", "0x2003fff0", "4"),
                                      ("POWER.USBREGSTATUS", "0x40000438", "4"),
                                      ("USBD.ENABLE and USBPULLUP", "0x40027500", "8")):
                print(label, flush=True)
                subprocess.run([*probe, "--memrd", addr, "--n", size], timeout=15)
        raise ValueError("Timed out waiting for both the selected probe and native USB recovery CDC.") from None


async def slot_state(client):
    reply = await client.request(ImageStatesRead())
    require(success(reply), f"Recovery state read failed: {reply}")
    slots = [s for s in reply.images if s.slot == 0]
    require(len(slots) == 1 and not slots[0].active, f"Expected direct USB recovery: {reply}")
    return slots[0]


async def send_image(client, image, *, stop=None, refuse=False):
    end = stop or len(image)
    digest = hashlib.sha256(image).digest()
    for off in range(0, end, 256):
        limit = min(end, off + 256)
        fields = {"len": len(image), "sha": digest, "image": 0} if off == 0 else {}
        reply = await client.request(ImageUploadWrite(off=off, data=image[off:limit], **fields),
                                     timeout_s=40)
        if refuse and limit == len(image):
            detail = getattr(reply, "err", None)
            require(error(reply) and detail and detail.group == 1 and
                    detail.rc == IMG_MGMT_ERR.CURRENT_VERSION_IS_NEWER,
                    f"Expected counter refusal on the final chunk: {reply}")
            return
        require(success(reply) and reply.off == limit, f"USB upload failed at {off}: {reply}")
        if limit == len(image):
            require(reply.match is True, f"Recovery file hash mismatch: {reply}")


def check_counter(flash):
    require(flash.gets(COUNTER, PAGE) == counter_page(range(1, 5)),
            "Expected stored counter entries 1 through 4")


def check_partial(flash, payload):
    check_counter(flash)
    require(flash.gets(RECORD, UNIT) == b"\xff" * UNIT, "Slot 0 record is still committed")
    require(flash.gets(APP, PAGE) == payload[:PAGE], "Slot 0 first page differs")


def refresh_boot(out, probe):
    project = MCU / "exemples/DfuBoot/ioc"
    eclipse = locate_eclipse(None)
    workspace = out / "workspace"
    for directory in (MCU / "lib/ioc", project):
        build_projects(eclipse, workspace, [(directory, "Release")])
    code = boot_code(IntelHex(str(release_hex(project, out))))
    # The managed HEX also contains UICR. Program only the stage 0 flash pages.
    image = IntelHex()
    image.puts(BOOT, code)
    path = out / "stage0.hex"
    image.write_hex_file(str(path))
    run(*probe, "--program", path, "--sectorerase", "--verify")


async def recovery_cut(out, args, app):
    probe = select_probe(args.snr)
    serial = probe[-1]
    _, previous = sign_fixture(out, app, "install-cut-4", 4)
    _, lower = sign_fixture(out, app, "usb-recovery-3", 3)
    payload, peer = sign_fixture(out, app, "usb-recovery-4", 4)
    require(len(payload) > PREFIX, "Recovery fixture is too small for the interruption")
    flash = readback(probe, out)
    check_counter(flash)
    # The last permanent install left this signed region and consumed trailer.
    # A freshly generated ECDSA signature can differ, so compare the signed region.
    staged = flash.gets(STAGE, len(previous))
    require(image_digest(staged) == image_digest(previous) and flash.gets(DONE, 4) == b"DONE",
            "Expected the completed install-cut-4 bench on this probe")
    if args.refresh_boot:
        refresh_boot(out, probe)
        port = None
    else:
        port, _ = ports(serial)
    if not port:
        print("Entering USB recovery. Keep both USB cables connected and buttons released.", flush=True)
        port = await enter_recovery(probe)
    print(f"Native USB recovery detected on {port}.", flush=True)
    async with SMPClient(SMPSerialTransport(), port, timeout_s=30) as client:
        slot = await slot_state(client)
        require((slot.bootable and slot.hash in (image_digest(previous), image_digest(peer))) or
                (not slot.bootable and flash.gets(RECORD, UNIT) == b"\xff" * UNIT),
                f"Unexpected starting slot 0: {slot}")
        await send_image(client, peer, stop=PREFIX)
    check_partial(readback(probe, out), payload)
    print(f"USB acknowledged {PREFIX}/{len(peer)} bytes. Slot 0 record erased, counter 4 intact. "
          "Unplug BOTH USB cables now. Leave them out until prompted.", flush=True)
    await wait_ports(serial, False)
    await asyncio.sleep(2)
    require(ports(serial) == (None, False), "A USB cable returned before the power-off check")
    print("Reconnect both cables. Leave BUTTON1 released for automatic recovery.", flush=True)
    port = await recovery_port(probe, 120)
    async with SMPClient(SMPSerialTransport(), port, timeout_s=30) as client:
        require(not (await slot_state(client)).bootable, "Interrupted image is bootable")
        check_partial(readback(probe, out), payload)
        await send_image(client, lower, refuse=True)
        require(not (await slot_state(client)).bootable, "Refused image is bootable")
        check_counter(readback(probe, out))
        print("Counter 3 refused in USB recovery. Installing the counter 4 peer.", flush=True)
        await send_image(client, peer)
        slot = await slot_state(client)
        require(slot.bootable and slot.hash == image_digest(peer), f"Unexpected recovered slot: {slot}")
        flash = readback(probe, out)
        check_counter(flash)
        body = record_body(payload, peer)
        require(flash.gets(APP, len(payload)) == payload and flash.gets(RECORD, 4) == b"DREC"
                and flash.gets(RECORD + UNIT, len(body)) == body, "Recovered payload or record differs")
        require(success(await client.request(ResetWrite())), "Recovery reset failed")
    device = await device_address(args.usb_recovery_cut)
    async with SMPClient(SMPBLETransport(), device, timeout_s=45) as client:
        await check_slots(client, image_digest(peer))
    print(f"USB recovery power cut PASS. Active {image_digest(peer).hex()}, stored counter 4.")
