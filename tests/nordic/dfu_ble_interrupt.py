"""Exercise an interrupted SMP image upload on the running BleOta application."""
import hashlib
import struct

from bleak import BleakScanner
from smp.image_management import IMG_MGMT_ERR
from smpclient import SMPClient
from smpclient.generics import error, success
from smpclient.requests.image_management import ImageStatesRead, ImageStatesWrite, ImageUploadWrite
from smpclient.transport.ble import SMPBLETransport

from dfu_package_bench import require


def image_digest(image):
    # imgtool signs the header, payload and protected TLVs.
    header, protected, payload = struct.unpack_from("<HHI", image, 8)
    return hashlib.sha256(image[:header + payload + protected]).digest()


async def check_slots(client, expected, *, staging_hash=None):
    response = await client.request(ImageStatesRead())
    require(success(response), f"Image state read failed: {response}")
    active = [s for s in response.images if s.slot == 0 and s.active]
    require(len(active) == 1 and active[0].hash == expected,
            f"Expected active slot 0 hash {expected.hex()}, received {response.images}")
    for slot in response.images:
        if slot.slot == 1 and (staging_hash is None or slot.hash != staging_hash):
            require(not slot.bootable and not slot.pending and not slot.permanent,
                    f"Slot 1 is eligible for installation: {slot}")


async def write_prefix(client, image):
    # Stop inside the second flash page. Each response must acknowledge the
    # exact end of its chunk before the client sends another one.
    stop = 4096 + 256
    require(len(image) > stop, "Candidate must span the interruption point")
    for offset in range(0, stop, 256):
        fields = {"len": len(image), "sha": hashlib.sha256(image).digest()} if offset == 0 else {}
        reply = await client.request(ImageUploadWrite(off=offset, data=image[offset:offset + 256],
                                                     **fields))
        require(success(reply) and reply.off == offset + 256,
                f"Upload stopped at offset {offset}: {reply}")
    print(f"DK acknowledged {stop}/{len(image)} bytes. Disconnecting.", flush=True)


async def check_refusal(client, expected, candidate):
    await check_slots(client, expected)
    reply = await client.request(ImageStatesWrite(hash=image_digest(candidate), confirm=False))
    detail = getattr(reply, "err", None)
    require(error(reply) and detail is not None and detail.group == 1 and
            detail.rc in (IMG_MGMT_ERR.HASH_NOT_FOUND, IMG_MGMT_ERR.INVALID_HASH),
            f"Expected the partial image to be refused by hash, received {reply}")
    await check_slots(client, expected)
    print(f"Interrupted BLE upload PASS. Slot 0 {expected.hex()}, slot 1 not pending.")


async def device_address(device):
    if device == "IOsonataOTA":
        target = await BleakScanner.find_device_by_name(device, timeout=20)
        require(target is not None, "IOsonataOTA was not found. Check DK power and Bluetooth access.")
        device = target.address
    return device


async def interrupt(device, expected, candidate):
    device = await device_address(device)
    print(f"Connecting to {device}", flush=True)
    async with SMPClient(SMPBLETransport(), device, timeout_s=30) as client:
        await check_slots(client, expected)
        await write_prefix(client, candidate)
    async with SMPClient(SMPBLETransport(), device, timeout_s=30) as client:
        await check_refusal(client, expected, candidate)
