"""Enter the installed nRF52840 DfuBoot recovery image and identify its USB port."""
import asyncio
import sys

import pylink
from serial.tools import list_ports

import dfu_macos_usb
from dfu_counter_bench import BOOT, read_pc
from dfu_package_bench import require


def ports(serial):
    devices = list(list_ports.comports())
    native = [p.device for p in devices if (p.vid, p.pid) == dfu_macos_usb.RECOVERY_ID]
    if sys.platform == "darwin":
        callouts = dfu_macos_usb.recovery_ports(dfu_macos_usb.registry())
        native = sorted(set(native) | set(callouts)) if callouts is not None else []
    require(len(native) <= 1, "Multiple recovery serial ports: " + ", ".join(native))
    debug = any(p.vid == 0x1366 and (p.serial_number or "").lstrip("0") == serial.lstrip("0")
                for p in devices)
    return (native[0] if native else None), debug


async def wait_ports(serial, connected):
    while True:
        native, debug = ports(serial)
        if connected and native and debug:
            return native
        if not connected and not native and not debug:
            return
        await asyncio.sleep(1)


def report_host_usb():
    if sys.platform == "darwin":
        dfu_macos_usb.report(dfu_macos_usb.registry())
    for port in list_ports.comports():
        print(f"  {port.device}: {port.hwid}", flush=True)


async def enter_recovery(probe):
    serial = probe[-1]
    flag = 0x2003fff0
    request = 0x56434552
    link = pylink.JLink()
    link.open(serial_no=int(serial))
    try:
        link.set_tif(pylink.enums.JLinkInterfaces.SWD)
        link.connect("NRF52840_XXAA", speed=1000)
        link.exec_command("SetAllowFlashCache = 0")
        entry = link.memory_read32(BOOT + 4, 1)[0]
        require(entry & 1 and BOOT < entry < 0x100000, f"Invalid stage 0 reset vector {entry:#x}")
        entry &= ~1
        link.reset(halt=True)
        require(link.halted(), "Could not halt the DK at reset")
        if read_pc(link) != entry:
            bp = link.hardware_breakpoint_set(entry, thumb=True)
            try:
                require(link.restart(), "Could not start the MBR")
                for _ in range(100):
                    if link.halted():
                        break
                    await asyncio.sleep(0.05)
                if not link.halted():
                    link.halt()
                pc = read_pc(link)
                require(pc == entry, f"Stage 0 entry {entry:#x} was not reached; PC {pc:#x}")
            finally:
                link.breakpoint_clear(bp)
        # Deliver the request after the MBR has handed control to stage 0.
        link.memory_write32(flag, [request])
        require(link.memory_read32(flag, 1) == [request], "Recovery request RAM readback failed")
        print(f"Stage 0 reached at {entry:#x}; recovery request written and verified.", flush=True)
        require(link.restart(), "Could not resume stage 0")
        try:
            return await asyncio.wait_for(wait_ports(serial, True), timeout=30)
        except asyncio.TimeoutError:
            report_host_usb()
            link.halt()
            pc = read_pc(link)
            word = link.memory_read32(flag, 1)[0]
            power = link.memory_read32(0x40000438, 1)[0]
            mask = link.memory_read32(0x40027300, 1)[0]
            enable, pullup = link.memory_read32(0x40027500, 2)
            raise ValueError(f"USB recovery timeout: PC={pc:#x}, request={word:#x}, "
                             f"USBREGSTATUS={power:#x}, INTEN={mask:#x}, "
                             f"ENABLE={enable}, USBPULLUP={pullup}, ports={ports(serial)}") from None
    finally:
        try:
            if link.target_connected() and link.halted():
                link.restart()
        finally:
            link.close()
