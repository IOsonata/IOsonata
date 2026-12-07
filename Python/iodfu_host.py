"""Host-side signed firmware update operations shared by IODfu front ends."""
from abc import ABC, abstractmethod
import asyncio
from dataclasses import dataclass
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from contextlib import contextmanager


class DfuError(Exception):
    pass


@dataclass(frozen=True)
class DfuDevice:
    Id: str
    Name: str
    Port: str


@dataclass(frozen=True)
class BleDfuDevice:
    Id: str
    Name: str


@dataclass(frozen=True)
class DfuRelease:
    Path: Path
    Version: str
    Digest: str


def Run(args, timeout=30, capture=True):
    try:
        result = subprocess.run(args, timeout=timeout, check=True,
                                text=True, capture_output=capture)
    except subprocess.CalledProcessError as exc:
        detail = (exc.stderr or exc.stdout or "").strip()
        raise DfuError(detail or f"{args[0]} failed (exit {exc.returncode})") from exc
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise DfuError(str(exc)) from exc
    return result.stdout if capture else ""


def NormalizePort(port):
    # macOS callout devices do not wait for modem carrier.
    if port.startswith("/dev/tty."):
        return "/dev/cu." + port[len("/dev/tty."):]
    return port


def ParseDevices(output):
    devices = []
    record = {}
    for line in output.splitlines():
        line = line.strip()
        field = re.match(r"^(Product|Ports|Traits)\s+(.+)$", line, re.I)
        if field:
            if record:
                record[field.group(1).lower()] = field.group(2).strip()
        elif re.fullmatch(r"[A-Za-z0-9_.:-]{4,128}", line):
            if record:
                devices.append(record)
            record = {"id": line}
    if record:
        devices.append(record)

    result = []
    for item in devices:
        if item.get("product", "").casefold() != "iosonata dfu":
            continue
        traits = {s.strip().casefold() for s in item.get("traits", "").split(",")}
        if "mcuboot" not in traits:
            continue
        ports = {NormalizePort(p) for p in re.split(r"[,\s]+", item.get("ports", ""))
                 if p.startswith("/dev/") or re.fullmatch(r"COM\d+", p, re.I)}
        # Do not guess which interface to use on a multi-port device.
        if len(ports) == 1:
            result.append(DfuDevice(item["id"], item["product"], ports.pop()))
    return result


def ParseBleDevices(advertisements):
    # BleOta advertises its name, not necessarily the SMP service UUID.
    # These are candidates only; the name does not establish identity.
    devices = []
    for device, advertisement in advertisements.values():
        if advertisement.local_name == "IOsonataOTA":
            devices.append(BleDfuDevice(device.address, advertisement.local_name))
    return sorted(devices, key=lambda device: device.Id)


def ScanBleDevices(timeout=10):
    # USB users do not need to install Bleak.
    try:
        from bleak import BleakScanner
    except ImportError as exc:
        raise DfuError("BLE discovery requires bleak; install it in this Python environment") from exc
    try:
        advertisements = asyncio.run(BleakScanner.discover(timeout=timeout,
                                                            return_adv=True))
    except Exception as exc:
        raise DfuError(f"BLE discovery failed: {exc}") from exc
    return ParseBleDevices(advertisements)


def SelectBleDevice(device_id=None, scan=ScanBleDevices):
    devices = scan()
    if device_id:
        devices = [device for device in devices
                   if device.Id.casefold() == device_id.casefold()]
    if len(devices) != 1:
        if not devices:
            raise DfuError("No matching IOsonataOTA device found")
        raise DfuError("Multiple IOsonataOTA devices found; select one with --device")
    return devices[0]


def ParseImageState(output):
    images = []
    current = None
    for line in output.splitlines():
        if line.strip() == "Image":
            current = {}
            images.append(current)
            continue
        key, sep, value = line.strip().partition(":")
        if current is not None and sep:
            if key in current:
                raise DfuError(f"Duplicate image field: {key}")
            current[key] = value.strip()
    slots = [image for image in images if image.get("slot") == "0"]
    if len(slots) != 1:
        raise DfuError("Expected exactly one primary image in the device response")
    state = slots[0]
    if not state.get("version") or state.get("bootable") not in ("true", "false"):
        raise DfuError("Incomplete primary image state")
    return state


def ReleaseVersion(value):
    """Canonical signed image version, including the optional build number."""
    match = re.fullmatch(r"(\d+)\.(\d+)\.(\d+)(?:[+.]([0-9]+))?", value)
    if not match:
        raise DfuError("Use major.minor.revision[+build] for the firmware version")
    fields = tuple(int(field or "0") for field in match.groups())
    if any(number > limit for number, limit in zip(fields, (255, 255, 65535, 4294967295))):
        raise DfuError("Firmware version exceeds the image header field sizes")
    version = ".".join(str(field) for field in fields[:3])
    if fields[3]:
        version += f"+{fields[3]}"
    return version


def VerifyRelease(path, key, run=Run):
    if path.suffix.lower() != ".bin":
        raise DfuError("Select a signed BIN file")
    output = run([sys.executable, "-m", "imgtool.main", "verify",
                  "-k", str(key), str(path)])
    version = re.search(r"^Image version: (\S+)\s*$", output, re.MULTILINE)
    digest = re.search(r"^Image digest: ([0-9a-fA-F]{64})\s*$",
                       output, re.MULTILINE)
    if not version or not digest:
        raise DfuError("Could not read the verified image version and digest")
    return DfuRelease(path, ReleaseVersion(version.group(1)),
                      digest.group(1).lower())


@contextmanager
def PrepareRelease(path, key, run=Run):
    """Keep the verified file unchanged throughout the selected update."""
    path = Path(path)
    key = Path(key)
    if path.suffix.lower() != ".bin" or not path.is_file():
        raise DfuError("Select an existing signed BIN file")
    if not key.is_file():
        raise DfuError("Trusted verification key not found")
    with tempfile.TemporaryDirectory(prefix="iodfu-") as work:
        image = Path(work) / path.name
        shutil.copyfile(path, image)
        yield VerifyRelease(image, key.resolve(), run)


class DfuTransport(ABC):
    """Device discovery and completed signed-update operations."""

    @abstractmethod
    def Devices(self):
        pass

    @abstractmethod
    def ImageState(self, device):
        pass

    @abstractmethod
    def Upload(self, device, release):
        pass

    @abstractmethod
    def Reset(self, device):
        pass


class SmpUsbTransport(DfuTransport):
    """Native USB CDC using the installed Nordic SMP command-line client."""

    def __init__(self, run=Run):
        self.Run = run

    def Select(self, identifier=None):
        return SelectDevice(self, identifier)

    def Install(self, device, release, notify=print):
        Update(self, device, release, notify)

    def Devices(self):
        return ParseDevices(self.Run(["nrfutil", "device", "list",
                                      "--traits", "mcuBoot"]))

    def ImageState(self, device):
        return ParseImageState(self.Run(["nrfutil", "mcu-manager", "serial",
                                         "image-list", "--serial-port",
                                         device.Port]))

    def Upload(self, device, release):
        self.Run(["nrfutil", "mcu-manager", "serial", "image-upload",
                  "--serial-port", device.Port, "--firmware", str(release.Path)],
                 timeout=600, capture=False)

    def Reset(self, device):
        self.Run(["nrfutil", "mcu-manager", "serial", "reset",
                  "--serial-port", device.Port])


def SelectDevice(transport, port=None):
    devices = transport.Devices()
    if port:
        port = NormalizePort(port)
        devices = [device for device in devices if device.Port == port]
    if len(devices) != 1:
        if not devices:
            raise DfuError("No matching IOsonata DFU device found; enter USB recovery")
        raise DfuError("Multiple IOsonata DFU devices found; select one with --port")
    return devices[0]


def Update(transport, device, release, notify=print):
    """Complete an ordinary signed installation on one selected device."""
    # Discovery must still identify the same target when the update begins.
    if SelectDevice(transport, device.Port) != device:
        raise DfuError("Selected device changed; select it again")
    transport.ImageState(device)
    notify("Installing firmware...")
    transport.Upload(device, release)
    notify("Verifying installed firmware...")
    state = transport.ImageState(device)
    state["version"] = ReleaseVersion(state["version"])
    expected = {"version": release.Version, "hash": release.Digest,
                "bootable": "true", "confirmed": "true"}
    for field, value in expected.items():
        if state.get(field) != value:
            raise DfuError(f"Installed {field} does not match the signed release")
    notify("Firmware verified. Restarting device...")
    transport.Reset(device)
    notify("Installation verified; restart requested.")
