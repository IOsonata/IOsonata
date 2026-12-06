"""Locate the native DFU serial port under its USB device in the macOS I/O Registry."""
import plistlib
import subprocess
import sys

RECOVERY_ID = (0x1915, 0x5300)


def usb_devices(roots):
    devices = {}

    def visit(node, device):
        if "bDeviceClass" in node:
            vid, pid = node.get("idVendor"), node.get("idProduct")
            device = None
            if isinstance(vid, int) and isinstance(pid, int):
                key = (vid, pid, node.get("locationID"), node.get("IORegistryEntryID"))
                device = devices.setdefault(key, {
                    "name": node.get("USB Product Name") or node.get("IORegistryEntryName", "?"),
                    "ports": set(), "drivers": set(),
                })
        if device is not None:
            port = node.get("IOCalloutDevice")
            if isinstance(port, str) and port.startswith("/dev/cu."):
                device["ports"].add(port)
            if node.get("IOObjectClass"):
                device["drivers"].add(node["IOObjectClass"])
        for child in node.get("IORegistryEntryChildren", ()):
            visit(child, device)

    for root in roots:
        visit(root, None)
    return devices


def registry():
    result = subprocess.run(["ioreg", "-a", "-p", "IOService", "-r", "-k", "bDeviceClass"],
                            capture_output=True, check=True, timeout=5)
    return usb_devices(plistlib.loads(result.stdout))


def recovery_ports(devices):
    matches = [d for key, d in devices.items() if key[:2] == RECOVERY_ID]
    if len(matches) > 1:
        raise ValueError("Multiple native DFU devices are connected")
    return sorted(matches[0]["ports"]) if matches else []


def report(devices):
    for (vid, pid, _, _), device in devices.items():
        ports = ", ".join(sorted(device["ports"])) or "(no serial callout)"
        print(f'{vid:04x}:{pid:04x} {device["name"]}  {ports}', flush=True)
        if (vid, pid) == RECOVERY_ID:
            print("  Attached services: " + ", ".join(sorted(device["drivers"])), flush=True)
    if not any(key[:2] == RECOVERY_ID for key in devices):
        print("IORegistry has no USB device with recovery ID 1915:5300.", flush=True)


if __name__ == "__main__":
    if sys.platform != "darwin":
        sys.exit("This host USB check uses macOS ioreg.")
    report(registry())
