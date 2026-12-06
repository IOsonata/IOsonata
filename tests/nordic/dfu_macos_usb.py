"""Locate the native DFU serial port under its USB device in the macOS I/O Registry."""
import plistlib
import subprocess
import sys

RECOVERY_ID = (0x1915, 0x5300)


def registry_nodes(roots):
    for node in roots:
        yield node
        yield from registry_nodes(node.get("IORegistryEntryChildren", ()))


def usb_devices(usb_roots, service_roots):
    devices = {}
    locations = {}
    for node in registry_nodes(usb_roots):
        vid, pid = node.get("idVendor"), node.get("idProduct")
        if isinstance(vid, int) and isinstance(pid, int):
            device = devices.setdefault(node["IORegistryEntryID"], {
                "id": (vid, pid), "location": node.get("locationID"),
                "name": node.get("USB Product Name") or node.get("IORegistryEntryName", "?"),
                "ports": set(), "drivers": set(),
            })
            if device["location"]:
                locations[(vid, pid, device["location"])] = device

    def attach(node, device):
        entry = node.get("IORegistryEntryID")
        if entry in devices:
            device = devices[entry]
        elif "bDeviceClass" in node and node.get("locationID"):
            # The IOUSB compatibility entry and the host driver for one device
            # can have separate registry IDs at the same physical location.
            key = (node.get("idVendor"), node.get("idProduct"), node["locationID"])
            device = locations.get(key)
        if device is not None:
            port = node.get("IOCalloutDevice")
            if isinstance(port, str) and port.startswith("/dev/cu."):
                device["ports"].add(port)
            driver = node.get("IOObjectClass")
            if driver:
                if isinstance(node.get("bInterfaceClass"), int):
                    driver += f' (interface class 0x{node["bInterfaceClass"]:02x})'
                device["drivers"].add(driver)
        for child in node.get("IORegistryEntryChildren", ()):
            attach(child, device)

    for root in service_roots:
        attach(root, None)
    return devices


def registry_tree(plane, *filters):
    result = subprocess.run(["ioreg", "-a", "-l", "-p", plane, *filters],
                            capture_output=True, check=True, timeout=5)
    roots = plistlib.loads(result.stdout)
    if isinstance(roots, dict):
        return [roots]
    if isinstance(roots, list) and all(isinstance(node, dict) for node in roots):
        return roots
    raise ValueError(f"Unexpected ioreg plist root for {plane}: {type(roots).__name__}")


def registry():
    # IOService also contains interfaces and drivers which repeat the USB IDs.
    # Use IOUSB for physical devices, then follow their IOService descendants.
    usb = registry_tree("IOUSB")
    services = registry_tree("IOService", "-r", "-k", "bDeviceClass")
    return usb_devices(usb, services)


def describe(device):
    vid, pid = device["id"]
    location = device["location"]
    where = f" at {location:#010x}" if isinstance(location, int) else ""
    ports = ", ".join(sorted(device["ports"])) or "(no serial callout)"
    return f'{vid:04x}:{pid:04x} {device["name"]}{where}  {ports}'


def recovery_ports(devices):
    matches = [d for d in devices.values() if d["id"] == RECOVERY_ID]
    if len(matches) > 1:
        raise ValueError("Multiple native DFU devices on USB:\n  " +
                         "\n  ".join(describe(d) for d in matches))
    return sorted(matches[0]["ports"]) if matches else None


def report(devices):
    for device in devices.values():
        print(describe(device), flush=True)
        if device["id"] == RECOVERY_ID:
            print("  Attached services: " + ", ".join(sorted(device["drivers"])), flush=True)
    if not any(d["id"] == RECOVERY_ID for d in devices.values()):
        print("IORegistry has no USB device with recovery ID 1915:5300.", flush=True)


if __name__ == "__main__":
    if sys.platform != "darwin":
        sys.exit("This host USB check uses macOS ioreg.")
    report(registry())
