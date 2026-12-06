"""Regression checks for the two macOS USB registry views used by the DFU bench."""
import plistlib
import subprocess
import unittest
from unittest.mock import patch

from dfu_macos_usb import recovery_ports, registry, usb_devices


def node(entry, location, *children, usb_id=(0x1915, 0x5300)):
    return dict(IORegistryEntryID=entry, idVendor=usb_id[0], idProduct=usb_id[1],
                bDeviceClass=0xef, locationID=location, IORegistryEntryChildren=children)


class RecoveryPortsTest(unittest.TestCase):
    def test_single_root_and_array_archives(self):
        port = "/dev/cu.usbmodem1"
        physical = node(10, 0x14000000)
        usb = {"IORegistryEntryChildren": [physical]}
        driver = node(11, physical["locationID"], {"IOCalloutDevice": port})
        for usb_tree in (usb, [usb]):
            for services in (driver, [driver], []):
                with self.subTest(usb_type=type(usb_tree), service_tree=services):
                    archives = [subprocess.CompletedProcess([], 0, plistlib.dumps(tree))
                                for tree in (usb_tree, services)]
                    with patch("dfu_macos_usb.subprocess.run", side_effect=archives):
                        self.assertEqual(recovery_ports(registry()), [port] if services else [])

    def test_compatibility_and_host_services_share_physical_port(self):
        physical = node(10, 0x14000000)
        port = dict(IOCalloutDevice="/dev/cu.usbmodem1", IOObjectClass="IOSerialBSDClient")
        driver = node(11, physical["locationID"], port)
        other = node(20, 0x14010000, dict(IOCalloutDevice="/dev/cu.jlink"), usb_id=(0x1366, 1))
        devices = usb_devices([physical, other], [physical, driver, driver, other])
        self.assertEqual(recovery_ports(devices), [port["IOCalloutDevice"]])

    def test_usb_without_serial_driver(self):
        physical = node(10, 0x14000000)
        self.assertEqual(recovery_ports(usb_devices([physical], [physical])), [])
        self.assertIsNone(recovery_ports(usb_devices([], [physical])))

    def test_two_physical_devices_report_both_locations(self):
        devices = usb_devices([node(10, 0x14000000), node(12, 0x14010000)], [])
        with self.assertRaisesRegex(ValueError, r"(?s)0x14000000.*0x14010000"):
            recovery_ports(devices)


if __name__ == "__main__":
    unittest.main()
