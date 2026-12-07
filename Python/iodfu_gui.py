#!/usr/bin/env python3
"""IODfu desktop firmware update utility."""
import argparse
import os
import queue
import sys
import threading
from pathlib import Path

from iodfu_ble import SmpBleTransport
from iodfu_host import DfuError, PrepareRelease, Run, ScanBleDevices, SmpUsbTransport


def GuiRun(args, timeout=30, capture=True):
    # Keep external-client output out of the desktop window.
    return Run(args, timeout=timeout, capture=True)


def Discover(mode):
    if mode == "Bluetooth":
        return SmpBleTransport(), ScanBleDevices()
    transport = SmpUsbTransport(run=GuiRun)
    return transport, transport.Devices()


def InstallSelected(mode, transport, device, firmware, key, approve, notify, progress,
                    prepare=PrepareRelease):
    with prepare(firmware, key) as release:
        identifier = device.Id if mode == "Bluetooth" else device.Port
        if transport.Select(identifier) != device:
            raise DfuError("Selected device changed. Refresh the device list.")
        if not approve(device, release):
            return False
        if mode == "Bluetooth":
            transport.Install(device, release, notify=notify, progress=progress)
        else:
            transport.Install(device, release, notify=notify)
        return True


class DfuGui:
    def __init__(self, root, key, tk, ttk, dialogs, messagebox):
        self.Root = root
        self.Key = key
        self.Tk = tk
        self.Dialogs = dialogs
        self.MessageBox = messagebox
        self.Events = queue.Queue()
        self.Busy = False
        self.Devices = []
        self.Transport = None
        self.Mode = tk.StringVar(value="USB")
        self.Firmware = tk.StringVar()
        self.Status = tk.StringVar(value="Select a device and firmware.")
        root.title("IODfu - Firmware Update")
        root.minsize(480, 290)
        root.protocol("WM_DELETE_WINDOW", self.Close)

        panel = ttk.Frame(root, padding=20)
        panel.pack(fill="both", expand=True)
        panel.columnconfigure(0, weight=1)
        ttk.Label(panel, text="IOsonata Firmware Update",
                  font=("TkDefaultFont", 15, "bold")).grid(row=0, column=0,
                                                          columnspan=2, sticky="w")
        ttk.Label(panel, text="Connection").grid(row=1, column=0, sticky="w", pady=(16, 3))
        self.Connection = ttk.Combobox(panel, textvariable=self.Mode,
                                       values=("USB", "Bluetooth"), state="readonly")
        self.Connection.grid(row=2, column=0, columnspan=2, sticky="ew")
        self.Connection.bind("<<ComboboxSelected>>", lambda _: self.Refresh())
        ttk.Label(panel, text="Device").grid(row=3, column=0, sticky="w", pady=(12, 3))
        self.Device = ttk.Combobox(panel, state="readonly")
        self.Device.grid(row=4, column=0, sticky="ew", padx=(0, 8))
        self.Device.bind("<<ComboboxSelected>>", lambda _: self.Controls())
        self.RefreshButton = ttk.Button(panel, text="Refresh", command=self.Refresh)
        self.RefreshButton.grid(row=4, column=1, sticky="ew")
        ttk.Label(panel, text="Firmware file").grid(row=5, column=0, sticky="w", pady=(12, 3))
        self.File = ttk.Entry(panel, textvariable=self.Firmware, state="readonly")
        self.File.grid(row=6, column=0, sticky="ew", padx=(0, 8))
        self.Browse = ttk.Button(panel, text="Browse...", command=self.BrowseFile)
        self.Browse.grid(row=6, column=1, sticky="ew")
        self.Bar = ttk.Progressbar(panel, mode="determinate", maximum=100)
        self.Bar.grid(row=7, column=0, columnspan=2, sticky="ew", pady=(18, 8))
        ttk.Label(panel, textvariable=self.Status, wraplength=440).grid(
            row=8, column=0, columnspan=2, sticky="w")
        self.UpdateButton = ttk.Button(panel, text="Update Firmware", command=self.Update)
        self.UpdateButton.grid(row=9, column=0, columnspan=2, sticky="e", pady=(16, 0))
        self.Controls()
        root.after(75, self.Poll)
        root.after(100, self.Refresh)

    def Controls(self):
        idle = not self.Busy
        self.Connection.configure(state="readonly" if idle else "disabled")
        self.Device.configure(state="readonly" if idle and self.Devices else "disabled")
        self.RefreshButton.configure(state="normal" if idle else "disabled")
        self.Browse.configure(state="normal" if idle else "disabled")
        ready = idle and self.Device.current() >= 0 and bool(self.Firmware.get())
        self.UpdateButton.configure(state="normal" if ready else "disabled")

    def BrowseFile(self):
        path = self.Dialogs.askopenfilename(parent=self.Root, title="Select signed firmware",
                                            filetypes=[("Signed firmware", "*.bin")])
        if path:
            self.Firmware.set(path)
        self.Controls()

    def Start(self, action):
        self.Busy = True
        self.Controls()

        def worker():
            try:
                action()
            except Exception as exc:
                self.Events.put(("error", str(exc)))
            finally:
                self.Events.put(("idle", None))

        threading.Thread(target=worker).start()

    def Refresh(self):
        if self.Busy:
            return
        mode = self.Mode.get()
        self.Devices = []
        self.Transport = None
        self.Device.set("")
        self.Device.configure(values=())
        self.Bar.stop()
        self.Bar.configure(mode="determinate", value=0)
        self.Status.set("Searching for devices...")

        def action():
            transport, devices = Discover(mode)
            self.Events.put(("devices", (transport, devices)))

        self.Start(action)

    def Update(self):
        index = self.Device.current()
        if self.Busy or index < 0 or not self.Firmware.get():
            return
        mode = self.Mode.get()
        transport = self.Transport
        device = self.Devices[index]
        firmware = Path(self.Firmware.get())
        self.Bar.configure(mode="determinate", value=0)
        self.Status.set("Verifying firmware and selected device...")

        def approve(target, release):
            result = []
            done = threading.Event()
            self.Events.put(("confirm", (target, release, result, done)))
            done.wait()
            return bool(result and result[0])

        def action():
            installed = InstallSelected(
                mode, transport, device, firmware, self.Key, approve,
                lambda status: self.Events.put(("status", status)),
                lambda percent: self.Events.put(("progress", percent)))
            self.Events.put(("complete", (installed, mode)))

        self.Start(action)

    def Poll(self):
        while True:
            try:
                kind, value = self.Events.get_nowait()
            except queue.Empty:
                break
            if kind == "devices":
                self.Transport, self.Devices = value
                self.Device.configure(values=[
                    f"{device.Name} ({device.Id})"
                    + (f" - {device.Port}" if hasattr(device, "Port") else "")
                    for device in self.Devices])
                if self.Devices:
                    if len(self.Devices) == 1:
                        self.Device.current(0)
                    self.Status.set("Select a device and firmware.")
                else:
                    self.Status.set("No compatible device found. Check the connection.")
            elif kind == "confirm":
                target, release, result, done = value
                try:
                    result.append(self.MessageBox.askyesno(
                        "Install firmware",
                        f"Install verified version {release.Version} on {target.Name}\n"
                        f"({target.Id})?", parent=self.Root))
                finally:
                    done.set()
            elif kind == "status":
                self.Status.set(value)
                if self.Mode.get() == "USB":
                    if value == "Installing firmware...":
                        self.Bar.configure(mode="indeterminate")
                        self.Bar.start(15)
                    elif value == "Verifying installed firmware...":
                        self.Bar.stop()
                        self.Bar.configure(mode="determinate", value=100)
            elif kind == "progress":
                self.Bar.configure(mode="determinate", value=value)
            elif kind == "complete":
                installed, mode = value
                self.Bar.stop()
                self.Bar.configure(mode="determinate", value=100 if installed else 0)
                if not installed:
                    self.Status.set("Update cancelled.")
                elif mode == "USB":
                    self.Status.set("Installation verified. Restart requested.")
                else:
                    self.Status.set("Installation complete. Running firmware verified.")
            elif kind == "error":
                self.Bar.stop()
                self.Bar.configure(mode="determinate")
                self.Status.set("Update unavailable: " + value)
            elif kind == "idle":
                self.Busy = False
                self.Controls()
        self.Root.after(75, self.Poll)

    def Close(self):
        if self.Busy:
            self.MessageBox.showinfo("IODfu", "Please wait for the current operation.",
                                     parent=self.Root)
        else:
            self.Root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--key", type=Path, default=os.environ.get("IODFU_VERIFY_KEY"),
                        help="Trusted product verification key (or IODFU_VERIFY_KEY)")
    args = parser.parse_args()
    if not args.key or not args.key.is_file():
        print("IODfu: set IODFU_VERIFY_KEY or provide a valid product --key.", file=sys.stderr)
        return 1
    try:
        import tkinter as tk
        from tkinter import filedialog, messagebox, ttk
        root = tk.Tk()
    except (ImportError, RuntimeError) as exc:
        print(f"IODfu: cannot open the desktop interface: {exc}", file=sys.stderr)
        return 1
    except Exception as exc:
        print(f"IODfu: cannot open the desktop interface: {exc}", file=sys.stderr)
        return 1
    DfuGui(root, args.key.resolve(), tk, ttk, filedialog, messagebox)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
