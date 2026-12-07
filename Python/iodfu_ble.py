"""Signed firmware installation using the native BLE SMP client."""
import asyncio

from iodfu_host import DfuError, ReleaseVersion, SelectBleDevice


class SmpBleTransport:
    def Select(self, identifier=None):
        return SelectBleDevice(identifier)

    def Install(self, device, release, notify=print, progress=None):
        try:
            asyncio.run(self.InstallAsync(device, release, notify, progress))
        except DfuError:
            raise
        except Exception as exc:
            raise DfuError(f"BLE update failed: {exc}") from exc

    async def InstallAsync(self, device, release, notify, progress=None):
        try:
            from smpclient import SMPClient
            from smpclient.generics import success
            from smpclient.requests.image_management import ImageStatesRead, ImageStatesWrite
            from smpclient.requests.os_management import ResetWrite
            from smpclient.transport.ble import SMPBLETransport
        except ImportError as exc:
            raise DfuError("BLE update requires smpclient[ble] in this Python environment") from exc

        if await asyncio.wait_for(
                self.RunInstallation(device, release, notify, SMPClient, SMPBLETransport,
                                     success, ImageStatesRead, ImageStatesWrite, ResetWrite, progress),
                timeout=900) is False:
            raise DfuError("Restart requested, but the running firmware could not be verified")

    async def RunInstallation(self, device, release, notify, client_type, transport_type,
                              success, read, confirm, reset, progress=None):
        data = release.Path.read_bytes()
        digest = bytes.fromhex(release.Digest)

        def client():
            return client_type(transport_type(), device.Id, timeout_s=15)

        async def request(connection, command):
            result = await connection.request(command)
            if not success(result):
                raise DfuError(f"Device rejected {type(command).__name__}: {result}")
            return result

        async def images(connection):
            return (await request(connection, read())).images

        def matching(image, slot):
            return (image.slot == slot and image.hash == digest
                    and ReleaseVersion(image.version) == release.Version
                    and image.bootable is True)

        async with client() as connection:
            state = await images(connection)
            running = [image for image in state if image.slot == 0 and image.active]
            if len(running) != 1 or not running[0].bootable:
                raise DfuError("Device does not report a valid running application")
            if matching(running[0], 0) and running[0].confirmed:
                notify("Firmware is already installed and verified.")
                return True
            notify("Installing firmware...")
            last = 0
            percent = 0
            if progress is not None:
                progress(0)
            async for offset in connection.upload(data):
                last = offset
                current = (100 * offset) // len(data)
                if progress is not None:
                    if current != percent:
                        progress(current)
                elif current // 10 > percent // 10:
                    notify(f"Upload: {current}%")
                percent = current
            if last != len(data):
                raise DfuError("Firmware upload did not complete")
            state = await images(connection)
            candidate = [image for image in state if matching(image, 1)]
            if len(candidate) != 1:
                raise DfuError("Staged firmware does not match the signed release")
            state = (await request(connection, confirm(hash=digest, confirm=True))).images
            if not any(matching(image, 1) and image.pending and image.permanent
                       for image in state):
                raise DfuError("Device did not mark the signed firmware for installation")
            notify("Firmware verified. Restarting device...")
            await request(connection, reset())

        notify("Waiting for the updated application...")
        # Reconnect only to the originally selected OS device identifier.
        for _ in range(3):
            await asyncio.sleep(3)
            try:
                async with client() as connection:
                    state = await images(connection)
            except Exception:
                continue
            if any(matching(image, 0) and image.active and image.confirmed
                   for image in state):
                notify("Installation complete. Running firmware verified.")
                return True
        return False
