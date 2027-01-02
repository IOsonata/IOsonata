#!/usr/bin/env python3
"""Install the Nordic nRF71 Wi-Fi firmware interface headers for IOcomposer."""

import argparse
import hashlib
import pathlib
import subprocess
import tempfile


REPO = "https://github.com/nrfconnect/sdk-nrf.git"
REVISION = "2afeec80350b7c90b99abee0e3b1f60c7aebbeda"
INCLUDE = pathlib.Path("drivers/wifi/nrf71/inc/common/fw_if")
DEFAULT_DIR = pathlib.Path(__file__).resolve().parents[2] / "external/nrf71_wifi"
HEADERS = {
	"nrf71_wifi_common.h": "18f2accb2ccc974b86f47383eff9dcc0e6b10173a087e17adf79693f48b78a5a",
	"nrf71_wifi_ctrl.h": "dfcba7ccab96a8c8d6446e883d17160284e62c5f1ea56a7be165b6d7cfeb613d",
	"nrf71_wifi_debug_stats.h": "69ee8498d39951a89589661de228dd8796453dba861830312f669f91f27d6d84",
	"nrf71_wifi_rf.h": "4cb90cd3edfac2da78eaf85fb37dbb463338eed0963ace564cfbc43da869c7a5",
	"pack_def.h": "40b4a4acb29c147dacb6d377d0c06f9cd9b5d79446e0ea2275b5a5eaf4d626de",
}


def checkout(path):
	subprocess.run(["git", "init", "-q", str(path)], check=True)
	cmd = ["git", "-C", str(path), "-c", "core.autocrlf=false"]
	subprocess.run(cmd + ["fetch", "-q", "--depth=1", "--filter=blob:none",
						  REPO, REVISION], check=True)
	subprocess.run(cmd + ["checkout", "-q", "FETCH_HEAD", "--", str(INCLUDE)], check=True)


def install(source, dest):
	target = dest / "common/fw_if"
	headers = {}
	for name, digest in HEADERS.items():
		data = (source / INCLUDE / name).read_bytes().replace(b"\r\n", b"\n")
		if hashlib.sha256(data).hexdigest() != digest:
			raise ValueError(f"Unexpected {name}, use sdk-nrf {REVISION}")
		if (target / name).exists() and (target / name).read_bytes() != data:
			raise ValueError(f"Existing file differs, kept {target / name}")
		headers[name] = data
	target.mkdir(parents=True, exist_ok=True)
	for name, data in headers.items():
		if not (target / name).exists():
			with (target / name).open("xb") as output:
				output.write(data)
	print(f"nRF71 Wi-Fi firmware headers {REVISION[:8]} in {target}")


def main():
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument("--sdk-nrf", type=pathlib.Path, help="Use an existing Nordic checkout")
	parser.add_argument("--dest", type=pathlib.Path, default=DEFAULT_DIR)
	args = parser.parse_args()
	if args.sdk_nrf:
		install(args.sdk_nrf, args.dest)
	else:
		with tempfile.TemporaryDirectory() as folder:
			source = pathlib.Path(folder)
			checkout(source)
			install(source, args.dest)


if __name__ == "__main__":
	main()
