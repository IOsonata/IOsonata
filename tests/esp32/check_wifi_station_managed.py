#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Inspect complete managed C6 station/MQTT/CoAP builds, without rebuilding."""
import argparse
import json
import re
from pathlib import Path
import check_wifi_mac_probe as check


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--configured', action='store_true', help='Require connected station/protocol code')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    check.FORBIDDEN_SYMBOLS = {'esp_wifi_init_internal', 'esp_wifi_start', 'hal_init', 'ppRxPkt', 'ppTxPkt'}
    base_required = set(check.REQUIRED)
    images = []
    for app in ('WifiStationDemo', 'MqttDemo', 'CoapDemo'):
        check.PROJECT = check.BASE / 'exemples' / app / 'ioc'
        check.check_project()
        for mode in ('Debug', 'Release'):
            check.REQUIRED = set(base_required)
            # Empty MQTT/CoAP configuration deliberately leaves the station
            # stopped; its unreferenced functions may be garbage-collected.
            if args.configured or app == 'WifiStationDemo':
                check.REQUIRED |= {'WifiInit', 'IpInit',
                    'Esp32WifiStaProcess()', 'Esp32WifiFrameRx(WifiMacRxView_t const*)',
                    'WifiMacPacketInit(WifiMacPacketCfg_t const*)', 'wpa_sm_rx_eapol'}
            else:
                check.REQUIRED -= {name for name in check.REQUIRED if
                    name.startswith(('Esp32Phy', 'Esp32C6Wifi', 'register_chipv7_phy', 'phy_close_rf'))}
            if args.configured:
                check.REQUIRED.add('WifiConnect')
            if args.configured and app != 'WifiStationDemo':
                check.REQUIRED |= {'SockIntrfInit', 'MqttInit' if app == 'MqttDemo' else 'CoapInit'}
            elf = check.PROJECT / mode / (app + '.elf')
            result = check.check_image(args.prefix, elf)
            result['example'] = app
            result['credentials'] = 'dummy test configuration' if args.configured else 'repository defaults'
            result['wifi_config_sha256'] = check.digest(check.PROJECT.parent / 'src/wifi_config.h')
            result['size'] = '\n'.join(' '.join(line.split()[:-1]) for line in result['size'].splitlines())
            images.append(result)
            print(app, mode, 'native managed link PASS; hardware NOT RUN')
    # The deadline implementation must not allocate a peripheral timer.
    archive = check.BASE / 'lib/ioc/Release/libIOsonata_ESP32C6.a'
    symbols = check.run(args.prefix, 'nm', '-A', '-C', archive)
    for line in symbols.splitlines():
        if ':wifi_timer_esp32c6.o:' in line:
            check.require(not re.search(r' U (?:TimerInit|.*TimerEnableTrigger|TimerPowerOff)\b', line),
                          'Wi-Fi deadline code owns a peripheral timer')
    args.output.write_text(json.dumps({'inputs': check.check_inputs(), 'images': images}, indent=2) + '\n')


if __name__ == '__main__':
    main()
