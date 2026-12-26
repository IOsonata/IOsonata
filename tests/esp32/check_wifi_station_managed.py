#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 I-SYST inc.
"""Inspect complete managed C6 station/MQTT/MQTT over TLS/CoAP/web server builds, without rebuilding."""
import argparse
import json
from pathlib import Path
import check_wifi_image as check


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', default='riscv-none-elf-')
    parser.add_argument('--configured', action='store_true', help='Require connected station/protocol code')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    check.FORBIDDEN_SYMBOLS = {'esp_wifi_init_internal', 'esp_wifi_start', 'hal_init', 'ppRxPkt', 'ppTxPkt'}
    base_required = set(check.REQUIRED)
    images = []
    for app in ('WifiStationDemo', 'MqttDemo', 'MqttTlsDemo', 'CoapDemo', 'WifiHttpServer'):
        check.PROJECT = check.BASE / 'exemples' / app / 'ioc'
        check.check_project()
        for mode in ('Debug', 'Release'):
            check.REQUIRED = set(base_required)
            # The network examples start the station and IP also without an
            # access point; the station joins the one of WifiCfg_t by itself
            check.REQUIRED |= {'WifiInit', 'IpInit',
                'Esp32WifiStaProcess()', 'Esp32WifiFrameRx(WifiMacRxView_t const*)',
                'WifiMacPacketInit(WifiMacPacketCfg_t const*)', 'WifiWpaRx'}
            if app != 'WifiStationDemo':
                check.REQUIRED.add('Esp32WifiStationConnect(__Net_Intrf_Dev*, WifiNetworkCfg_t const*)')
            elif args.configured:
                check.REQUIRED.add('WifiConnect')
            if args.configured and app in ('MqttDemo', 'MqttTlsDemo', 'CoapDemo'):
                check.REQUIRED |= {'SockIntrfInit', 'CoapInit' if app == 'CoapDemo' else 'MqttInit'}
            if args.configured and app == 'MqttTlsDemo':
                check.REQUIRED.add('TlsInit')
            if app == 'WifiHttpServer':
                check.REQUIRED |= {'HttpServerInit', 'SockIntrfListen'}
            elf = check.PROJECT / mode / (app + '.elf')
            result = check.check_image(args.prefix, elf)
            result['example'] = app
            result['credentials'] = 'dummy test configuration' if args.configured else 'repository defaults'
            result['wifi_config_sha256'] = check.digest(check.PROJECT.parent / 'src/wifi_config.h')
            result['size'] = '\n'.join(' '.join(line.split()[:-1]) for line in result['size'].splitlines())
            images.append(result)
            print(app, mode, 'native managed link PASS; hardware NOT RUN')
    args.output.write_text(json.dumps({'inputs': check.check_inputs(), 'images': images}, indent=2) + '\n')


if __name__ == '__main__':
    main()
