#!/usr/bin/env python3
"""Test nRF5340 cable IRQ; optionally compile USBD against the real nrfx MDK.

Pass --mdk PATH to nrfx/bsp/stable/mdk to check the complete shared endpoint,
ISO and regulator sources against Nordic's nRF5340 register declarations.
Only CPU intrinsics and the unrelated FICR HAL call are replaced on the host.
"""
from pathlib import Path
import argparse
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--mdk', type=Path)
args = parser.parse_args()
CXX = os.environ.get('CXX', 'g++')

NRF = r'''
#pragma once
#include <cstdint>
struct Regulator {
 uint32_t EVENTS_USBDETECTED, EVENTS_USBREMOVED, EVENTS_USBPWRRDY, INTENSET;
};
extern Regulator g_Reg;
#define NRF_USBREGULATOR (&g_Reg)
#define USBREG_INTENSET_USBDETECTED_Msk (1U << 0)
#define USBREG_INTENSET_USBREMOVED_Msk (1U << 1)
#define USBREG_INTENSET_USBPWRRDY_Msk (1U << 2)
enum { USBREGULATOR_IRQn = 55 };
void NVIC_ClearPendingIRQ(int);
void NVIC_SetPriority(int, uint32_t);
void NVIC_EnableIRQ(int);
'''
HARNESS = r'''
#include <cassert>
#include <cstdio>
#include "nrf.h"
Regulator g_Reg;
static unsigned calls, priority;
static bool enabled;
void NVIC_ClearPendingIRQ(int irq) { assert(irq == 55); }
void NVIC_SetPriority(int irq, uint32_t p) { assert(irq == 55); priority = p; }
void NVIC_EnableIRQ(int irq) { assert(irq == 55); enabled = true; }
extern "C" void UsbProcessQue(int dev) { assert(dev == 0); calls++; }
void nRFUsbdVbusIntInit(uint32_t);
extern "C" void USBREGULATOR_IRQHandler(void);
int main() {
 g_Reg = {1, 1, 1, 0};
 nRFUsbdVbusIntInit(6);
 assert(enabled && priority == 6 && g_Reg.INTENSET == 7);
 assert(!g_Reg.EVENTS_USBDETECTED && !g_Reg.EVENTS_USBREMOVED && !g_Reg.EVENTS_USBPWRRDY);
 USBREGULATOR_IRQHandler();
 assert(calls == 0);
 g_Reg.EVENTS_USBDETECTED = 1;
 USBREGULATOR_IRQHandler();
 assert(calls == 1 && !g_Reg.EVENTS_USBDETECTED);
 g_Reg.EVENTS_USBPWRRDY = 1;
 USBREGULATOR_IRQHandler();
 assert(calls == 2 && !g_Reg.EVENTS_USBPWRRDY);
 g_Reg.EVENTS_USBREMOVED = 1;
 USBREGULATOR_IRQHandler();
 assert(calls == 3 && !g_Reg.EVENTS_USBREMOVED);
 g_Reg.EVENTS_USBDETECTED = g_Reg.EVENTS_USBPWRRDY = 1;
 USBREGULATOR_IRQHandler();
 assert(calls == 4 && !g_Reg.EVENTS_USBDETECTED && !g_Reg.EVENTS_USBPWRRDY);
 puts("PASS: nRF5340 USBREGULATOR attach, power-ready, removal and coalesced interrupts");
}
'''

CORE = r'''
#pragma once
#include <cstdint>
#define __I volatile const
#define __O volatile
#define __IO volatile
static inline void __DSB() {}
static inline void __ISB() {}
static inline unsigned __CLZ(uint32_t x) { return __builtin_clz(x); }
static inline uint32_t __ROR(uint32_t x, unsigned n) { return (x >> n) | (x << (32 - n)); }
static inline void NVIC_DisableIRQ(IRQn_Type) {}
static inline void NVIC_EnableIRQ(IRQn_Type) {}
static inline void NVIC_ClearPendingIRQ(IRQn_Type) {}
static inline void NVIC_SetPriority(IRQn_Type, uint32_t) {}
'''
MDK_NRF = r'''
#pragma once
#include "nrf5340_application.h"
#include "nrf5340_application_bitfields.h"
#define NRF_USBD NRF_USBD_S
#define NRF_USBREGULATOR NRF_USBREGULATOR_S
#define NRF_FICR NRF_FICR_S
'''

with tempfile.TemporaryDirectory() as directory:
    d = Path(directory)
    (d / 'usb').mkdir()
    (d / 'nrf.h').write_text(NRF)
    (d / 'usb/usb.h').write_text('extern "C" void UsbProcessQue(int);\n')
    (d / 'test.cpp').write_text(HARNESS)
    source = ROOT / 'ARM/Nordic/nRF53/src/usb_ctrlr_nrf53_vbus.cpp'
    subprocess.run([CXX, '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=undefined', '-fno-sanitize-recover=all',
                    '-I', str(d), str(d / 'test.cpp'), str(source),
                    '-o', str(d / 'test')], check=True)
    subprocess.run([str(d / 'test')], check=True)

    if args.mdk:
        # Header-only CPU stand-in. The register types, offsets and masks
        # below come from the installed SDK, never from the test model.
        (d / 'usb/usb.h').unlink()
        (d / 'nrf.h').write_text(MDK_NRF)
        (d / 'core_cm33.h').write_text(CORE)
        (d / 'system_nrf5340_application.h').write_text('')
        (d / 'nrf_peripherals.h').write_text('#define USBD_PRESENT 1\n')
        (d / 'nrf_erratas.h').write_text('')
        (d / 'hal').mkdir()
        (d / 'hal/nrf_ficr.h').write_text(
            'static inline uint32_t nrf_ficr_deviceid_get(const NRF_FICR_Type *p, '
            'unsigned i) { return p->INFO.DEVICEID[i]; }\n')
        sources = [source, ROOT / 'ARM/Nordic/nRF52/src/usb_ctrlr_nrf52.cpp',
                   ROOT / 'ARM/Nordic/nRF52/src/usb_ctrlr_nrf52_iso.cpp']
        command = [CXX, '-std=gnu++23', '-fsyntax-only', '-fpermissive',
                   '-DNRF5340_XXAA_APPLICATION', '-DIRQ_PRIO_LOW=5']
        for inc in [d, args.mdk, ROOT / 'include', ROOT / 'ARM/Nordic/include']:
            command += ['-I', str(inc)]
        subprocess.run(command + [str(p) for p in sources], check=True)
        print('PASS: shared USBD, ISO and regulator sources compile with nRF5340 MDK registers')
