#!/usr/bin/env python3
"""Exercise nRF5340 USB regulator events and target-specific startup.

Compile the production regulator driver and selected controller functions with
register/clock stand-ins. Real MDK types and project links are checked separately
by the nRF5340 application-core managed builds. This is not a board USB test.
"""
from pathlib import Path
import os
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = (ROOT / 'ARM/Nordic/src/usb_nrf5x.cpp').read_text()
HEADER = (ROOT / 'ARM/Nordic/include/usb_ctrlr.h').read_text()


def function(source, name):
    match = re.search(r'(?:bool|void)\s+' + name + r'\([^;{}]*\)\s*\{', source)
    assert match, name
    end = source.index('{', match.start()) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]


NRF_H = r'''
#pragma once
#include <cstdint>
struct UsbReg {
 volatile uint32_t EVENTS_USBDETECTED, EVENTS_USBREMOVED, EVENTS_USBPWRRDY;
 volatile uint32_t INTENSET, USBREGSTATUS;
};
extern UsbReg regulator;
#define NRF_USBREGULATOR (&regulator)
#define USBREG_INTENSET_USBDETECTED_Msk 1U
#define USBREG_INTENSET_USBREMOVED_Msk 2U
#define USBREG_INTENSET_USBPWRRDY_Msk 4U
#define USBREG_USBREGSTATUS_VBUSDETECT_Msk 1U
#define USBREG_USBREGSTATUS_OUTPUTRDY_Msk 2U
constexpr int USBREGULATOR_IRQn = 55, USBD_IRQn = 54;
void NVIC_ClearPendingIRQ(int);
void NVIC_SetPriority(int, uint32_t);
void NVIC_EnableIRQ(int);
void __DSB();
'''
HARNESS = r'''
#include <cassert>
#include <cstdio>
#include "nrf.h"
#include "usb/usb.h"
UsbReg regulator;
struct {uint32_t EVENTCAUSE, ENABLE, EVENTS_USBRESET, INTEN, INTENCLR, INTENSET;} usbd;
#define NRF_USBD (&usbd)
constexpr uint32_t USBD_EVENTCAUSE_READY_Msk = 1U;
constexpr uint32_t USBD_INTEN_USBRESET_Msk = 1U;
constexpr uint32_t NRFX_USBD_READY_WAIT_LOOPS = 3U;
static volatile uint32_t s_UsbdDmaBusy;
static unsigned queued, priority, enabled, cleared;
static bool controllerReady, regulatorReady;
static unsigned controllerWaits, regulatorWaits;
void NVIC_ClearPendingIRQ(int irq) {
 assert(irq == USBREGULATOR_IRQn || irq == USBD_IRQn);
 ++cleared;
}
void NVIC_SetPriority(int irq, uint32_t p) {
 assert(irq == USBREGULATOR_IRQn);
 priority = p;
}
void NVIC_EnableIRQ(int irq) {assert(irq == USBREGULATOR_IRQn); ++enabled;}
void __DSB() {}
extern "C" void UsbProcessQue(int dev) {assert(dev == 0); ++queued;}
extern "C" void USBREGULATOR_IRQHandler(void);
void nRFUsbdVbusIntInit(uint32_t);
bool UsbdWaitReady(const volatile uint32_t *reg, uint32_t mask, uint32_t loops) {
 assert(loops == NRFX_USBD_READY_WAIT_LOOPS && usbd.ENABLE == 1);
 if (reg == &usbd.EVENTCAUSE) {
  assert(mask == USBD_EVENTCAUSE_READY_Msk);
  ++controllerWaits;
  return controllerReady;
 }
 assert(reg == &regulator.USBREGSTATUS && mask == USBREG_USBREGSTATUS_OUTPUTRDY_Msk);
 ++regulatorWaits;
 return regulatorReady;
}
'''
# Use the actual conditional busy-register selection. On nRF53, dereferencing
# the nRF52 errata address would fault this host test instead of using RAM.
start = SOURCE.index('#if defined(NRF5340_XXAA_APPLICATION)\n// nRF5340 has no')
end = SOURCE.index('// EP1-7', start)
HARNESS += SOURCE[start:end]
HARNESS += function(HEADER, 'UsbCtrlrVbusDetected')
for name in ('UsbdStartCtrlr', 'nRFUsbdDmaActive', 'nRFUsbdDmaLock', 'nRFUsbdDmaUnlock'):
    HARNESS += function(SOURCE, name)
HARNESS += r'''
int main() {
 regulator = {1, 1, 1, 0, 0};
 nRFUsbdVbusIntInit(6);
 assert(!regulator.EVENTS_USBDETECTED && !regulator.EVENTS_USBREMOVED &&
        !regulator.EVENTS_USBPWRRDY);
 assert(regulator.INTENSET == 7 && priority == 6 && enabled == 1 && cleared == 1);
 // Every event combination clears all asserted events and queues one dispatch.
 for (unsigned events = 0; events < 8; ++events) {
  regulator.EVENTS_USBDETECTED = events & 1;
  regulator.EVENTS_USBREMOVED = (events >> 1) & 1;
  regulator.EVENTS_USBPWRRDY = (events >> 2) & 1;
  queued = 0;
  USBREGULATOR_IRQHandler();
  assert(queued == unsigned(events != 0));
  assert(!regulator.EVENTS_USBDETECTED && !regulator.EVENTS_USBREMOVED &&
         !regulator.EVENTS_USBPWRRDY);
  USBREGULATOR_IRQHandler();
  assert(queued == unsigned(events != 0));
 }
 // Detection follows the current voltage, independently of stale edge events.
 for (unsigned status = 0; status < 4; ++status) {
  regulator.USBREGSTATUS = status;
  assert(UsbCtrlrVbusDetected(0) == bool(status & 1));
 }
 for (unsigned controller = 0; controller < 2; ++controller)
 for (unsigned power = 0; power < 2; ++power) {
  usbd = {0, 0, 1, 0xFFFF, 0, 0};
  controllerReady = controller;
  regulatorReady = power;
  controllerWaits = regulatorWaits = cleared = 0;
  const bool success = controller && power;
  assert(UsbdStartCtrlr() == success);
  assert(usbd.ENABLE == unsigned(success));
  assert(controllerWaits == 1 && regulatorWaits == controller);
  assert(cleared == unsigned(success));
  if (success) assert(!usbd.EVENTS_USBRESET && usbd.INTENCLR == 0xFFFF && usbd.INTENSET == 1);
  else assert(!usbd.INTENCLR && !usbd.INTENSET);
 }
 assert(!nRFUsbdDmaActive());
 for (unsigned i = 0; i < 16; ++i) {
  nRFUsbdDmaLock();
  assert(nRFUsbdDmaActive());
  nRFUsbdDmaUnlock();
  assert(!nRFUsbdDmaActive());
 }
 puts("PASS: nRF5340 regulator edges, power-ready retry, VBUS level, startup timeouts and RAM DMA ownership");
}
'''
with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    (root / 'usb').mkdir()
    (root / 'nrf.h').write_text(NRF_H)
    (root / 'usb/usb.h').write_text('#pragma once\nextern "C" void UsbProcessQue(int);\n')
    (root / 'test.cpp').write_text(HARNESS)
    exe = root / 'test'
    subprocess.run([os.environ.get('CXX', 'g++'), '-std=c++17', '-O2',
                    '-Wall', '-Wextra', '-Werror', '-fsanitize=undefined',
                    '-fno-sanitize-recover=all', '-DNRF5340_XXAA_APPLICATION',
                    '-I', str(root), str(root / 'test.cpp'),
                    str(ROOT / 'ARM/Nordic/nRF53/src/usb_nrf53.cpp'),
                    '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
