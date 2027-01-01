"""Compile the nRF91x1 board selections and check the Thingy physical pin map."""
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[2]
examples = root / 'ARM/Nordic/nRF91/nRF91x1/exemples'
nrfxlib = Path(os.environ.get('NRFXLIB_ROOT', root.parent / 'external/sdk-nrfxlib'))
names = '''AssetTracker BleLteGateway Blinky LedDemo PwmDemo TimerDemo
CoreClockTest CorePowerTest TimerTest NvmDemo WdtDemo CryptoTest
UartPrbsRxTest UartPrbsTxTest UartRetargetDemo UartSlipPrbsRxTest UartSlipPrbsTxTest
LteModemInfo LteAtClient LteUdp LteUdpTaktOS GnssDemo MqttDemo MqttTlsDemo CoapDemo'''.split()
unsupported = 'AdcDemo DfuBoot EepromDemo I2CMasterSlave SPIMasterSlave LvglDisplay TPHDemo'.split()
includes = [root / 'include', root / 'exemples/net', root / 'ARM/Nordic/include', root / 'ARM/Nordic/nRF91/include',
            nrfxlib / 'nrf_modem/include']
flags = [os.environ.get('CXX', 'g++'), '-std=gnu++23', '-fsyntax-only', '-Wall', '-Werror',
         '-Wno-unused-variable', '-Wno-unused-const-variable', '-DIRQ_PRIO_LOW=5']
probe = r'''
#include <stdint.h>
#include "coredev/uart.h"
#include "coredev/pwm.h"
#include "board.h"
#if defined(UART_PINS)
static constexpr IOPinCfg_t uart[] = UART_PINS;
static_assert(sizeof(uart) / sizeof(uart[0]) == 2);
static_assert(uart[0].PortNo == 0 && uart[0].PinNo == 0);
static_assert(uart[1].PortNo == 0 && uart[1].PinNo == 1);
#elif defined(UART_RX_PIN)
static_assert(UART_RX_PIN == 0 && UART_TX_PIN == 1);
#endif
#ifdef UART_BAUDRATE
static_assert(UART_BAUDRATE == 115200);
#endif
#ifdef WAKE_BUT_PIN
static_assert(WAKE_BUT_PIN == 26);
#endif
#ifdef BUTTON_PINS_MAP
static constexpr IOPinCfg_t buttons[] = BUTTON_PINS_MAP;
static_assert(sizeof(buttons) / sizeof(buttons[0]) == 1);
static_assert(buttons[0].PinNo == 26 && buttons[0].Res == IOPINRES_PULLUP);
#endif
#ifdef LED_PINS_MAP
static constexpr IOPinCfg_t leds[] = LED_PINS_MAP;
static_assert(sizeof(leds) / sizeof(leds[0]) == 3);
static_assert(leds[0].PinNo == 29 && leds[1].PinNo == 31 && leds[2].PinNo == 30);
static_assert(LED1_ACTIVE == LED_LOGIC_HIGH && LED2_ACTIVE == LED_LOGIC_HIGH && LED3_ACTIVE == LED_LOGIC_HIGH);
#endif
#ifdef PWM_CHAN_CFG
static constexpr PwmChanCfg_t pwm[] = { PWM_CHAN_CFG };
static_assert(pwm[0].Port == 0 && pwm[0].Pin == 29 && pwm[0].Pol == PWM_POL_HIGH);
static_assert(pwm[1].Port == 0 && pwm[1].Pin == 31 && pwm[1].Pol == PWM_POL_HIGH);
#endif
#ifdef PULSE_TRAIN_PINS_MAP
#error "GPIO pulse sweep must not drive Thingy reset or RF control pins"
#endif
#ifdef HCI_UART_PINS
static constexpr IOPinCfg_t hci[] = HCI_UART_PINS;
static_assert(HCI_UART_DEVNO == 1 && HCI_UART_RATE == 1000000);
static_assert(HCI_UART_FLOWCTRL == UART_FLWCTRL_NONE);
static_assert(sizeof(hci) / sizeof(hci[0]) == 2);
static_assert(hci[0].PinNo == 4 && hci[1].PinNo == 5);
#endif
#ifdef PMIC_DEV
static constexpr IOPinCfg_t pmic[] = PMIC_I2C_PINS;
static constexpr PwrMgntCfg_t power = PMIC_CFG;
static_assert(PMIC_I2C_DEVNO == 2 && sizeof(pmic) / sizeof(pmic[0]) == 2);
static_assert(pmic[0].PinNo == 9 && pmic[1].PinNo == 8);
static_assert(power.DevAddr == 0x6b && power.ChrgCurr == 0 && power.NbVout == 0);
static_assert(power.pBatProf == nullptr && !power.bIntEn);
#elif defined(PMIC_ENABLE) && PMIC_ENABLE
#error "Enabled PMIC has no device"
#endif
'''
with tempfile.TemporaryDirectory() as temp:
    source = Path(temp) / 'board.cpp'
    source.write_text(probe)
    for name in names:
        project = examples / name
        settings = ET.parse(project / 'ioc/.cproject')
        for configuration in settings.findall('.//cconfiguration'):
            # Managed include paths are relative to ioc/Debug or ioc/Release.
            config = configuration.find('storageModule').get('name')
            for tool in configuration.findall('.//tool'):
                if not tool.get('superClass', '').endswith(('tool.c.compiler', 'tool.cpp.compiler')):
                    continue
                paths = [x.get('value').strip('"') for option in tool.findall('option')
                         if option.get('valueType') == 'includePath' for x in option.findall('listOptionValue')]
                assert any((project / 'ioc' / config / p / 'board_thingy91x.h').resolve().is_file()
                           for p in paths), (name, config, paths)
        for defines in ([], ['-DPMIC_ENABLE=0'], ['-DPMIC_INPUT_CURRENT_MA=0']):
            subprocess.run([*flags, '-DBOARD=THINGY91X', *defines,
                            '-I' + str(project / 'src'), *['-I' + str(p) for p in includes],
                            str(source)], check=True)
        print('PASS Thingy91X', name, flush=True)
    for name in unsupported:
        result = subprocess.run([*flags, '-DBOARD=THINGY91X', '-I' + str(examples / name / 'src'),
                                 *['-I' + str(p) for p in includes], str(source)], capture_output=True, text=True)
        assert result.returncode != 0 and any(message in result.stderr for message in
            ('#error "Thingy91X:', '#error "Thingy91X has no')), (name, result.stderr)
        print('PASS explicit external-hardware/bootloader requirement', name)
print('PASS board pin maps, optional PMIC configurations and managed include paths')
