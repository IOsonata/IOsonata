# LPC11Uxx clock setup

Run `python3 tests/lpc/clock/run.py` from the repository root.

The host tests compile the actual system_LPC11Uxx.c with vendor CMSIS
peripheral types and map SYSCON and flash controller memory. The PLL lock
indications are written in the mapped memory; no analog startup is simulated.

clock_test.c checks SystemCoreClockUpdate: the CPU clock is the main clock
stored by the clock setup divided by SYSAHBCLKDIV, 0 for divider 0, for every
divider. The clock source and PLL registers are not read, no register is
written, and the delay factor follows the CPU clock. SystemPeriphClockGet(0)
is the bus clock, other indices give 0. SystemPeriphClockSet returns the bus
clock in effect and changes nothing, the bus has no divider of its own.

clock_link_test.c builds the driver as C and links C and C++ callers with a
strong g_McuOsc. SystemInit is the only setup: the library object defines none
of SystemCoreClockSelect, SystemLowFreqClockSelect, SystemCoreClockSet or
SystemSetCoreClock. The test covers the IRC, crystal and external clock
descriptors with USB requested and not, the 12, 16, 19.2 and 24 MHz crystal
PLL settings (CCO 156 to 320 MHz, USB PLL equal to the system PLL), flash
timing, inputs with no 48 MHz USB setting and an unknown oscillator type.
These give the CPU clock from the IRC without USB, and the descriptor then
describes the IRC (accuracy 10000 ppm, no load capacitance). The CoreFreq cases
compare the CPU frequency with a search of every input divider and PLL setting
(the fastest not above it, the slowest when it is below all, 0 and values above
50 MHz giving the fastest) for the IRC and each crystal, with and without USB,
with the flash access time and the 48 MHz USB clock checked. An RC descriptor keeps the
application accuracy. A USB PLL that does not lock fails the crystal setup;
the IRC setup without USB follows. A system PLL that does not lock leaves the
CPU on the 12 MHz IRC with both PLLs and USB off.

The watchdog oscillator is set up when g_McuOsc.LowPwrOsc is an RC with a
nonzero frequency, to the closest nominal rate (9375 Hz to 2.3 MHz,
40 percent accuracy). The watchdog bus clock stays off. A zero frequency or a
crystal descriptor leaves the oscillator powered down.

Reference: NXP UM10462 revision 4.1, chapter 3, Tables 9, 14, 16, 20 and 22.
https://www.keil.com/dd/docs/datashts/nxp/lpc11uxx/um10462.pdf

## LPC17xx clock setup

The same runner builds the LPC17xx tests at O0/O2 with UBSan and the vendor
CMSIS peripheral declarations. The tests include system_LPC17xx.c to reach
its startup functions. A separately compiled object of the source is checked
for the symbols it must not define: SystemRamStart, owned by ResetEntry.c,
and the removed run time clock functions SystemCoreClockSelect,
SystemLowFreqClockSelect, SystemCoreClockSet, SystemSetCoreClock,
SystemConnectPLL1, GetSysClk and SystemClkFreq.

clock17_test.c checks live CPU clock readback from CLKSRCSEL, PLL0STAT and
CCLKCFG at every CPU divider before updating the CMSIS clock. It checks
every peripheral selector, the CAN divide-by-six setting and the fixed
CCLK/8 RTC interface. Requests for shared CAN clocks preserve all selector
fields. Single-device clocks select the closest divider and prefer the lower
rate on a tie.

flash17_test.c runs SystemInit with board-specified CPU rates, including
zero, a rate between two PLL settings, and requests above and below the
available range. It checks the result against every supported PLL and CPU
divider combination. It also exercises recovery on the divided IRC after
oscillator failure, restoration of the board's performance rate after low
power mode, and nested LF requests with interrupts enabled and masked.

The fixture also checks: six flash clocks during every change and the final
FLASHTIM for the CPU rate; the OSCSTAT wait with delayed ready status in both
range selections, and its bounded timeout without a clock change; bounded
PLL0 lock and connect waits; the settle time of a PLL reference above 20 MHz;
the disconnect and stop of a PLL0 left running by a bootloader before any
configuration change; the protected PLL0 feed with interrupts on and off;
USBCLKCFG written only for a MAIN PLL0 at 288, 384 or 480 MHz; and no range
change of the main oscillator while it drives the CPU.

After a PLL0 lock timeout the CPU runs from the input through its divider and
SystemCoreClock gives that rate. When PLL0 does not acknowledge a disconnect
or a stop, the CPU clock is not known and SystemCoreClock is 0.

Lock and ready status come from the fixture; feed latching, analog lock and
oscillator startup timing are not simulated and need board validation.
Reference: NXP UM10360 revision 2, chapters 3, 4 and 5.
https://www.pololu.com/file/0J431/user.manual.lpc17xx.pdf
