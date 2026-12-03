# NUCLEO-H753ZI CoreClockTest

Build `IOsonata_STM32H753` in Release, then build `CoreClockTest` in Release
against that archive. Flash the application and reset. The ST-LINK virtual
COM port uses USART3 on PD8 (TX) and PD9 (RX) at 1000000 baud, 8N1.

With the default oscillator configuration, the expected startup frequencies
are 400 MHz CPU and 100 MHz PCLK0. Low-power mode selects 200 MHz CPU and
performance mode restores 400 MHz. The four APBs are shared. Requests for
100, 50 and 25 MHz should each report 100 MHz in the three PCLK cycles.
The test also requests 50 MHz on PCLK0 with the console disabled, checks the
shared rate, restores the clock and enables the console before printing.

The delay test uses a 250 kHz HF timer. Its 16-bit counter wraps every
262.144 ms. A 100 ms measurement spans 25000 ticks, so the driver can account
for a pending wrap while interrupts are masked. Use the UART results at both
CPU frequencies for delay calibration.

## Hardware observations

An earlier image reported startup at 400 MHz and PCLK0 at 100 MHz. Both shared
clock checks and delay measurement failed. The HF timer request and count
after release passed. USART3 output became unreadable during the lower PCLK0
requests in each cycle and recovered on restore. The other three domains
reported 50 and 25 MHz. That image printed `Delay measurement: FAIL`, a
message from an earlier revision of the application. The exact application
and library revisions are unknown.

Both rebuilt Eclipse images passed the LF and HF request sequences in the
STM32H7 register model. The linked firmware selected 400, 200 and 400 MHz in
sequence. On all four APBs the three rate requests returned 100 MHz without
a prescaler write. The model does not measure delay duration on silicon.

The board retest of the 250 kHz timer configuration passed LF and HF clock
sharing, HF timer counting after release, CPU switching (400 to 200 to
400 MHz), and all three cycles on the four 100 MHz APBs. The USART3 output
was readable throughout. HF RC calibration reported `UNSUPPORTED or failed`.

Both failures were the 100 ms checks with the previous default delay factors.
With those factors, usDelay and msDelay took 31820 us at both clock speeds.
The following measurements passed when CoreClockTest applied the measured
loop rates. The nsDelay column is the total for 1000 calls of 100 us.

| CPU (MHz) | us loop/s | ns loop/s | usDelay (us) | msDelay (us) | nsDelay total (us) |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 400 | 114134446 | 398284913 | 99868 | 99872 | 99616 |
| 200 | 57067215 | 199432374 | 99868 | 99872 | 99812 |

The STM32H753 port now uses these two measurements in SystemCoreClockUpdate.

## Hardware confirmation of the default factors

The NUCLEO-H753ZI run with the updated defaults finished with **0 failures**.
The table gives the timings before runtime calibration for a 100000 us target.

| CPU (MHz) | usDelay (us) | msDelay (us) | 1000 x 100 us nsDelay (us) |
| ---: | ---: | ---: | ---: |
| 400 | 99868 | 99868 | 99616 |
| 200 | 99868 | 99868 | 99812 |

The largest error was 384 us (0.384%). Runtime calibration also passed at
both speeds. LF and HF clock sharing, HF timer counting after release, and
the 400 to 200 to 400 MHz CPU transition passed. All four APBs stayed at
100 MHz through three cycles. The PCLK0 selection and restoration checks
passed with readable UART output. HF RC calibration reported
`UNSUPPORTED or failed` and did not contribute to the failure count.
