# PPS-disciplined 1 kHz generator – STM32F103C8 "Blue Pill"

Outputs a continuous **1 kHz square wave (50 % duty)** on PA1 whose rising
edges sit on whole milliseconds of GPS time. The cycle that starts on each PPS
edge is a **10 % duty marker**, so the second boundary can be identified
(e.g. by a camera looking at an LED driven by it).

```
PPS   _|‾|_____________________________________|‾|____
OUT   _|‾|_______|‾‾‾‾‾|_____|‾‾‾‾‾|_____ ... _|‾|_____
       ^ marker   ^ 999 normal cycles, 50 %     ^ next marker
```

How it works (TIM2, all timing in hardware):
* 36 MHz timer tick, PWM on CH2, ARR/CCR preloaded every cycle by the update IRQ.
* Slave **reset mode** on TI1FP1 (PA0): the PPS edge restarts the counter, so the
  marker's rising edge is on PPS with fixed ~0.15 µs latency, ~28 ns jitter.
* CH1 input capture on the same edge gives the exact position of PPS → timer
  ticks per real second. These are spread over the 1000 cycles (±1 tick dither),
  so all edges are evenly spaced even with a crystal tens of ppm off.
* The last cycle of each second is stretched by 1 µs so PPS always lands just
  before it ends → no short glitch cycle at the second boundary.
* Once locked, the PPS reset is only enabled ±5 ms around the expected second
  (noise on PA0 can't disturb the output). PA0 has the internal pull-down on.
* No PPS / PPS lost: keeps running on the last measured rate (holdover),
  still marking every 1000th cycle.

Project is generated with STM32CubeMX (`stm32_fw/pps_strobelight.ioc`, CMake toolchain,
FW_F1 V1.8.7). Application code is in `stm32_fw/Core/Src/strobe.c`; CubeMX files only
contain hooks inside `USER CODE` blocks, so you can re-generate safely.

## Pinout

| Pin  | Function   | Notes                                               |
|------|------------|-----------------------------------------------------|
| PA0  | PPS_IN     | TIM2_CH1, internal pull-down, 3.3 V logic (PA0 is **not** 5 V tolerant) |
| PA1  | STROBE_OUT | TIM2_CH2, 1 kHz output with PPS marker cycle |
| PC13 | LED_STATUS | on-board LED: 50 ms blink per PPS when locked, solid on otherwise |
| PA11/PA12 | USB   | console as USB virtual COM port (`/dev/ttyACM0`)    |
| PA9  | USART1 TX  | console 115200 8N1 (same console, mirrored)         |
| PA10 | USART1 RX  |                                                     |
| PA13/PA14 | SWD   | ST-Link                                             |

Clock: 8 MHz HSE crystal → PLL ×9 → 72 MHz.

Typical LED driver: PA1 → 100 Ω → gate of a logic-level N-MOSFET
(e.g. AO3400 / IRLZ44N), 10 kΩ gate pull-down, LED + series resistor
between supply and drain.

## Console (USB CDC `/dev/ttyACM*`, or USART1 115200)

Plug the Blue Pill's micro-USB into the PC and open e.g. `picocom /dev/ttyACM0`.
The banner + status is printed when the terminal opens the port (DTR).

```
status            mode (LOCKED/ACQUIRING/HOLDOVER/FREE-RUN), crystal ppm, PPS slack
duty <1-99>       duty of normal cycles, %             (default 50)
marker <1-99>     duty of the cycle starting on PPS, % (default 10)
edge rise|fall    PPS edge                             (default rise)
out high|low      output active level                  (default high)
filter <0-15>     PPS input digital filter             (default 3)
log on|off        print a line on every PPS            (default on)
```


Settings are RAM-only; change compile-time defaults in `stm32_fw/Core/Inc/strobe_config.h`.
When locked, each PPS log line shows the measured ticks/s, the crystal error
and the "slack" (ticks between PPS and the end of the stretched last cycle;
should stay near 36).

## Build & flash

Needs STM32CubeCLT (arm-none-eabi-gcc, ninja, cmake).

```sh
export PATH=~/st/stm32cubeclt_1.21.0/GNU-tools-for-STM32/bin:~/st/stm32cubeclt_1.21.0/Ninja/bin:$PATH
cd stm32_fw
cmake --preset Release
cmake --build --preset Release

# flash with ST-Link
STM32_Programmer_CLI -c port=SWD -w build/Release/pps_strobelight.elf -v -rst
# or
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
        -c "program build/Release/pps_strobelight.elf verify reset exit"
```

Re-generate after changing the `.ioc`: open it in CubeMX and press *Generate Code*,
or headless: `STM32CubeMX -q script.txt` with
`config load pps_strobelight.ioc` / `project generate` / `exit`.

## Camera sync tool

[`tools/resync_pps`](tools/resync_pps) measures a rolling-shutter camera's clock
against GPS from video of the strobe (GUI and command line, C++).
