/*
 * strobe_config.h - compile-time defaults for the PPS-disciplined 1 kHz output.
 * Duty cycles, edge, polarity, filter and logging can be changed at runtime
 * over the console (USB CDC or USART1 115200 8N1).
 */
#ifndef STROBE_CONFIG_H
#define STROBE_CONFIG_H

/* Output frequency. Must divide 1 s; timer tick is 36 MHz and one period must
 * fit in 16 bits, so 550 Hz .. a few hundred kHz. */
#define STROBE_FREQ_HZ                 1000u

/* Duty cycle of normal cycles and of the marker cycle that starts on PPS, in %. */
#define STROBE_DEFAULT_DUTY_PCT        50u
#define STROBE_DEFAULT_MARKER_PCT      10u

/* The last cycle before an expected PPS is stretched by this many timer ticks
 * (27.8 ns each) so the PPS always arrives just before that cycle would end.
 * The PPS then restarts the counter, so it never leaves a short extra pulse. */
#define STROBE_PPS_MARGIN_TICKS        36u      /* 1 us */

/* Accept a PPS-to-PPS measurement only if within this many ppm of nominal. */
#define STROBE_MAX_PPM                 300u

/* Once locked, only PPS edges within +-this many ms of the expected second
 * can restart the counter (noise immunity). */
#define STROBE_PPS_WINDOW_MS           5u

/* PPS considered lost if no edge for this many ms (-> holdover). */
#define STROBE_PPS_TIMEOUT_MS          1500u

/* 1 = rising PPS edge, 0 = falling edge. */
#define STROBE_DEFAULT_PPS_RISING      1

/* 1 = output high during the "on" part of the cycle, 0 = inverted. */
#define STROBE_DEFAULT_OUT_ACTIVE_HIGH 1

/* TI1 digital input filter (IC1F, 0..15). 3 = 8 samples @ 72 MHz. */
#define STROBE_DEFAULT_INPUT_FILTER    3u

/* Print a line on every PPS. */
#define STROBE_DEFAULT_LOG             1

/* On-board LED (PC13) blink length per PPS while locked, ms. */
#define STROBE_LED_BLINK_MS            50u

#endif /* STROBE_CONFIG_H */
