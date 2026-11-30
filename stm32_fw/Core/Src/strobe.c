/*
 * strobe.c - PPS-disciplined 1 kHz square wave with a per-second marker
 *            (STM32F103C8 "Blue Pill").
 *
 * Output on PA1 (TIM2_CH2):
 *
 *   PPS   _|‾|_____________________________________|‾|____
 *   OUT   _|‾|_______|‾‾‾‾‾|_____|‾‾‾‾‾|_____ ... _|‾|_____
 *          ^ marker   ^ normal cycles, 50 %        ^ next marker
 *            (10 %)     1 ms period, rising edges on whole milliseconds
 *
 * TIM2 setup (CubeMX, pps_strobelight.ioc):
 *   - 36 MHz tick (PSC=1), CH2 PWM mode 1, ARR and CCR2 preloaded
 *   - Slave mode: Reset, trigger TI1FP1 (PA0) -> the PPS edge restarts the
 *     counter in hardware, so a rising edge of the output starts exactly on
 *     PPS (fixed latency ~0.15 us, ~28 ns jitter), independent of interrupts
 *   - CH1 input capture on the same edge -> exact position of PPS within the
 *     current cycle, used to measure timer ticks per real second
 *
 * Every cycle the update interrupt preloads ARR/CCR2 for the next cycle.
 * The measured ticks/second S are spread over the 1000 cycles (Bresenham
 * dither, +-1 tick), so all 1000 rising edges are evenly spaced in real time
 * even with a crystal that is tens of ppm off. The last cycle of each second
 * is stretched by STROBE_PPS_MARGIN_TICKS so the PPS always lands just before
 * it would end; the PPS then restarts the counter -> no short glitch cycle.
 *
 * Without PPS (never seen, or lost > 1.5 s) the output keeps running from the
 * last measured S (holdover), still marking every 1000th cycle.
 */
#include "main.h"
#include "strobe.h"
#include "strobe_config.h"
#include "usbd_cdc_if.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart1;
extern USBD_HandleTypeDef hUsbDeviceFS;

#define TIM_TICK_HZ     36000000u                 /* 72 MHz / (PSC+1=2) */
#define CYCLES          STROBE_FREQ_HZ             /* cycles per second  */
#define MAX_DEV_TICKS   ((uint32_t)((uint64_t)TIM_TICK_HZ * STROBE_MAX_PPM / 1000000u))

#if (TIM_TICK_HZ / STROBE_FREQ_HZ) > 65000u
#error "STROBE_FREQ_HZ too low for a 16-bit period at 36 MHz"
#endif

/* ------------------------------------------------------------------------ */
/* Configuration (runtime)                                                  */
/* ------------------------------------------------------------------------ */
static struct {
    volatile uint32_t duty_pct;
    volatile uint32_t marker_pct;
    uint32_t filter;
    bool     pps_rising;
    bool     out_active_high;
    bool     log;
} cfg = {
    .duty_pct        = STROBE_DEFAULT_DUTY_PCT,
    .marker_pct      = STROBE_DEFAULT_MARKER_PCT,
    .filter          = STROBE_DEFAULT_INPUT_FILTER,
    .pps_rising      = STROBE_DEFAULT_PPS_RISING,
    .out_active_high = STROBE_DEFAULT_OUT_ACTIVE_HIGH,
    .log             = STROBE_DEFAULT_LOG,
};

/* ------------------------------------------------------------------------ */
/* Timer state (owned by the TIM2 ISR)                                      */
/* ------------------------------------------------------------------------ */
static volatile uint32_t ticks_per_sec = TIM_TICK_HZ;  /* S, from PPS       */
static uint32_t          cyc_idx;        /* index of the running cycle      */
static uint32_t          cur_len;        /* length (ARR+1) of running cycle */
static uint32_t          next_len;       /* length preloaded for next cycle */
static uint32_t          dither_acc;
static uint32_t          ticks_since_pps;
static volatile uint32_t seconds;        /* completed 1000-cycle seconds    */

/* PPS state */
static volatile uint32_t pps_count;
static volatile uint32_t pps_last_ms;
static volatile uint32_t pps_meas;        /* last measured ticks/s, 0=none  */
static volatile uint32_t pps_hit_idx;     /* cycle index PPS landed in      */
static volatile uint32_t pps_hit_slack;   /* ticks left in that cycle       */
static volatile uint32_t pps_rejected;
static volatile bool     pps_have_prev;
static volatile bool     pps_locked;       /* PPS edges seen recently        */
static volatile bool     pps_synced;       /* ...and last second measured OK */
static volatile bool     ev_pps;
static volatile bool     ev_pps_lost;

static volatile uint32_t led_off_ms;
static volatile bool     led_on;

/* USB CDC TX ring (filled by printf, drained from strobe_poll) */
#define USB_TX_RING   2048u
#define USB_TX_CHUNK  63u          /* < 64 B packet: never needs a ZLP */
static uint8_t           usb_tx_ring[USB_TX_RING];
static uint16_t          usb_tx_head, usb_tx_tail;
static uint8_t           usb_tx_pkt[USB_TX_CHUNK];
static volatile bool     usb_dtr;
static volatile bool     ev_banner;
static volatile bool     initialized;

/* Console RX line buffer (shared by UART and USB) */
static uint8_t           rx_byte;
static char              rx_line[64];
static volatile uint8_t  rx_len;
static volatile bool     rx_ready;

/* ------------------------------------------------------------------------ */
/* Console output                                                           */
/* ------------------------------------------------------------------------ */
static void usb_tx_put(uint8_t c)
{
    if (!usb_dtr)
        return;                                   /* nobody listening */
    uint16_t next = (uint16_t)((usb_tx_head + 1u) % USB_TX_RING);
    if (next == usb_tx_tail)
        return;                                   /* full: drop */
    usb_tx_ring[usb_tx_head] = c;
    usb_tx_head = next;
}

static void usb_tx_flush(void)
{
    if (usb_tx_head == usb_tx_tail || hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
        return;
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL || hcdc->TxState != 0u)
        return;
    uint16_t n = 0;
    while (n < USB_TX_CHUNK && usb_tx_tail != usb_tx_head) {
        usb_tx_pkt[n++] = usb_tx_ring[usb_tx_tail];
        usb_tx_tail = (uint16_t)((usb_tx_tail + 1u) % USB_TX_RING);
    }
    CDC_Transmit_FS(usb_tx_pkt, n);
}

int __io_putchar(int ch)
{
    uint8_t c = (uint8_t)ch;
    if (c == '\n') {
        uint8_t cr = '\r';
        HAL_UART_Transmit(&huart1, &cr, 1, 10);
        usb_tx_put(cr);
    }
    HAL_UART_Transmit(&huart1, &c, 1, 10);
    usb_tx_put(c);
    return ch;
}

static void led_set(bool on)
{
    /* Blue Pill LED on PC13 is active low */
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* ------------------------------------------------------------------------ */
/* Cycle planning                                                           */
/* ------------------------------------------------------------------------ */
/* Length and compare value for cycle 'idx'. Must be called for idx = 0,1,2..
 * in order (idx 0 resets the dither accumulator). */
static void plan_cycle(uint32_t idx, uint32_t *len, uint32_t *ccr)
{
    uint32_t s    = ticks_per_sec;
    uint32_t base = s / CYCLES;
    uint32_t rem  = s % CYCLES;
    uint32_t l    = base;

    if (idx == 0u)
        dither_acc = 0u;
    dither_acc += rem;
    if (dither_acc >= CYCLES) {
        dither_acc -= CYCLES;
        l++;
    }
    if (idx == CYCLES - 1u && pps_synced)
        l += STROBE_PPS_MARGIN_TICKS;

    uint32_t pct = (idx == 0u) ? cfg.marker_pct : cfg.duty_pct;
    uint32_t c   = (l * pct + 50u) / 100u;
    if (c < 1u)     c = 1u;
    if (c > l - 1u) c = l - 1u;

    *len = l;
    *ccr = c;
}

/* Preload ARR/CCR2 for the cycle after the running one. */
static void preload_next(void)
{
    uint32_t len, ccr;
    uint32_t idx = cyc_idx + 1u;
    if (idx >= CYCLES) idx = 0u;
    plan_cycle(idx, &len, &ccr);
    TIM2->ARR  = len - 1u;      /* ARPE=1 -> takes effect at next update */
    TIM2->CCR2 = ccr;           /* OC2PE=1 -> same                        */
    next_len = len;
}

/* Load ARR/CCR2 of the running cycle immediately (bypassing preload). */
static void load_now(uint32_t len, uint32_t ccr)
{
    TIM2->CR1   &= ~TIM_CR1_ARPE;
    TIM2->ARR    = len - 1u;
    TIM2->CR1   |= TIM_CR1_ARPE;
    TIM2->CCMR1 &= ~TIM_CCMR1_OC2PE;
    TIM2->CCR2   = ccr;
    TIM2->CCMR1 |= TIM_CCMR1_OC2PE;
}

/* PPS window: once synced, the hardware reset on TI1FP1 is only enabled
 * within +-STROBE_PPS_WINDOW_MS of the expected second, so noise or glitches
 * on PA0 in between cannot restart the counter. While not synced the window
 * is always open so the first PPS (any phase) is accepted. */
static void update_window(void)
{
    bool open = !pps_synced ||
                cyc_idx >= CYCLES - STROBE_PPS_WINDOW_MS ||
                cyc_idx <  STROBE_PPS_WINDOW_MS;
    uint32_t smcr = TIM2->SMCR & ~TIM_SMCR_SMS;
    if (open) smcr |= TIM_SLAVEMODE_RESET;
    TIM2->SMCR = smcr;
}

/* ------------------------------------------------------------------------ */
/* TIM2 interrupt (called from TIM2_IRQHandler instead of the HAL handler)  */
/* ------------------------------------------------------------------------ */
void strobe_tim2_irq(void)
{
    uint32_t sr = TIM2->SR;

    if (sr & TIM_SR_TIF) {
        /* ---- PPS edge: hardware has already reset the counter ---- */
        uint32_t cap = TIM2->CCR1;      /* counter value at the PPS edge */
        TIM2->SR = ~(TIM_SR_TIF | TIM_SR_UIF | TIM_SR_CC1IF | TIM_SR_CC1OF);

        if (sr & TIM_SR_UIF)             /* a cycle completed just before PPS */
            ticks_since_pps += cur_len, cur_len = next_len, cyc_idx++;

        uint32_t meas = ticks_since_pps + cap;
        pps_hit_idx   = cyc_idx;
        pps_hit_slack = (cur_len > cap) ? (cur_len - cap) : 0u;

        if (pps_have_prev) {
            uint32_t dev = (meas > TIM_TICK_HZ) ? meas - TIM_TICK_HZ : TIM_TICK_HZ - meas;
            if (dev <= MAX_DEV_TICKS) {
                ticks_per_sec = meas;
                pps_meas = meas;
                pps_synced = true;
            } else {
                pps_rejected++;
                pps_meas = 0u;
                pps_synced = false;
            }
        }
        pps_have_prev = true;
        pps_locked    = true;
        ticks_since_pps = 0u;

        /* New second: running cycle is the marker cycle 0. */
        uint32_t len, ccr;
        cyc_idx = 0u;
        plan_cycle(0u, &len, &ccr);
        load_now(len, ccr);
        cur_len = len;
        preload_next();
        update_window();                 /* closes the window when synced */

        uint32_t now = HAL_GetTick();
        pps_last_ms = now;
        pps_count++;
        ev_pps = true;
        if (pps_synced) {
            led_set(true);
            led_on = true;
            led_off_ms = now + STROBE_LED_BLINK_MS;
        }
        return;
    }

    if (sr & TIM_SR_UIF) {
        /* ---- normal cycle rollover ---- */
        TIM2->SR = ~TIM_SR_UIF;
        ticks_since_pps += cur_len;
        cur_len = next_len;
        if (++cyc_idx >= CYCLES) {       /* second boundary without PPS */
            cyc_idx = 0u;
            seconds++;
        }
        preload_next();
        update_window();
    }

    TIM2->SR = ~(sr & (TIM_SR_CC1IF | TIM_SR_CC1OF | TIM_SR_CC2IF));
}

/* ------------------------------------------------------------------------ */
/* Input / output configuration                                             */
/* ------------------------------------------------------------------------ */
static void apply_input(void)
{
    /* TI1 filter (CCMR1.IC1F) and edge (CCER.CC1P: capture + reset trigger) */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t ccmr1 = TIM2->CCMR1;
    ccmr1 &= ~TIM_CCMR1_IC1F;
    ccmr1 |= (cfg.filter & 0xFu) << TIM_CCMR1_IC1F_Pos;
    TIM2->CCMR1 = ccmr1;
    if (cfg.pps_rising) TIM2->CCER &= ~TIM_CCER_CC1P;
    else                TIM2->CCER |=  TIM_CCER_CC1P;
    __set_PRIMASK(primask);
}

static void apply_output(void)
{
    if (cfg.out_active_high) TIM2->CCER &= ~TIM_CCER_CC2P;
    else                     TIM2->CCER |=  TIM_CCER_CC2P;
}

/* ------------------------------------------------------------------------ */
/* UART / USB input                                                         */
/* ------------------------------------------------------------------------ */
static void rx_char(char c)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();                /* UART and USB IRQs share the buffer */
    if (!rx_ready) {
        if (c == '\r' || c == '\n') {
            if (rx_len > 0) {
                rx_line[rx_len] = '\0';
                rx_ready = true;
            }
        } else if (c == 0x08 || c == 0x7F) {
            if (rx_len > 0) rx_len--;
        } else if (rx_len < sizeof(rx_line) - 1u) {
            rx_line[rx_len++] = c;
        }
    }
    __set_PRIMASK(primask);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
        return;
    rx_char((char)rx_byte);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   /* recover from ORE/FE */
}

void strobe_usb_rx(const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++)
        rx_char((char)buf[i]);
}

void strobe_usb_dtr(bool on)
{
    if (on && !usb_dtr)
        ev_banner = true;          /* terminal just opened: greet it */
    usb_dtr = on;
}

/* ------------------------------------------------------------------------ */
/* 1 ms tick: PPS loss detection and LED                                    */
/* ------------------------------------------------------------------------ */
void strobe_tick_1ms(void)
{
    if (!initialized)
        return;
    uint32_t now = HAL_GetTick();

    if (pps_locked && (now - pps_last_ms) > STROBE_PPS_TIMEOUT_MS) {
        /* PPS lost -> holdover on last measured ticks/s. Runs at lower
         * priority than TIM2, so block it while changing shared state. */
        __disable_irq();
        pps_locked    = false;
        pps_synced    = false;
        pps_have_prev = false;
        update_window();
        __enable_irq();
        ev_pps_lost = true;
    }

    /* LED: 50 ms blink per PPS when synced, solid on otherwise */
    if (!pps_synced) {
        led_on = false;
        led_set(true);
    } else if (led_on) {
        if ((int32_t)(now - led_off_ms) >= 0) {
            led_on = false;
            led_set(false);
        }
    } else {
        led_set(false);
    }
}

/* ------------------------------------------------------------------------ */
/* Console                                                                  */
/* ------------------------------------------------------------------------ */
static void print_ppm(uint32_t ticks)
{
    /* hundredths of ppm: (ticks - 36e6) / 36 * 100 */
    int64_t d = (int64_t)ticks - (int64_t)TIM_TICK_HZ;
    int64_t centi = d * 100 / (int64_t)(TIM_TICK_HZ / 1000000u);
    uint64_t a = (uint64_t)(centi < 0 ? -centi : centi);
    printf("%c%lu.%02lu ppm", centi < 0 ? '-' : '+',
           (unsigned long)(a / 100u), (unsigned long)(a % 100u));
}

static void cmd_status(void)
{
    uint32_t s = ticks_per_sec;
    printf("--- PPS 1 kHz status ---\n");
    printf("Mode     : %s\n", pps_synced ? "LOCKED to PPS"
                              : pps_locked ? "ACQUIRING (PPS edges, not yet a valid second)"
                              : pps_count  ? "HOLDOVER (PPS lost)" : "FREE-RUN (no PPS yet)");
    printf("PPS      : edge=%s, filter=%lu, count=%lu, rejected=%lu\n",
           cfg.pps_rising ? "rising" : "falling", (unsigned long)cfg.filter,
           (unsigned long)pps_count, (unsigned long)pps_rejected);
    printf("Clock    : %lu ticks/s (", (unsigned long)s);
    print_ppm(s);
    printf(" crystal error)\n");
    if (pps_synced)
        printf("Last PPS : landed in cycle %lu with %lu ticks to spare (target %u)\n",
               (unsigned long)pps_hit_idx, (unsigned long)pps_hit_slack,
               (unsigned)STROBE_PPS_MARGIN_TICKS);
    printf("Output   : %u Hz, duty %lu %%, marker %lu %%, active %s\n",
           (unsigned)STROBE_FREQ_HZ, (unsigned long)cfg.duty_pct,
           (unsigned long)cfg.marker_pct, cfg.out_active_high ? "high" : "low");
    printf("Period   : %lu..%lu ticks of 27.78 ns\n",
           (unsigned long)(s / CYCLES), (unsigned long)((s + CYCLES - 1u) / CYCLES));
    printf("Log      : %s\n", cfg.log ? "on" : "off");
}

static void cmd_help(void)
{
    printf("Commands:\n"
           "  status            show configuration and PPS state\n"
           "  duty <1-99>       duty cycle of normal cycles, %%\n"
           "  marker <1-99>     duty cycle of the cycle starting on PPS, %%\n"
           "  edge rise|fall    PPS edge\n"
           "  out high|low      output active level\n"
           "  filter <0-15>     PPS input digital filter\n"
           "  log on|off        print a line on every PPS\n");
}

static bool parse_u32(const char *s, uint32_t *out)
{
    if (!s || !*s) return false;
    char *end;
    unsigned long v = strtoul(s, &end, 10);
    if (*end != '\0') return false;
    *out = (uint32_t)v;
    return true;
}

static void handle_line(char *line)
{
    char *cmd = strtok(line, " \t");
    char *arg = strtok(NULL, " \t");
    uint32_t v;

    if (!cmd) return;

    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
        cmd_help();
    } else if (!strcmp(cmd, "status") || !strcmp(cmd, "s")) {
        cmd_status();
    } else if (!strcmp(cmd, "duty")) {
        if (!parse_u32(arg, &v) || v < 1u || v > 99u) { printf("ERR 1..99\n"); return; }
        cfg.duty_pct = v; printf("OK duty=%lu %%\n", (unsigned long)v);
    } else if (!strcmp(cmd, "marker")) {
        if (!parse_u32(arg, &v) || v < 1u || v > 99u) { printf("ERR 1..99\n"); return; }
        cfg.marker_pct = v; printf("OK marker=%lu %%\n", (unsigned long)v);
    } else if (!strcmp(cmd, "edge")) {
        if (arg && !strcmp(arg, "rise"))      cfg.pps_rising = true;
        else if (arg && !strcmp(arg, "fall")) cfg.pps_rising = false;
        else { printf("ERR use rise|fall\n"); return; }
        apply_input(); printf("OK\n");
    } else if (!strcmp(cmd, "out")) {
        if (arg && !strcmp(arg, "high"))     cfg.out_active_high = true;
        else if (arg && !strcmp(arg, "low")) cfg.out_active_high = false;
        else { printf("ERR use high|low\n"); return; }
        apply_output(); printf("OK\n");
    } else if (!strcmp(cmd, "filter")) {
        if (!parse_u32(arg, &v) || v > 15u) { printf("ERR range\n"); return; }
        cfg.filter = v; apply_input(); printf("OK\n");
    } else if (!strcmp(cmd, "log")) {
        if (arg && !strcmp(arg, "on"))       cfg.log = true;
        else if (arg && !strcmp(arg, "off")) cfg.log = false;
        else { printf("ERR use on|off\n"); return; }
        printf("OK\n");
    } else {
        printf("ERR unknown command, type 'help'\n");
    }
}

static void print_banner(void)
{
    printf("\n\nPPS-disciplined %u Hz generator - STM32F103 @ %lu MHz\n",
           (unsigned)STROBE_FREQ_HZ, (unsigned long)(SystemCoreClock / 1000000u));
    printf("PPS in: PA0   output: PA1   console: USB CDC or USART1 PA9/PA10 115200\n");
    cmd_help();
    cmd_status();
}

/* ------------------------------------------------------------------------ */
/* Public API                                                               */
/* ------------------------------------------------------------------------ */
void strobe_init(void)
{
    apply_input();
    apply_output();

    /* Load cycle 0 (marker) as active and cycle 1 into the preload. URS=1:
     * only real overflows raise UIF, not UG or the PPS reset. */
    uint32_t len, ccr;
    TIM2->CR1 |= TIM_CR1_URS;
    cyc_idx = 0u;
    plan_cycle(0u, &len, &ccr);
    TIM2->ARR  = len - 1u;
    TIM2->CCR2 = ccr;
    TIM2->EGR  = TIM_EGR_UG;
    cur_len = len;
    preload_next();

    TIM2->SR    = 0u;
    TIM2->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;    /* capture + output on */
    TIM2->DIER |= TIM_DIER_UIE | TIM_DIER_TIE;
    TIM2->CR1  |= TIM_CR1_CEN;

    initialized = true;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    print_banner();
}

void strobe_poll(void)
{
    if (ev_pps) {
        ev_pps = false;
        if (cfg.log) {
            uint32_t m = pps_meas;
            printf("PPS #%lu", (unsigned long)pps_count);
            if (m) {
                printf("  %lu ticks/s ", (unsigned long)m);
                print_ppm(m);
                printf("  hit cycle %lu, slack %lu", (unsigned long)pps_hit_idx,
                       (unsigned long)pps_hit_slack);
            } else {
                printf("  (phase aligned, measuring)");
            }
            printf("\n");
        }
    }

    if (ev_pps_lost) {
        ev_pps_lost = false;
        printf("PPS lost -> holdover at %lu ticks/s\n", (unsigned long)ticks_per_sec);
    }

    if (ev_banner) {
        ev_banner = false;
        print_banner();
    }

    if (rx_ready) {
        char line[sizeof(rx_line)];
        memcpy(line, rx_line, sizeof(line));
        rx_len = 0;
        rx_ready = false;
        handle_line(line);
    }

    usb_tx_flush();
}
