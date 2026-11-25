/*
 * strobe.h - PPS-disciplined 1 kHz square wave with per-second marker cycle.
 *
 * Hardware:
 *   PA0  (TIM2_CH1) PPS_IN     - PPS input, restarts TIM2 in hardware (reset mode)
 *   PA1  (TIM2_CH2) STROBE_OUT - 1 kHz output, 10 % marker cycle on each PPS
 *   PC13            LED_STATUS - blink per PPS when locked, solid in holdover
 *   PA9/PA10        USART1     - console 115200 8N1
 *   PA11/PA12       USB FS     - console as USB CDC (virtual COM port)
 *
 * HAL callbacks implemented in strobe.c:
 *   HAL_UART_RxCpltCallback, HAL_UART_ErrorCallback
 */
#ifndef STROBE_H
#define STROBE_H

#include <stdint.h>
#include <stdbool.h>

void strobe_init(void);      /* call once after MX_*_Init()   */
void strobe_poll(void);      /* call from the main loop       */
void strobe_tick_1ms(void);  /* call from SysTick_Handler     */
void strobe_tim2_irq(void);  /* call from TIM2_IRQHandler     */

/* USB CDC console hooks (called from usbd_cdc_if.c, USB IRQ context) */
void strobe_usb_rx(const uint8_t *buf, uint32_t len);
void strobe_usb_dtr(bool on);

#endif /* STROBE_H */
