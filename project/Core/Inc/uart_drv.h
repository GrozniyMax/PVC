/**
  ******************************************************************************
  * @file    uart_drv.h
  * @brief   Custom UART driver for the debug interface USART6 of SDK-1.1M
  *          (Lab work 2). Provides TWO drivers with a common interface:
  *
  *          1. Polling driver  - works without interrupts at all (USART6
  *             interrupt is disabled in NVIC and in the peripheral). The
  *             receive function is NON-BLOCKING: it checks RXNE and returns
  *             immediately. The transmit function waits TXE with a bounded
  *             guard counter (safety timeout).
  *
  *          2. Interrupt driver - non-blocking receive/transmit with FIFO
  *           buffering (see fifo.h). Bytes are moved by the USART6 interrupt
  *           handler (HAL_UART_Receive_IT/Transmit_IT, one byte at a time),
  *           so the main program never waits for the line.
  *
  *          uart_drv_set_mode() switches between the two safely: before
  *          leaving the interrupt mode all pending operations are aborted
  *          (HAL_UART_Abort), the USART6 interrupt is disabled, queues are
  *          flushed.
  ******************************************************************************
  */
#ifndef UART_DRV_H
#define UART_DRV_H

#include <stdint.h>
#include <stdbool.h>

/* Work mode of the application */
typedef enum
{
    UART_MODE_POLLING = 0, /* driver without interrupts                    */
    UART_MODE_INTERRUPT    /* driver with interrupts and FIFO buffering    */
} UartMode;

/*
 * Initializes the driver (queues, internal state) and activates the default
 * mode. MX_USART6_UART_Init() must already have configured the peripheral.
 */
void uart_drv_init(UartMode initial_mode);

/* Returns the currently active mode. */
UartMode uart_drv_get_mode(void);

/*
 * Switches the active driver. When switching away from the interrupt mode
 * all pending interrupt-driven operations are aborted and the USART6
 * interrupt is disabled; queued data is discarded.
 */
void uart_drv_set_mode(UartMode mode);

/*
 * Reads one received byte. NON-BLOCKING in both modes:
 * returns false if no byte is available at the moment.
 */
bool uart_drv_read_byte(uint8_t *byte);

/* Transmits a buffer. Returns the number of bytes actually accepted. */
uint32_t uart_drv_write(const uint8_t *buf, uint32_t len);

/* Convenience helper: transmits a zero-terminated string. */
void uart_drv_write_str(const char *str);

/* True when the transmit path can already accept new data. */
bool uart_drv_can_write(void);

#endif /* UART_DRV_H */
