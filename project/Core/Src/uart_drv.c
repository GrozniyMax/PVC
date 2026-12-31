/**
  ******************************************************************************
  * @file    uart_drv.c
  * @brief   Two custom UART drivers for USART6 (SDK-1.1M): polling and
  *          interrupt-driven with FIFO buffering. See uart_drv.h.
  ******************************************************************************
  */
#include "uart_drv.h"

#include "fifo.h"
#include "usart.h"
#include "stm32f4xx.h"

/* ---------------- Private types and variables ---------------------------- */

/* Guard counter for the polling transmit loop (bounded busy waiting) */
#define UART_POLL_TX_GUARD 1000000u

/* Interrupt-driven driver state */
static Fifo     g_rx_queue;      /* received bytes, waiting for the app     */
static Fifo     g_tx_queue;      /* bytes to send, waiting for the line     */
static volatile bool g_tx_busy;  /* true while HAL_UART_Transmit_IT runs    */

/* One-byte staging buffers for the HAL IT functions */
static uint8_t g_it_rx_byte;
static uint8_t g_it_tx_byte;

static UartMode g_mode = UART_MODE_POLLING;

/* ---------------- Critical section helpers -------------------------------- */

static uint32_t uart_irq_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void uart_irq_unlock(uint32_t primask)
{
    if (primask == 0u)
    {
        __enable_irq();
    }
}

/* ---------------- Polling driver ------------------------------------------ */

/*
 * Non-blocking receive: check RXNE (and ORE) flags, read the data register.
 * A read of SR followed by a read of DR also clears the overrun flag.
 * Note: on STM32F4 the USART registers keep the legacy names (SR/DR),
 * unlike the ISR/RDR/TDR naming of the newer STM32 families.
 */
static bool uart_poll_read_byte(uint8_t *byte)
{
    uint32_t sr = USART6->SR;
    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u)
    {
        *byte = (uint8_t)(USART6->DR & 0xFFu);
        return true;
    }
    return false;
}

/*
 * Transmit with a bounded wait on TXE for every byte. In polling mode the
 * application is the only source of data, so waiting for the transmitter
 * to become ready is acceptable; a guard counter still protects against
 * an infinite hang on a hardware fault.
 */
static uint32_t uart_poll_write(const uint8_t *buf, uint32_t len)
{
    uint32_t sent = 0u;

    while (sent < len)
    {
        uint32_t guard = UART_POLL_TX_GUARD;
        while (((USART6->SR & USART_SR_TXE) == 0u) && (guard != 0u))
        {
            guard--;
        }
        if (guard == 0u)
        {
            break; /* transmitter did not become ready - report partial send */
        }
        USART6->DR = (uint8_t)buf[sent];
        sent++;
    }
    return sent;
}

/* ---------------- Interrupt-driven driver ---------------------------------- */

/* Starts (or restarts) the background reception of one byte. */
static void uart_it_arm_rx(void)
{
    (void)HAL_UART_Receive_IT(&huart6, &g_it_rx_byte, 1u);
}

/* Pulls the next byte from the queue, if the transmitter is idle. */
static void uart_it_kick_tx(void)
{
    /* Called with interrupts disabled (critical section) or from the ISR */
    if (g_tx_busy)
    {
        return;
    }
    if (fifo_get(&g_tx_queue, &g_it_tx_byte))
    {
        g_tx_busy = true;
        if (HAL_UART_Transmit_IT(&huart6, &g_it_tx_byte, 1u) != HAL_OK)
        {
            g_tx_busy = false;
        }
    }
}

/* Starts the interrupt driver: clears queues, enables IRQ, arms reception. */
static void uart_it_start(void)
{
    fifo_flush(&g_rx_queue);
    fifo_flush(&g_tx_queue);
    g_tx_busy = false;

    HAL_NVIC_EnableIRQ(USART6_IRQn);
    uart_it_arm_rx();
}

/*
 * Stops the interrupt driver. Per the manual: before disabling interrupts
 * all pending operations must be terminated, otherwise the HAL driver would
 * stay "busy" forever. HAL_UART_Abort() stops the ongoing IT operations and
 * clears the interrupt enables in USART6->CR1/CR3, then the interrupt is
 * removed from NVIC as well.
 */
static void uart_it_stop(void)
{
    (void)HAL_UART_Abort(&huart6);
    HAL_NVIC_DisableIRQ(USART6_IRQn);
    fifo_flush(&g_rx_queue);
    fifo_flush(&g_tx_queue);
    g_tx_busy = false;
}

/* HAL callbacks (USART6 is the only UART in this application) --------------- */

/* Reception complete: store the byte and arm the next reception. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        (void)fifo_put(&g_rx_queue, g_it_rx_byte); /* dropped if full */
        uart_it_arm_rx();
    }
}

/* Transmission complete: feed the next byte from the queue or go idle. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        g_tx_busy = false;
        uart_it_kick_tx();
    }
}

/*
 * Error during reception (overrun, framing, noise, parity). HAL disables
 * the reception and returns to the READY state; restart it, the corrupted
 * byte(s) are lost - this is acceptable for the debug console.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        if (huart->RxState == HAL_UART_STATE_READY)
        {
            uart_it_arm_rx();
        }
    }
}

/* ---------------- Public interface ----------------------------------------- */

void uart_drv_init(UartMode initial_mode)
{
    fifo_init(&g_rx_queue);
    fifo_init(&g_tx_queue);
    g_tx_busy = false;
    g_it_rx_byte = 0u;
    g_it_tx_byte = 0u;

    /*
     * Force the switch: g_mode is pre-set to the opposite value so that
     * uart_drv_set_mode() always performs the full entry sequence (e.g.
     * disables the USART6 interrupt in NVIC, which HAL_UART_MspInit had
     * enabled during MX_USART6_UART_Init()).
     */
    g_mode = (initial_mode == UART_MODE_POLLING) ? UART_MODE_INTERRUPT
                                                 : UART_MODE_POLLING;
    uart_drv_set_mode(initial_mode);
}

UartMode uart_drv_get_mode(void)
{
    return g_mode;
}

void uart_drv_set_mode(UartMode mode)
{
    if (mode == g_mode)
    {
        return;
    }

    if (mode == UART_MODE_POLLING)
    {
        uart_it_stop();
    }
    else /* UART_MODE_INTERRUPT */
    {
        /* Polling operations are synchronous, nothing is pending here */
        uart_it_start();
    }
    g_mode = mode;
}

bool uart_drv_read_byte(uint8_t *byte)
{
    if (g_mode == UART_MODE_POLLING)
    {
        return uart_poll_read_byte(byte);
    }
    return fifo_get(&g_rx_queue, byte);
}

uint32_t uart_drv_write(const uint8_t *buf, uint32_t len)
{
    if (g_mode == UART_MODE_POLLING)
    {
        return uart_poll_write(buf, len);
    }

    /* Interrupt mode: enqueue everything, then start transmission if idle */
    uint32_t queued = 0u;
    uint32_t pm = uart_irq_lock();
    while (queued < len)
    {
        if (!fifo_put(&g_tx_queue, buf[queued]))
        {
            break; /* queue full - report partial send */
        }
        queued++;
    }
    uart_it_kick_tx();
    uart_irq_unlock(pm);

    return queued;
}

void uart_drv_write_str(const char *str)
{
    uint32_t len = 0u;
    while ((str[len] != '\0') && (len < 0xFFFFFFFFu))
    {
        len++;
    }
    (void)uart_drv_write((const uint8_t *)str, len);
}

bool uart_drv_can_write(void)
{
    if (g_mode == UART_MODE_POLLING)
    {
        return true; /* polling write is synchronous */
    }
    return (g_tx_queue.count < FIFO_CAPACITY);
}
