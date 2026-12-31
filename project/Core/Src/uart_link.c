#include "uart_link.h"

#include <string.h>

#define RX_BUFFER_SIZE 128U

static UART_HandleTypeDef *link_uart;
static volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint8_t rx_byte;
static volatile uint8_t rx_overflow;
static volatile uint8_t rx_restart_needed;

static uint16_t NextIndex(uint16_t index)
{
    ++index;
    return (index >= RX_BUFFER_SIZE) ? 0U : index;
}

static void StartReceive(void)
{
    if (link_uart != NULL)
    {
        rx_restart_needed =
            (uint8_t)(HAL_UART_Receive_IT(link_uart, (uint8_t *)&rx_byte, 1U)
                      != HAL_OK);
    }
}

void UART_Link_Init(UART_HandleTypeDef *huart)
{
    link_uart = huart;
    rx_head = 0U;
    rx_tail = 0U;
    rx_overflow = 0U;
    rx_restart_needed = 0U;
    StartReceive();
}

void UART_Link_Service(void)
{
    /* A receive restart attempted directly from an error callback may return
       HAL_BUSY on some HAL revisions. Retry safely from the main loop. */
    if ((link_uart != NULL) &&
        ((rx_restart_needed != 0U) ||
         (link_uart->RxState == HAL_UART_STATE_READY)))
    {
        StartReceive();
    }
}

int UART_Link_ReadByte(uint8_t *byte)
{
    uint32_t primask;

    if ((byte == NULL) || (rx_tail == rx_head))
    {
        return 0;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (rx_tail == rx_head)
    {
        if (primask == 0U)
        {
            __enable_irq();
        }
        return 0;
    }
    *byte = rx_buffer[rx_tail];
    rx_tail = NextIndex(rx_tail);
    if (primask == 0U)
    {
        __enable_irq();
    }
    return 1;
}

HAL_StatusTypeDef UART_Link_Write(const uint8_t *data, size_t length)
{
    if ((link_uart == NULL) || ((data == NULL) && (length != 0U)) ||
        (length > 65535U))
    {
        return HAL_ERROR;
    }
    if (length == 0U)
    {
        return HAL_OK;
    }
    return HAL_UART_Transmit(link_uart, (uint8_t *)data, (uint16_t)length, 100U);
}

HAL_StatusTypeDef UART_Link_WriteString(const char *text)
{
    return (text == NULL) ? HAL_ERROR :
        UART_Link_Write((const uint8_t *)text, strlen(text));
}

uint8_t UART_Link_TakeOverflow(void)
{
    uint8_t value = rx_overflow;
    rx_overflow = 0U;
    return value;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == link_uart)
    {
        uint16_t next = NextIndex(rx_head);
        if (next != rx_tail)
        {
            rx_buffer[rx_head] = rx_byte;
            rx_head = next;
        }
        else
        {
            rx_overflow = 1U;
        }
        StartReceive();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == link_uart)
    {
        (void)HAL_UART_AbortReceive(huart);
        rx_restart_needed = 1U;
    }
}
