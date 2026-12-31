#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "fonts.h"
#include "i2c.h"
#include "lsm9ds1.h"
#include "oled.h"
#include "uart_link.h"
#include "usart.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define SENSOR_PERIOD_MS       100U
#define DISPLAY_PERIOD_MS       40U
#define SENSOR_RETRY_MS       1000U
#define ALIVE_PERIOD_MS        1000U
#define RX_LINE_SIZE            80U
#define PROTOCOL_VERSION          2U

/* Axis mapping from the LSM9DS1 package to the front-panel coordinates.
   X must point to the right and Y to the top of the stand. If a particular
   hardware revision is mounted differently, change only these three values. */
#define COMPASS_SWAP_XY          0
#define COMPASS_X_SIGN           1
#define COMPASS_Y_SIGN           1
#define COMPASS_Z_SIGN           1

/* Hard-iron offsets measured from a horizontal full turn of this stand,
   in hundredths of a microtesla; apply before user scale factors. */
#define COMPASS_X_OFFSET_CENTI_UT 2076L
#define COMPASS_Y_OFFSET_CENTI_UT 3586L
/* Orientation reference: front edge pointed north, measured heading 325. */
#define COMPASS_HEADING_OFFSET_DEG 35U

typedef struct
{
    int32_t x_centi_ut;
    int32_t y_centi_ut;
    int32_t z_centi_ut;
    uint16_t heading_deg;
    uint8_t valid;
} CompassSample;

static SemaphoreHandle_t app_mutex;
static unsigned frame_number;
static uint32_t frames_total;
static void DeviceTask(void *arg);
static void UartTask(void *arg);
static CompassSample current_sample;
static uint16_t scale_percent[3] = {100U, 100U, 100U};
static uint8_t sensor_ready;
static uint8_t oled_ready;
static uint32_t sample_sequence;
static uint32_t last_sample_tick;
static char rx_line[RX_LINE_SIZE];
static uint8_t rx_length;
static uint8_t previous_was_cr;

void SystemClock_Config(void);
static void ProcessUart(void);
static void ProcessCommand(const char *line);
static void SendFormatted(const char *format, ...);
static int32_t ScaleMagneticField(int16_t raw, uint16_t percent);
static uint16_t HeadingDegrees(int32_t x, int32_t y);
static void UpdateSample(void);
static void UpdateDisplay(void);
static void FormatAxis(char axis, int32_t centi_ut, char *output,
                       size_t output_size);
static void DrawCompassArrow(uint16_t heading);
static void SendStatus(const char *message_type);

int main(void)
{

    HAL_Init();
    SystemClock_Config();
    MX_I2C1_Init();
    MX_USART6_UART_Init();
    UART_Link_Init(&huart6);

    SendFormatted("BOOT,COMPASS,%u\r\n", PROTOCOL_VERSION);
    SendFormatted("BUILD,I2C_RECOVERY,PAGE_MODE_1\r\n");

    /* Release slaves left mid-transaction by a previous reset. */
    I2C1_RecoverBus();
    oled_ready = (uint8_t)(OLED_Init(&hi2c1) == HAL_OK);
    if (oled_ready == 0U)
    {
        SendFormatted("ERR,OLED,NOT_FOUND\r\n");
    }

    sensor_ready = (uint8_t)(LSM9DS1_Mag_Init(&hi2c1) == HAL_OK);
    if (sensor_ready != 0U)
    {
        SendFormatted("SENSOR,LSM9DS1,0x%02X\r\n",
                      LSM9DS1_Mag_Address());
    }
    else
    {
        SendFormatted("ERR,SENSOR,LSM9DS1_NOT_FOUND\r\n");
    }

    app_mutex = xSemaphoreCreateMutex();
    if (!app_mutex || xTaskCreate(DeviceTask, "display", 1024, NULL, 2, NULL) != pdPASS ||
        xTaskCreate(UartTask, "uart", 768, NULL, 3, NULL) != pdPASS) fatal();
    vTaskStartScheduler();
    fatal();
}

void fatal(void) { __disable_irq(); for (;;) {} }
void vApplicationMallocFailedHook(void) { fatal(); }
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) { (void)task; (void)name; fatal(); }

static void UartTask(void *arg)
{
    (void)arg;
    for (;;) {
        xSemaphoreTake(app_mutex, portMAX_DELAY);
        UART_Link_Service(); ProcessUart();
        if (UART_Link_TakeOverflow()) SendFormatted("ERR,UART,RX_OVERFLOW\r\n");
        xSemaphoreGive(app_mutex);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

static void DeviceTask(void *arg)
{
    uint32_t next_sensor = HAL_GetTick(), next_retry = HAL_GetTick() + SENSOR_RETRY_MS;
    uint32_t next_alive = HAL_GetTick() + ALIVE_PERIOD_MS;
    TickType_t wake = xTaskGetTickCount();
    (void)arg;
    for (;;) {
        uint32_t now = HAL_GetTick();
        xSemaphoreTake(app_mutex, portMAX_DELAY);
        if (sensor_ready && (int32_t)(now - next_sensor) >= 0) {
            next_sensor = now + SENSOR_PERIOD_MS; UpdateSample();
        }
        if ((!sensor_ready || !oled_ready) && (int32_t)(now - next_retry) >= 0) {
            next_retry = now + SENSOR_RETRY_MS; I2C1_RecoverBus();
            if (!sensor_ready && LSM9DS1_Mag_Init(&hi2c1) == HAL_OK) sensor_ready = 1;
            if (!oled_ready && OLED_Init(&hi2c1) == HAL_OK) oled_ready = 1;
        }
        if (oled_ready) UpdateDisplay();
        if ((int32_t)(now - next_alive) >= 0) { next_alive = now + ALIVE_PERIOD_MS; SendStatus("ALIVE"); SendFormatted("FRAME,%lu,%lu\r\n", (unsigned long)now, (unsigned long)frames_total); }
        xSemaphoreGive(app_mutex);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(DISPLAY_PERIOD_MS));
    }
}

static void ProcessUart(void)
{
    uint8_t byte;

    while (UART_Link_ReadByte(&byte) != 0)
    {
        if (byte == '\r')
        {
            rx_line[rx_length] = '\0';
            if (rx_length != 0U)
            {
                ProcessCommand(rx_line);
            }
            rx_length = 0U;
            previous_was_cr = 1U;
        }
        else if (byte == '\n')
        {
            if (previous_was_cr == 0U)
            {
                rx_line[rx_length] = '\0';
                if (rx_length != 0U)
                {
                    ProcessCommand(rx_line);
                }
                rx_length = 0U;
            }
            previous_was_cr = 0U;
        }
        else
        {
            previous_was_cr = 0U;
            if (rx_length < (RX_LINE_SIZE - 1U))
            {
                rx_line[rx_length++] = (char)byte;
            }
            else
            {
                rx_length = 0U;
                SendFormatted("ERR,PROTO,LINE_TOO_LONG\r\n");
            }
        }
    }
}

static void ProcessCommand(const char *line)
{
    unsigned int sx;
    unsigned int sy;
    unsigned int sz;
    char extra;

    if (strcmp(line, "PING") == 0)
    {
        SendFormatted("PONG,COMPASS,%u\r\n", PROTOCOL_VERSION);
        SendStatus("STATUS");
    }
    else if (strcmp(line, "GET_SCALE") == 0)
    {
        SendFormatted("SCALE,%u,%u,%u\r\n", scale_percent[0],
                      scale_percent[1], scale_percent[2]);
    }
    else if (strcmp(line, "GET_STATUS") == 0)
    {
        SendStatus("STATUS");
    }
    else if (sscanf(line, "SET_SCALE,%u,%u,%u%c", &sx, &sy, &sz,
                    &extra) == 3)
    {
        if ((sx <= 200U) && (sy <= 200U) && (sz <= 200U))
        {
            scale_percent[0] = (uint16_t)sx;
            scale_percent[1] = (uint16_t)sy;
            scale_percent[2] = (uint16_t)sz;
            SendFormatted("ACK,SCALE,%u,%u,%u\r\n", scale_percent[0],
                          scale_percent[1], scale_percent[2]);
        }
        else
        {
            SendFormatted("ERR,SCALE,RANGE_0_200\r\n");
        }
    }
    else
    {
        SendFormatted("ERR,PROTO,UNKNOWN_COMMAND\r\n");
    }
}

static void SendFormatted(const char *format, ...)
{
    char output[128];
    va_list args;
    int length;

    va_start(args, format);
    length = vsnprintf(output, sizeof(output), format, args);
    va_end(args);
    if (length > 0)
    {
        size_t bytes = ((size_t)length < sizeof(output)) ?
                       (size_t)length : sizeof(output) - 1U;
        (void)UART_Link_Write((const uint8_t *)output, bytes);
    }
}

static void SendStatus(const char *message_type)
{
    uint32_t now = HAL_GetTick();
    uint32_t age = (current_sample.valid != 0U) ?
                   (now - last_sample_tick) : 0xFFFFFFFFUL;

    SendFormatted("%s,%lu,%lu,%lu,%u,%u,%lu,%lu\r\n",
                  message_type,
                  (unsigned long)now,
                  (unsigned long)sample_sequence,
                  (unsigned long)age,
                  sensor_ready,
                  oled_ready,
                  (unsigned long)HAL_I2C_GetError(&hi2c1),
                  (unsigned long)HAL_UART_GetError(&huart6));
}

static int32_t ScaleMagneticField(int16_t raw, uint16_t percent)
{
    /* +/-4 gauss sensitivity is 0.014 uT/LSB. Result is 0.01 uT. */
    return ((int32_t)raw * (int32_t)percent * 14L) / 1000L;
}

static uint16_t HeadingDegrees(int32_t x, int32_t y)
{
    int32_t abs_y;
    int32_t ratio;
    int32_t angle;

    if ((x == 0) && (y == 0))
    {
        return 0U;
    }
    abs_y = (y < 0) ? -y : y;
    abs_y += 1;

    if (x >= 0)
    {
        ratio = ((x - abs_y) * 1000L) / (x + abs_y);
        angle = 45L - (45L * ratio) / 1000L;
    }
    else
    {
        ratio = ((x + abs_y) * 1000L) / (abs_y - x);
        angle = 135L - (45L * ratio) / 1000L;
    }
    if (y < 0)
    {
        angle = 360L - angle;
    }
    if (angle >= 360L)
    {
        angle -= 360L;
    }
    return (uint16_t)angle;
}

static void UpdateSample(void)
{
    LSM9DS1_MagRaw raw;
    HAL_StatusTypeDef status = LSM9DS1_Mag_Read(&raw);
    int16_t horizontal_x;
    int16_t horizontal_y;

    if (status != HAL_OK)
    {
        uint32_t error = HAL_I2C_GetError(&hi2c1);
        sensor_ready = 0U;
        current_sample.valid = 0U;
        SendFormatted("ERR,SENSOR,I2C_READ,%lu\r\n", (unsigned long)error);
        I2C1_RecoverBus();
        return;
    }

#if COMPASS_SWAP_XY
    horizontal_x = raw.y;
    horizontal_y = raw.x;
#else
    horizontal_x = raw.x;
    horizontal_y = raw.y;
#endif

    current_sample.x_centi_ut = ScaleMagneticField(
        (int16_t)(horizontal_x * COMPASS_X_SIGN), scale_percent[0]) -
        (COMPASS_X_OFFSET_CENTI_UT * (int32_t)scale_percent[0]) / 100L;
    current_sample.y_centi_ut = ScaleMagneticField(
        (int16_t)(horizontal_y * COMPASS_Y_SIGN), scale_percent[1]) -
        (COMPASS_Y_OFFSET_CENTI_UT * (int32_t)scale_percent[1]) / 100L;
    current_sample.z_centi_ut = ScaleMagneticField(
        (int16_t)(raw.z * COMPASS_Z_SIGN), scale_percent[2]);
    /* 0 degrees is the top edge of the stand, angles grow clockwise. */
    current_sample.heading_deg = (uint16_t)((360U - ((HeadingDegrees(current_sample.y_centi_ut,
                                                current_sample.x_centi_ut) +
                                                COMPASS_HEADING_OFFSET_DEG) % 360U)) % 360U);
    current_sample.valid = 1U;
    ++sample_sequence;
    last_sample_tick = HAL_GetTick();

    SendFormatted("MAG,%lu,%ld,%ld,%ld,%u\r\n",
                  (unsigned long)sample_sequence,
                  (long)current_sample.x_centi_ut,
                  (long)current_sample.y_centi_ut,
                  (long)current_sample.z_centi_ut,
                  current_sample.heading_deg);
}

static void FormatAxis(char axis, int32_t centi_ut, char *output,
                       size_t output_size)
{
    int32_t deci_ut = centi_ut / 10L;
    char sign = '+';

    if (deci_ut < 0)
    {
        sign = '-';
        deci_ut = -deci_ut;
    }
    if (deci_ut > 9999L)
    {
        (void)snprintf(output, output_size, "%c:  OVER", axis);
    }
    else
    {
        (void)snprintf(output, output_size, "%c:%c%3ld.%ld", axis, sign,
                       (long)(deci_ut / 10L), (long)(deci_ut % 10L));
    }
}

static void UpdateDisplay(void)
{
    char line[16];

    OLED_Fill(OLED_BLACK);
    if (current_sample.valid == 0U)
    {
        OLED_SetCursor(0U, 0U);
        (void)OLED_WriteString("LSM9DS1", Font_7x10, OLED_WHITE);
        OLED_SetCursor(0U, 12U);
        (void)OLED_WriteString("NO DATA", Font_7x10, OLED_WHITE);
    }
    else
    {
        FormatAxis('X', current_sample.x_centi_ut, line, sizeof(line));
        OLED_SetCursor(0U, 0U);
        (void)OLED_WriteString(line, Font_7x10, OLED_WHITE);
        FormatAxis('Y', current_sample.y_centi_ut, line, sizeof(line));
        OLED_SetCursor(0U, 11U);
        (void)OLED_WriteString(line, Font_7x10, OLED_WHITE);
        FormatAxis('Z', current_sample.z_centi_ut, line, sizeof(line));
        OLED_SetCursor(0U, 22U);
        (void)OLED_WriteString(line, Font_7x10, OLED_WHITE);
        (void)snprintf(line, sizeof(line), "H:%3u", current_sample.heading_deg);
        OLED_SetCursor(0U, 42U);
        (void)OLED_WriteString(line, Font_7x10, OLED_WHITE);
        DrawCompassArrow(current_sample.heading_deg);
    }

    (void)snprintf(line, sizeof(line), "F:%02u", frame_number);
    OLED_SetCursor(0U, 54U);
    (void)OLED_WriteString(line, Font_7x10, OLED_WHITE);
    frame_number = (frame_number + 1U) % 100U;

    if (OLED_Update() != HAL_OK)
    {
        uint32_t error = HAL_I2C_GetError(&hi2c1);
        oled_ready = 0U;
        SendFormatted("ERR,OLED,I2C_WRITE,%lu\r\n", (unsigned long)error);
        I2C1_RecoverBus();
    }
    else { ++frames_total; }
}

static void DrawCompassArrow(uint16_t heading)
{
    const int16_t center_x = 100, center_y = 35, radius = 24;
    const float radians = (float)heading * 0.01745329252f;
    const int16_t dx = (int16_t)lroundf(20.0f * sinf(radians));
    const int16_t dy = (int16_t)lroundf(-20.0f * cosf(radians));
    const int16_t tip_x = (int16_t)(center_x + dx);
    const int16_t tip_y = (int16_t)(center_y + dy);

    OLED_DrawCircle(center_x, center_y, radius, OLED_WHITE);
    OLED_SetCursor(97U, 0U);
    (void)OLED_WriteChar('N', Font_7x10, OLED_WHITE);
    OLED_DrawLine(center_x, center_y, tip_x, tip_y, OLED_WHITE);
    OLED_DrawLine(tip_x, tip_y,
                  (int16_t)(tip_x - dx / 3 + dy / 4),
                  (int16_t)(tip_y - dy / 3 - dx / 4), OLED_WHITE);
    OLED_DrawLine(tip_x, tip_y,
                  (int16_t)(tip_x - dx / 3 - dy / 4),
                  (int16_t)(tip_y - dy / 3 + dx / 4), OLED_WHITE);
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef oscillator = {0};
    RCC_ClkInitTypeDef clocks = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

    oscillator.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    oscillator.HSIState = RCC_HSI_ON;
    oscillator.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    oscillator.PLL.PLLState = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&oscillator) != HAL_OK)
    {
        Error_Handler();
    }

    clocks.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clocks.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    clocks.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clocks.APB1CLKDivider = RCC_HCLK_DIV1;
    clocks.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clocks, FLASH_LATENCY_0) != HAL_OK)
    {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
