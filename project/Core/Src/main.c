/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Lab work 3, variant 2 "Compass" (SDK-1.1M).
  *
  *                   The program continuously reads the LSM9DS1
  *                   magnetometer over I2C1 and shows the magnetic field
  *                   vector on the OLED display as text (values by axes)
  *                   and as an arrow pointing to the magnetic north (or to
  *                   the pole of a magnet brought near the stand). A PC
  *                   client program exchanges binary frames with the stand
  *                   over USART6: it receives the same field data and can
  *                   set per-axis scale multipliers (0..200 %).
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <string.h>
#include "gpio_drv.h"
#include "uart_drv.h"
#include "oled.h"
#include "lsm9ds1.h"
#include "protocol.h"
#include "compass.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* LEDs of the stand used as service indicators */
typedef enum
{
    LED_GREEN = 0,
    LED_YELLOW,
    LED_RED
} LedId;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DISPLAY_PERIOD_MS   50u   /* 20 screen updates per second         */
#define TX_PERIOD_MS        100u  /* 10 DATA frames per second            */

/* Stand identification string returned in the PONG frame */
#define STAND_NAME          "SDK11M LAB3"
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static CompassModel g_compass;
static ProtocolRx g_rx;
static ProtocolFrame g_frame;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void led_init(void);
static void led_set(uint8_t led, uint8_t on);

static void send_frame(uint8_t type, const uint8_t *payload, uint8_t len);
static void send_data_frame(void);
static void handle_frame(const ProtocolFrame *frame);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* =========================
 * Service LEDs (PD13..PD15, driven by the custom GPIO driver)
 * =========================
 */
static void led_init(void)
{
    GpioDrvPinConfig cfg;

    gpio_drv_enable_clock(GPIOD);
    cfg.mode = GPIO_DRV_MODE_OUTPUT;
    cfg.out_type = GPIO_DRV_OUT_PUSH_PULL;
    cfg.pull = GPIO_DRV_PULL_NONE;
    cfg.speed = GPIO_DRV_SPEED_LOW;
    gpio_drv_init(GPIOD, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15,
                  &cfg, GPIO_DRV_PIN_RESET);
}

static void led_set(uint8_t led, uint8_t on)
{
    uint16_t pin;
    switch (led)
    {
    case LED_GREEN:
        pin = GPIO_PIN_13;
        break;
    case LED_YELLOW:
        pin = GPIO_PIN_14;
        break;
    case LED_RED:
    default:
        pin = GPIO_PIN_15;
        break;
    }
    gpio_drv_write_pins(GPIOD, pin, on ? pin : (uint16_t)0u);
}

/* =========================
 * Protocol application layer
 * =========================
 */
static void send_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t buf[PROTOCOL_FRAME_MAX];
    uint16_t total = protocol_frame(type, payload, len, buf);

    (void)uart_drv_write(buf, total);
}

/* Sends one periodic DATA frame with the current compass state. */
static void send_data_frame(void)
{
    uint8_t payload[PROTOCOL_DATA_LEN];

    payload[0] = (uint8_t)(g_compass.mg[0] & 0xFFu);
    payload[1] = (uint8_t)((g_compass.mg[0] >> 8) & 0xFFu);
    payload[2] = (uint8_t)(g_compass.mg[1] & 0xFFu);
    payload[3] = (uint8_t)((g_compass.mg[1] >> 8) & 0xFFu);
    payload[4] = (uint8_t)(g_compass.mg[2] & 0xFFu);
    payload[5] = (uint8_t)((g_compass.mg[2] >> 8) & 0xFFu);
    payload[6] = (uint8_t)(g_compass.heading_deg10 & 0xFFu);
    payload[7] = (uint8_t)((g_compass.heading_deg10 >> 8) & 0xFFu);
    payload[8] = g_compass.sensor_ok ? 0x01u : 0x00u;
    send_frame(PROTOCOL_TYPE_DATA, payload, PROTOCOL_DATA_LEN);
}

/* Executes one completely received frame from the PC client. */
static void handle_frame(const ProtocolFrame *frame)
{
    switch (frame->type)
    {
    case PROTOCOL_TYPE_PING:
        send_frame(PROTOCOL_TYPE_PONG, (const uint8_t *)STAND_NAME,
                   (uint8_t)strlen(STAND_NAME));
        break;

    case PROTOCOL_TYPE_SCALE:
        if (frame->len == 6u)
        {
            uint32_t pct[3];
            uint8_t i;
            uint8_t resp[6];

            for (i = 0u; i < 3u; i++)
            {
                pct[i] = (uint32_t)frame->payload[i * 2u] |
                         ((uint32_t)frame->payload[i * 2u + 1u] << 8);
            }
            if (compass_set_scale(&g_compass, pct[0], pct[1], pct[2]))
            {
                for (i = 0u; i < 3u; i++)
                {
                    resp[i * 2u] = (uint8_t)(pct[i] & 0xFFu);
                    resp[i * 2u + 1u] = (uint8_t)((pct[i] >> 8) & 0xFFu);
                }
                send_frame(PROTOCOL_TYPE_SCALE_OK, resp, 6u);
            }
            else
            {
                const char *err = "scale: each axis 0..200";
                send_frame(PROTOCOL_TYPE_ERR, (const uint8_t *)err,
                           (uint8_t)strlen(err));
            }
        }
        else
        {
            const char *err = "scale: payload must be 6 bytes";
            send_frame(PROTOCOL_TYPE_ERR, (const uint8_t *)err,
                       (uint8_t)strlen(err));
        }
        break;

    default:
    {
        const char *err = "unknown frame type";
        send_frame(PROTOCOL_TYPE_ERR, (const uint8_t *)err,
                   (uint8_t)strlen(err));
        break;
    }
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART6_UART_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  led_init();

  /*
   * Display: hardware reset through PCA9538 (I2C address 0xE0) and
   * initialization of the SSD1306BZ controller. Initial initialization of
   * the I2C devices is done in polling mode (recommended by the manual);
   * the whole program uses polling I2C, so bus access conflicts between
   * the display and the magnetometer are impossible.
   */
  if (!oled_init())
  {
      /* No display - light the red LED and stop */
      led_set(LED_RED, 1u);
      Error_Handler();
  }
  led_set(LED_RED, 0u);

  /* Magnetometer */
  compass_init(&g_compass);
  if (!lsm9ds1_init())
  {
      compass_set_sensor_fail(&g_compass);
      led_set(LED_YELLOW, 1u); /* the compass UI keeps running without data */
  }

  /* UART: interrupt driver with FIFO buffering, as in Lab work 2 */
  uart_drv_init(UART_MODE_INTERRUPT);
  protocol_rx_init(&g_rx);

  {
      const char *banner = "SDK-1.1M Lab3 v2 Compass ready";
      send_frame(PROTOCOL_TYPE_TEXT, (const uint8_t *)banner,
                 (uint8_t)strlen(banner));
  }

  /* First screen image */
  compass_render(&g_compass, -1, -1);
  oled_flush();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t now = HAL_GetTick();
  uint32_t last_display = now;
  uint32_t last_tx = now;
  uint8_t heartbeat = 0u;

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t byte;

    now = HAL_GetTick();

    /* 1. Frames of the client program received since the last pass */
    while (uart_drv_read_byte(&byte))
    {
        if (protocol_rx_byte(&g_rx, byte, &g_frame))
        {
            handle_frame(&g_frame);
        }
    }

    /* 2. Display update: read the magnetometer, redraw, flush (20 Hz) */
    if ((now - last_display) >= DISPLAY_PERIOD_MS)
    {
        last_display = now;

        {
            int32_t raw_x;
            int32_t raw_y;
            int32_t raw_z;

            if (lsm9ds1_read_mgauss(&raw_x, &raw_y, &raw_z))
            {
                compass_update(&g_compass, raw_x, raw_y, raw_z);
            }
            else
            {
                compass_set_sensor_fail(&g_compass);
            }
        }

        compass_render(&g_compass, -1, -1);
        oled_flush();

        /* Green LED: heartbeat of the display pipeline */
        heartbeat = (uint8_t)!heartbeat;
        led_set(LED_GREEN, heartbeat);
    }

    /* 3. Periodic DATA frame to the client program (10 Hz) */
    if ((now - last_tx) >= TX_PERIOD_MS)
    {
        last_tx = now;
        send_data_frame();
    }
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 360;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
