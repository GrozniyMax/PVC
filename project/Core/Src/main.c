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
static uint8_t g_display_ok;   /* 1 = OLED initialized and being used     */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void led_init(void);
static void led_set(uint8_t led, uint8_t on);

static void send_frame(uint8_t type, const uint8_t *payload, uint8_t len);
static void send_text(const char *text);
static void send_data_frame(void);
static void handle_frame(const ProtocolFrame *frame);

static void i2c1_bus_unstick(void);
static void i2c_bus_report(void);
static void mag_scan_report(void);
static void probe_uart1_init(void);
static void probe_uart1_puts(const char *str);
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

static void send_text(const char *text)
{
    send_frame(PROTOCOL_TYPE_TEXT, (const uint8_t *)text,
               (uint8_t)strlen(text));
}

/*
 * The second UART of the stand (USART1, PA9/PA10) is initialized here in
 * bare-metal style (38400 8-N-1, APB2 = 90 MHz, BRR = 90 MHz / 38400
 * rounded to the ST fractional format). It serves only the liveness
 * probe: some SDK-1.1M CPU module revisions route USART1, not USART6, to
 * the DBG USB cable.
 */
static void probe_uart1_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);

    USART1->BRR = 0x927Cu;  /* 90 MHz / 38400 = 2343.75: mantissa 2343, frac 12 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void probe_uart1_puts(const char *str)
{
    while (*str != '\0')
    {
        uint32_t guard = 500000u;

        while (((USART1->SR & USART_SR_TXE) == 0u) && (--guard != 0u))
        {
        }
        USART1->DR = (uint8_t)*str++;
    }
}

/*
 * Recovers a stuck I2C bus: if the previous session was interrupted in the
 * middle of a transaction, a slave can keep SDA low forever and every
 * transfer would fail with a timeout. Nine manual SCL pulses with SDA
 * released (plus a STOP condition) reset every slave state machine.
 * The pins are reconfigured to the I2C alternate function afterwards by
 * HAL_I2C_MspInit().
 */
static void i2c1_bus_unstick(void)
{
    GPIO_InitTypeDef cfg = {0};
    volatile uint32_t d;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* SCL - open drain output, manually driven */
    cfg.Pin = GPIO_PIN_8;
    cfg.Mode = GPIO_MODE_OUTPUT_OD;
    cfg.Pull = GPIO_PULLUP;
    cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &cfg);
    /* SDA - released, only pulled up */
    cfg.Pin = GPIO_PIN_9;
    cfg.Mode = GPIO_MODE_INPUT;
    cfg.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &cfg);

    for (uint8_t i = 0u; i < 9u; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
        for (d = 0; d < 500u; d++)
        {
        }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (d = 0; d < 500u; d++)
        {
        }
    }
    /* STOP: SDA low while SCL is high, then SDA high */
    cfg.Pin = GPIO_PIN_9;
    cfg.Mode = GPIO_MODE_OUTPUT_OD;
    HAL_GPIO_Init(GPIOB, &cfg);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
    for (d = 0; d < 500u; d++)
    {
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (d = 0; d < 500u; d++)
    {
    }
}

/*
 * Reports which addresses of the LSM9DS1 answer on the bus: the
 * magnetometer (0x3C/0x3E - both SA1 wiring options) and the
 * accelerometer/gyroscope part of the same chip (0x6A/0x6B), plus the
 * display and the expander for reference. Called when the magnetometer
 * was not found: "ACC=NO, MAG=NO" means the module is absent or dead,
 * "ACC=OK, MAG=NO" points at the magnetometer interface specifically.
 */
static void mag_scan_report(void)
{
    static const uint8_t addrs[6] =
    {
        0x3Cu, 0x3Eu, /* LSM9DS1 magnetometer, both SA1 options   */
        0x6Au, 0x6Bu, /* LSM9DS1 accelerometer/gyroscope          */
        0x78u,        /* SSD1306 display, reference               */
        0xE0u         /* PCA9538 expander, reference              */
    };
    static const char *const names[6] =
    {
        "MAG1", "MAG2", "ACC1", "ACC2", "OLED", "EXP"
    };
    char msg[96];
    uint8_t i;

    strcpy(msg, "LSM scan:");
    for (i = 0u; i < 6u; i++)
    {
        HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(&hi2c1, addrs[i], 2u, 50u);
        strcat(msg, " ");
        strcat(msg, names[i]);
        strcat(msg, (st == HAL_OK) ? "=OK" : "=NO");
    }
    send_text(msg);
}

/*
 * Scans the known I2C devices and reports which of them answer. Called
 * when the display initialization failed: it distinguishes a completely
 * dead bus from a single missing device. The report goes to the PC client
 * as a TEXT frame (it is also stored in the client log file).
 */
static void i2c_bus_report(void)
{
    static const uint8_t addrs[4] =
    {
        0xE0u, /* PCA9538 (display reset) */
        0x78u, /* SSD1306 display controller */
        0x3Cu, /* LSM9DS1 magnetometer, address 1 */
        0x3Eu  /* LSM9DS1 magnetometer, address 2 */
    };
    static const char *const names[4] =
    {
        "EXP", "OLED", "MAG1", "MAG2"
    };
    char msg[80];
    uint8_t i;

    strcpy(msg, "I2C scan:");
    for (i = 0u; i < 4u; i++)
    {
        HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(&hi2c1, addrs[i], 2u, 50u);
        strcat(msg, " ");
        strcat(msg, names[i]);
        strcat(msg, (st == HAL_OK) ? "=OK" : "=NO");
    }
    send_text(msg);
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

  /* USER CODE BEGIN 2 */
  /* Recover a possibly stuck I2C bus before enabling the controller */
  i2c1_bus_unstick();
  MX_I2C1_Init();

  led_init();

  /* UART first: even if the display is dead, the diagnostic report must
   * reach the PC client */
  uart_drv_init(UART_MODE_INTERRUPT);
  probe_uart1_init();

  /*
   * Display: hardware reset through PCA9538 (I2C address 0xE0) and
   * initialization of the SSD1306BZ controller. Initial initialization of
   * the I2C devices is done in polling mode (recommended by the manual);
   * the whole program uses polling I2C, so bus access conflicts between
   * the display and the magnetometer are impossible.
   */
  g_display_ok = oled_init();
  if (!g_display_ok)
  {
      /* Second attempt after a short pause: a transient bus glitch is
       * possible right after power-on */
      HAL_Delay(20);
      g_display_ok = oled_init();
  }
  if (!g_display_ok)
  {
      /* Last resort: fall back to 100 kHz. A long ribbon cable of the
       * constructor stand often has no timing margin at 400 kHz; the
       * slower bus is much more tolerant (the screen update then takes
       * about 90 ms per frame - slower, but working). */
      HAL_I2C_DeInit(&hi2c1);
      hi2c1.Init.ClockSpeed = 100000;
      if (HAL_I2C_Init(&hi2c1) == HAL_OK)
      {
          g_display_ok = oled_init();
      }
  }
  if (!g_display_ok)
  {
      /* The display did not answer: light the red LED, report the bus
       * state to the PC client and keep running without the screen (the
       * compass data and the client program stay fully functional) */
      led_set(LED_RED, 1u);
      i2c_bus_report();
      send_text("ERROR: OLED init failed - running without display");
  }
  else
  {
      led_set(LED_RED, 0u);
  }

  send_text(g_display_ok ? "OLED: init OK" : "OLED: init FAILED");

  /* Magnetometer */
  compass_init(&g_compass);
  if (!lsm9ds1_init())
  {
      compass_set_sensor_fail(&g_compass);
      led_set(LED_YELLOW, 1u); /* the compass UI keeps running without data */
      mag_scan_report();
      send_text("ERROR: LSM9DS1 not found - check the sensor module");
  }
  else
  {
      send_text("LSM9DS1: found");
  }

  /* UART: interrupt driver with FIFO buffering, as in Lab work 2 */
  protocol_rx_init(&g_rx);

  {
      const char *banner = "SDK-1.1M Lab3 v2 Compass ready";
      send_text(banner);
  }

  /* First screen image with the build version marker (top right) */
  compass_render(&g_compass, -1, -1);
  oled_draw_str(113u, 0u, "V3", White);
  if (g_display_ok)
  {
      oled_flush();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t now = HAL_GetTick();
  uint32_t last_display = now;
  uint32_t last_tx = now;
  uint32_t last_probe = now;
  uint8_t heartbeat = 0u;
  uint16_t heartbeat_div = 0u;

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
        oled_draw_str(113u, 0u, "V3", White); /* build version marker */
        if (g_display_ok)
        {
            oled_flush();
        }

        /* Green LED: heartbeat of the main loop, one full blink per
         * 500 ms so that "the firmware is running" is clearly visible */
        heartbeat_div++;
        if (heartbeat_div >= 10u)
        {
            heartbeat_div = 0u;
            heartbeat = (uint8_t)!heartbeat;
            led_set(LED_GREEN, heartbeat);
        }
    }

    /* 3. Periodic DATA frame to the client program (10 Hz) */
    if ((now - last_tx) >= TX_PERIOD_MS)
    {
        last_tx = now;
        send_data_frame();
    }

    /* 4. Liveness probe, once per 2 s: the same line goes out through
     * BOTH UARTs of the stand (USART6 PC6/PC7 through the normal driver
     * and USART1 PA9/PA10 by direct register access). Different board
     * revisions route a different UART to the DBG USB cable - this probe
     * shows in a plain terminal which one it is. */
    if ((now - last_probe) >= 2000u)
    {
        last_probe = now;
        uart_drv_write_str("\r\n[USART6 PC6/PC7 alive]\r\n");
        probe_uart1_puts("[USART1 PA9/PA10 alive]\r\n");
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
