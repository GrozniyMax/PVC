/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include "gpio_drv.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* LED driver types */
typedef enum
{
    LED_GREEN = 0,
    LED_YELLOW,
    LED_RED
} LedId;

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} LedHw;

/* Button driver types */
typedef enum
{
    BUTTON_EVENT_NONE = 0,
    BUTTON_EVENT_PRESSED
} ButtonEvent;

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    GpioDrvPinState raw_state;
    GpioDrvPinState stable_state;
    uint32_t last_raw_change_time;
    uint8_t pressed_reported;
} Button;

/* Garland types */
typedef struct
{
    uint8_t led_mask;
    uint32_t duration_ms;
} GarlandFrame;

typedef struct
{
    const GarlandFrame *frames;
    uint8_t frame_count;
    uint8_t current_frame;
    uint32_t last_step_time;
    uint8_t initialized;
} GarlandMode;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BUTTON_DEBOUNCE_MS 30u
#define GARLAND_MODE_COUNT 4u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* LED hardware mapping */
static const LedHw g_leds[] =
{
    [LED_GREEN]  = { GPIOD, GPIO_PIN_13 },
    [LED_YELLOW] = { GPIOD, GPIO_PIN_14 },
    [LED_RED]    = { GPIOD, GPIO_PIN_15 }
};

/* Garland modes */
static GarlandMode g_modes[GARLAND_MODE_COUNT];
static uint8_t g_current_mode = 0u;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* LED driver functions */
static void led_set(LedId led, GpioDrvPinState state);
static void led_on(LedId led);
static void led_off(LedId led);
static void led_all_off(void);
static void led_apply_mask(uint8_t mask);

/* Button driver functions */
static void button_init(Button *button, GPIO_TypeDef *port, uint16_t pin);
static ButtonEvent button_poll(Button *button, uint32_t now);

/* Garland functions */
static void garland_modes_init(uint32_t now);
static void garland_apply_current_frame(void);
static void garland_select_next_mode(uint32_t now);
static void garland_update(uint32_t now);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* =========================
 * LED driver
 * =========================
 */
static void led_set(LedId led, GpioDrvPinState state)
{
    gpio_drv_write_pin(g_leds[led].port, g_leds[led].pin, state);
}

static void led_on(LedId led)
{
    led_set(led, GPIO_DRV_PIN_SET);
}

static void led_off(LedId led)
{
    led_set(led, GPIO_DRV_PIN_RESET);
}

static void led_all_off(void)
{
    led_off(LED_GREEN);
    led_off(LED_YELLOW);
    led_off(LED_RED);
}

static void led_apply_mask(uint8_t mask)
{
    /* All three LEDs of the group are written in a single BSRR access
     * via the custom GPIO driver (they belong to the same port GPIOD) */
    uint16_t pin_mask = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    uint16_t values = 0u;
    if (mask & (1u << 0))
    {
        values |= GPIO_PIN_13;
    }
    if (mask & (1u << 1))
    {
        values |= GPIO_PIN_14;
    }
    if (mask & (1u << 2))
    {
        values |= GPIO_PIN_15;
    }
    gpio_drv_write_pins(GPIOD, pin_mask, values);
}

/* =========================
 * Button driver with debounce
 * =========================
 */
static void button_init(Button *button, GPIO_TypeDef *port, uint16_t pin)
{
    button->port = port;
    button->pin = pin;
    button->raw_state = gpio_drv_read_pin(port, pin);
    button->stable_state = button->raw_state;
    button->last_raw_change_time = HAL_GetTick();
    button->pressed_reported = 0u;
}

static ButtonEvent button_poll(Button *button, uint32_t now)
{
    GpioDrvPinState current_raw = gpio_drv_read_pin(button->port, button->pin);
    if (current_raw != button->raw_state)
    {
        button->raw_state = current_raw;
        button->last_raw_change_time = now;
    }
    if ((now - button->last_raw_change_time) >= BUTTON_DEBOUNCE_MS)
    {
        if (button->stable_state != button->raw_state)
        {
            button->stable_state = button->raw_state;
            if (button->stable_state == GPIO_DRV_PIN_SET)
            {
                if (!button->pressed_reported)
                {
                    button->pressed_reported = 1u;
                    return BUTTON_EVENT_PRESSED;
                }
            }
            else
            {
                button->pressed_reported = 0u;
            }
        }
    }
    return BUTTON_EVENT_NONE;
}

/* =========================
 * Garland application logic
 * =========================
 */
/* Mode 1: running light */
static const GarlandFrame mode1_frames[] =
{
    { 0b001, 180 },
    { 0b010, 180 },
    { 0b100, 180 }
};

/* Mode 2: pair switching */
static const GarlandFrame mode2_frames[] =
{
    { 0b011, 250 },
    { 0b110, 250 },
    { 0b101, 250 }
};

/* Mode 3: symmetric flashes */
static const GarlandFrame mode3_frames[] =
{
    { 0b111, 120 },
    { 0b000, 120 },
    { 0b111, 120 },
    { 0b000, 300 }
};

/* Mode 4: fill and release */
static const GarlandFrame mode4_frames[] =
{
    { 0b001, 100 },
    { 0b011, 100 },
    { 0b111, 200 },
    { 0b110, 100 },
    { 0b100, 100 },
    { 0b000, 200 }
};

static void garland_modes_init(uint32_t now)
{
    g_modes[0].frames = mode1_frames;
    g_modes[0].frame_count = (uint8_t)(sizeof(mode1_frames) / sizeof(mode1_frames[0]));
    g_modes[0].current_frame = 0u;
    g_modes[0].last_step_time = now;
    g_modes[0].initialized = 0u;

    g_modes[1].frames = mode2_frames;
    g_modes[1].frame_count = (uint8_t)(sizeof(mode2_frames) / sizeof(mode2_frames[0]));
    g_modes[1].current_frame = 0u;
    g_modes[1].last_step_time = now;
    g_modes[1].initialized = 0u;

    g_modes[2].frames = mode3_frames;
    g_modes[2].frame_count = (uint8_t)(sizeof(mode3_frames) / sizeof(mode3_frames[0]));
    g_modes[2].current_frame = 0u;
    g_modes[2].last_step_time = now;
    g_modes[2].initialized = 0u;

    g_modes[3].frames = mode4_frames;
    g_modes[3].frame_count = (uint8_t)(sizeof(mode4_frames) / sizeof(mode4_frames[0]));
    g_modes[3].current_frame = 0u;
    g_modes[3].last_step_time = now;
    g_modes[3].initialized = 0u;
}

static void garland_apply_current_frame(void)
{
    GarlandMode *mode = &g_modes[g_current_mode];
    uint8_t mask = mode->frames[mode->current_frame].led_mask;
    led_apply_mask(mask);
}

static void garland_select_next_mode(uint32_t now)
{
    g_current_mode++;
    if (g_current_mode >= GARLAND_MODE_COUNT)
    {
        g_current_mode = 0u;
    }
    if (!g_modes[g_current_mode].initialized)
    {
        g_modes[g_current_mode].last_step_time = now;
        g_modes[g_current_mode].initialized = 1u;
    }
    garland_apply_current_frame();
}

static void garland_update(uint32_t now)
{
    GarlandMode *mode = &g_modes[g_current_mode];
    const GarlandFrame *frame = &mode->frames[mode->current_frame];
    if (!mode->initialized)
    {
        mode->initialized = 1u;
        mode->last_step_time = now;
        led_apply_mask(frame->led_mask);
        return;
    }
    if ((now - mode->last_step_time) >= frame->duration_ms)
    {
        mode->last_step_time = now;
        mode->current_frame++;
        if (mode->current_frame >= mode->frame_count)
        {
            mode->current_frame = 0u;
        }
        led_apply_mask(mode->frames[mode->current_frame].led_mask);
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
  Button button;
  uint32_t now;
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

  /* USER CODE BEGIN 2 */
  /*
   * Re-initialization of the used pins by the custom GPIO driver
   * (demonstration of part 2 of the lab work). MX_GPIO_Init() above is
   * generated by STM32CubeIDE; the working configuration below is applied
   * only by means of gpio_drv, without HAL/LL GPIO functions.
   */
  gpio_drv_enable_clock(GPIOD);
  gpio_drv_enable_clock(GPIOC);
  {
      GpioDrvPinConfig led_cfg;
      GpioDrvPinConfig button_cfg;

      /* PD13..PD15 - LEDs, push-pull outputs, initial level "0" (off) */
      led_cfg.mode = GPIO_DRV_MODE_OUTPUT;
      led_cfg.out_type = GPIO_DRV_OUT_PUSH_PULL;
      led_cfg.pull = GPIO_DRV_PULL_NONE;
      led_cfg.speed = GPIO_DRV_SPEED_LOW;
      gpio_drv_init(GPIOD, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15,
                    &led_cfg, GPIO_DRV_PIN_RESET);

      /* PC15 - button, input without internal pull resistors */
      button_cfg.mode = GPIO_DRV_MODE_INPUT;
      button_cfg.out_type = GPIO_DRV_OUT_PUSH_PULL;
      button_cfg.pull = GPIO_DRV_PULL_NONE;
      button_cfg.speed = GPIO_DRV_SPEED_LOW;
      gpio_drv_init(GPIOC, GPIO_PIN_15, &button_cfg, GPIO_DRV_PIN_RESET);
  }
  led_all_off();
  now = HAL_GetTick();
  button_init(&button, GPIOC, GPIO_PIN_15);
  garland_modes_init(now);
  garland_apply_current_frame();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    now = HAL_GetTick();
    if (button_poll(&button, now) == BUTTON_EVENT_PRESSED)
    {
        garland_select_next_mode(now);
    }
    garland_update(now);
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
