/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Lab work 2, variant 2 "Garland" (SDK-1.1M).
  *
  *                   The garland from Lab work 1 is extended with UART
  *                   commands: the user can add up to four new blink
  *                   sequences with an individual switch period, select the
  *                   active sequence by its number and switch the UART
  *                   driver between polling and interrupt modes.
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
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include "gpio_drv.h"
#include "uart_drv.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* LED driver types */
typedef enum
{
    LED_GREEN = 0,
    LED_YELLOW,
    LED_RED,
    LED_NONE /* used by user sequences: no LED is lit in this frame */
} LedId;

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
    uint8_t led_mask;    /* bit0 - green, bit1 - yellow, bit2 - red        */
    uint32_t duration_ms;
} GarlandFrame;

/*
 * One blink sequence. Sequences 1..4 are built-in (static frame tables,
 * inherited from Lab work 1), sequences 5..8 are entered by the user via
 * UART: each frame lights at most one LED and all frames share the same
 * switch period.
 */
typedef struct
{
    const GarlandFrame *frames;              /* built-in table, NULL = user */
    uint8_t frame_count;
    uint32_t period_ms;                      /* user sequences only         */
    uint8_t user_leds[8];                    /* LedId per frame (user only) */
    uint8_t current_frame;
    uint32_t last_step_time;
    uint8_t initialized;
    uint8_t defined;
} GarlandSeq;

/* Command interpreter states */
typedef enum
{
    INPUT_STATE_CMD = 0,  /* reading a command line                             */
    INPUT_STATE_SEQ,      /* reading states of a new sequence ("new ...")       */
    INPUT_STATE_PERIOD    /* reading the switch period of the new sequence      */
} InputState;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BUTTON_DEBOUNCE_MS 30u

#define GARLAND_SEQ_BUILTIN 4u   /* sequences 1..4 come from Lab work 1     */
#define GARLAND_SEQ_USER    4u   /* sequences 5..8 are defined via UART     */
#define GARLAND_SEQ_COUNT   (GARLAND_SEQ_BUILTIN + GARLAND_SEQ_USER)
#define GARLAND_SEQ_FRAMES_MAX 8u

#define CMD_LINE_MAX 48u
#define PERIOD_LINE_MAX 16u

/* Period presets of the "new" command */
#define PERIOD_FAST_MS   200u
#define PERIOD_MEDIUM_MS 500u
#define PERIOD_SLOW_MS   1000u
#define PERIOD_MIN_MS    20u
#define PERIOD_MAX_MS    60000u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* All garland sequences (numbers 1..8, array index = number - 1) */
static GarlandSeq g_seqs[GARLAND_SEQ_COUNT];
static uint8_t g_current_seq = 0u;

/* Next free slot for a user sequence (index 4..7 = numbers 5..8, wraps) */
static uint8_t g_next_user_slot = GARLAND_SEQ_BUILTIN;

/* Command interpreter state */
static InputState g_input_state = INPUT_STATE_CMD;
static char g_cmd_line[CMD_LINE_MAX];
static uint8_t g_cmd_len;
static uint8_t g_new_seq[GARLAND_SEQ_FRAMES_MAX]; /* LedId of each state     */
static uint8_t g_new_seq_len;
static char g_period_line[PERIOD_LINE_MAX];
static uint8_t g_period_len;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* LED driver functions */
static void led_all_off(void);
static void led_apply_mask(uint8_t mask);

/* Button driver functions */
static void button_init(Button *button, GPIO_TypeDef *port, uint16_t pin);
static ButtonEvent button_poll(Button *button, uint32_t now);

/* Garland functions */
static void garland_seqs_init(uint32_t now);
static void garland_activate(uint8_t index, uint32_t now);
static void garland_select_next(uint32_t now);
static void garland_update(uint32_t now);

/* Command interpreter functions */
static void input_feed_byte(uint8_t byte);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* =========================
 * LED driver
 * =========================
 */
static void led_all_off(void)
{
    uint16_t values = 0u;
    gpio_drv_write_pins(GPIOD, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, values);
}

/* Applies a 3-bit mask in a single BSRR write (bit0 - green, 1 - yellow, 2 - red) */
static void led_apply_mask(uint8_t mask)
{
    uint16_t pin_mask = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    uint16_t values = 0u;
    if ((mask & (1u << 0)) != 0u)
    {
        values |= GPIO_PIN_13;
    }
    if ((mask & (1u << 1)) != 0u)
    {
        values |= GPIO_PIN_14;
    }
    if ((mask & (1u << 2)) != 0u)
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
 * Garland engine
 * =========================
 */
/* Mode 1: running light */
static const GarlandFrame seq1_frames[] =
{
    { 0b001, 180 },
    { 0b010, 180 },
    { 0b100, 180 }
};

/* Mode 2: pair switching */
static const GarlandFrame seq2_frames[] =
{
    { 0b011, 250 },
    { 0b110, 250 },
    { 0b101, 250 }
};

/* Mode 3: symmetric flashes (fast) */
static const GarlandFrame seq3_frames[] =
{
    { 0b111, 120 },
    { 0b000, 120 },
    { 0b111, 120 },
    { 0b000, 300 }
};

/* Mode 4: fill and release */
static const GarlandFrame seq4_frames[] =
{
    { 0b001, 100 },
    { 0b011, 100 },
    { 0b111, 200 },
    { 0b110, 100 },
    { 0b100, 100 },
    { 0b000, 200 }
};

/* LED mask of one frame: built-in table or a single user LED */
static uint8_t seq_frame_mask(const GarlandSeq *seq, uint8_t index)
{
    if (seq->frames != 0)
    {
        return seq->frames[index].led_mask;
    }
    /* User sequences: one LED per frame, LED_NONE means "all off" */
    return (seq->user_leds[index] <= LED_RED) ? (uint8_t)(1u << seq->user_leds[index]) : 0u;
}

static uint32_t seq_frame_duration(const GarlandSeq *seq, uint8_t index)
{
    if (seq->frames != 0)
    {
        return seq->frames[index].duration_ms;
    }
    return seq->period_ms;
}

static void garland_seqs_init(uint32_t now)
{
    static const GarlandFrame *tables[GARLAND_SEQ_BUILTIN] =
    {
        seq1_frames, seq2_frames, seq3_frames, seq4_frames
    };
    static const uint8_t counts[GARLAND_SEQ_BUILTIN] =
    {
        sizeof(seq1_frames) / sizeof(seq1_frames[0]),
        sizeof(seq2_frames) / sizeof(seq2_frames[0]),
        sizeof(seq3_frames) / sizeof(seq3_frames[0]),
        sizeof(seq4_frames) / sizeof(seq4_frames[0])
    };
    uint8_t i;

    for (i = 0u; i < GARLAND_SEQ_BUILTIN; i++)
    {
        g_seqs[i].frames = tables[i];
        g_seqs[i].frame_count = counts[i];
        g_seqs[i].period_ms = 0u;
        g_seqs[i].current_frame = 0u;
        g_seqs[i].last_step_time = now;
        g_seqs[i].initialized = 0u;
        g_seqs[i].defined = 1u;
    }
    for (; i < GARLAND_SEQ_COUNT; i++)
    {
        g_seqs[i].frames = 0;
        g_seqs[i].frame_count = 0u;
        g_seqs[i].period_ms = 0u;
        g_seqs[i].current_frame = 0u;
        g_seqs[i].last_step_time = now;
        g_seqs[i].initialized = 0u;
        g_seqs[i].defined = 0u;
    }
}

/* Makes sequence index active; the animation continues from the frame
 * where it was interrupted last time (position is kept per sequence). */
static void garland_activate(uint8_t index, uint32_t now)
{
    GarlandSeq *seq = &g_seqs[index];
    g_current_seq = index;
    if (!seq->initialized)
    {
        seq->initialized = 1u;
        seq->last_step_time = now;
    }
    led_apply_mask(seq_frame_mask(seq, seq->current_frame));
}

/* Button handler: next defined sequence (1..4 are always defined). */
static void garland_select_next(uint32_t now)
{
    uint8_t step;
    for (step = 1u; step <= GARLAND_SEQ_COUNT; step++)
    {
        uint8_t index = (uint8_t)((g_current_seq + step) % GARLAND_SEQ_COUNT);
        if (g_seqs[index].defined)
        {
            garland_activate(index, now);
            return;
        }
    }
}

static void garland_update(uint32_t now)
{
    GarlandSeq *seq = &g_seqs[g_current_seq];
    uint8_t index = seq->current_frame;

    if (!seq->initialized)
    {
        seq->initialized = 1u;
        seq->last_step_time = now;
        led_apply_mask(seq_frame_mask(seq, index));
        return;
    }
    if ((now - seq->last_step_time) >= seq_frame_duration(seq, index))
    {
        seq->last_step_time = now;
        seq->current_frame++;
        if (seq->current_frame >= seq->frame_count)
        {
            seq->current_frame = 0u;
        }
        led_apply_mask(seq_frame_mask(seq, seq->current_frame));
    }
}

/* =========================
 * Console output helpers
 * =========================
 */
/* Every message of the stand starts on a new line (task requirement) */
static void out_line(const char *str)
{
    uart_drv_write_str("\r\n");
    uart_drv_write_str(str);
}

static void out_prompt(void)
{
	uart_drv_write_str("\r\n> ");
}

static void out_uint(uint32_t value)
{
    char buf[11];
    uint8_t pos = sizeof(buf) - 1u;

    buf[pos] = '\0';
    do
    {
        buf[--pos] = (char)('0' + (value % 10u));
        value /= 10u;
    } while ((value != 0u) && (pos != 0u));
    uart_drv_write_str(&buf[pos]);
}

static char lower_char(char c)
{
    return ((c >= 'A') && (c <= 'Z')) ? (char)(c - 'A' + 'a') : c;
}

static uint8_t str_equal_ci(const char *a, const char *b)
{
    while ((*a != '\0') && (*b != '\0'))
    {
        if (lower_char(*a) != lower_char(*b))
        {
            return 0u;
        }
        a++;
        b++;
    }
    return ((*a == '\0') && (*b == '\0')) ? 1u : 0u;
}

/* =========================
 * Command interpreter
 * =========================
 */
static void cmd_clear_sequence(void)
{
    g_new_seq_len = 0u;
}

/* Transfers the interpreter to the period input step. */
static void cmd_finish_sequence_entry(void)
{
    out_line("Enter switch period: fast (200 ms) / medium (500 ms) / slow (1000 ms):");
    g_input_state = INPUT_STATE_PERIOD;
    g_period_len = 0u;
}

/* Adds one state letter (already lowercased, g/y/r/n) to the new sequence. */
static void cmd_seq_add_letter(char c)
{
    LedId led = LED_NONE;
    if (c == 'g')
    {
        led = LED_GREEN;
    }
    else if (c == 'y')
    {
        led = LED_YELLOW;
    }
    else if (c == 'r')
    {
        led = LED_RED;
    }

    g_new_seq[g_new_seq_len] = (uint8_t)led;
    g_new_seq_len++;
    if (g_new_seq_len >= GARLAND_SEQ_FRAMES_MAX)
    {
        /* 8 states entered - the input finishes without waiting for Enter */
        cmd_finish_sequence_entry();
    }
}

/*
 * Saves the entered sequence into the next free slot (numbers 5..8, the
 * oldest user sequence is redefined when all four slots are taken) and
 * reports the number back to the terminal.
 */
static void cmd_save_sequence(uint32_t period_ms)
{
    GarlandSeq *seq = &g_seqs[g_next_user_slot];
    uint8_t number = (uint8_t)(g_next_user_slot + 1u);
    uint8_t i;

    seq->frames = 0;
    seq->frame_count = g_new_seq_len;
    seq->period_ms = period_ms;
    for (i = 0u; i < g_new_seq_len; i++)
    {
        seq->user_leds[i] = g_new_seq[i];
    }
    seq->current_frame = 0u;
    seq->initialized = 0u;
    seq->defined = 1u;

    /* Redefining the active sequence - show its first frame at once */
    if (g_next_user_slot == g_current_seq)
    {
        garland_activate(g_next_user_slot, HAL_GetTick());
    }

    /* Next save goes to the following slot, 8 wraps back to 5 */
    g_next_user_slot = (uint8_t)(GARLAND_SEQ_BUILTIN +
            ((g_next_user_slot - GARLAND_SEQ_BUILTIN + 1u) % GARLAND_SEQ_USER));

    out_line("Sequence saved:");
    uart_drv_write_str("\r\n  number = ");
    out_uint(number);
    uart_drv_write_str(", period = ");
    out_uint(period_ms);
    uart_drv_write_str(" ms");
    out_line("OK");
    out_prompt();

    g_input_state = INPUT_STATE_CMD;
    cmd_clear_sequence();
}

static uint8_t cmd_parse_period(const char *s)
{
    uint32_t value = 0u;
    uint8_t digits = 0u;

    if (str_equal_ci(s, "fast"))
    {
        value = PERIOD_FAST_MS;
    }
    else if (str_equal_ci(s, "medium") || str_equal_ci(s, "mid"))
    {
        value = PERIOD_MEDIUM_MS;
    }
    else if (str_equal_ci(s, "slow"))
    {
        value = PERIOD_SLOW_MS;
    }
    else
    {
        /* Plain number of milliseconds is also accepted (20..60000) */
        while (*s != '\0')
        {
            if ((*s < '0') || (*s > '9'))
            {
                return 0u;
            }
            value = value * 10u + (uint32_t)(*s - '0');
            digits++;
            s++;
        }
        if ((digits == 0u) || (digits > 6u))
        {
            return 0u; /* empty or too long for a ms value (max 999999) */
        }
        if ((value < PERIOD_MIN_MS) || (value > PERIOD_MAX_MS))
        {
            return 0u;
        }
    }
    cmd_save_sequence(value);
    return 1u;
}

/* Executes a complete command line (terminated by Enter). */
static void cmd_process_line(void)
{
    const char *line = g_cmd_line;
    const char *p;

    /* Skip leading spaces, drop empty lines */
    while (*line == ' ')
    {
        line++;
    }
    if (*line == '\0')
    {
        return;
    }

    if (str_equal_ci(line, "?"))
    {
        out_line("Commands:");
        out_line("  new <g|y|r|n>...      add a sequence of 2-8 states (g=green, y=yellow, r=red, n=none)");
        out_line("  set <1-8>             make sequence N active");
        out_line("  set interrupts on     switch to the interrupt UART driver");
        out_line("  set interrupts off    switch to the polling UART driver");
        out_prompt();
        return;
    }

    if ((lower_char(line[0]) == 'n') && (lower_char(line[1]) == 'e') &&
        (lower_char(line[2]) == 'w') && ((line[3] == '\0') || (line[3] == ' ')))
    {
        p = line + 3;
        while (*p == ' ')
        {
            p++;
        }
        cmd_clear_sequence();
        if (*p == '\0')
        {
            /* Bare "new": states are entered on the following lines */
            out_line("Enter 2-8 states (g = green, y = yellow, r = red, n = none), Enter to finish:");
            g_input_state = INPUT_STATE_SEQ;
            return;
        }
        /* Letters on the same line: validate and feed one by one */
        {
            const char *q;
            for (q = p; *q != '\0'; q++)
            {
                char c = lower_char(*q);
                if ((c != 'g') && (c != 'y') && (c != 'r') && (c != 'n'))
                {
                    out_line("Error: states are single letters g, y, r or n. Try again.");
                    out_prompt();
                    g_input_state = INPUT_STATE_CMD;
                    return;
                }
            }
            g_input_state = INPUT_STATE_SEQ;
            for (q = p; *q != '\0'; q++)
            {
                cmd_seq_add_letter(lower_char(*q));
                if (g_input_state != INPUT_STATE_SEQ)
                {
                    return; /* 8 states entered - already waiting for period */
                }
            }
        }
        return;
    }

    if ((lower_char(line[0]) == 's') && (lower_char(line[1]) == 'e') &&
        (lower_char(line[2]) == 't') && ((line[3] == '\0') || (line[3] == ' ')))
    {
        p = line + 3;
        while (*p == ' ')
        {
            p++;
        }
        if (str_equal_ci(p, "interrupts on"))
        {
            uart_drv_set_mode(UART_MODE_INTERRUPT);
            out_line("OK: interrupt driver enabled");
            out_prompt();
            return;
        }
        if (str_equal_ci(p, "interrupts off"))
        {
            uart_drv_set_mode(UART_MODE_POLLING);
            out_line("OK: polling driver enabled (USART6 interrupt disabled)");
            out_prompt();
            return;
        }
        if ((p[0] >= '1') && (p[0] <= '8') && (p[1] == '\0'))
        {
            uint8_t index = (uint8_t)(p[0] - '1');
            if (!g_seqs[index].defined)
            {
                out_line("Error: this sequence is not defined yet");
                out_prompt();
                return;
            }
            garland_activate(index, HAL_GetTick());
            out_line("OK: sequence active");
            out_prompt();
            return;
        }
        out_line("Error: usage - set <1-8> | set interrupts on|off");
        out_prompt();
        return;
    }

    out_line("Error: unknown command. Type ? for help.");
    out_prompt();
}

/* Command line state: accumulate printable chars, execute on Enter/CR. */
static void cmd_state_byte(uint8_t byte)
{
    if ((byte == '\r') || (byte == '\n'))
    {
        if (g_cmd_len != 0u)
        {
            g_cmd_line[g_cmd_len] = '\0';
            g_cmd_len = 0u;
            cmd_process_line();
        }
        return; /* lone LF after CR (or empty line) is ignored */
    }
    if ((byte < 0x20u) || (byte > 0x7Eu))
    {
    	out_prompt();
        return;
    }
    if (g_cmd_len >= (CMD_LINE_MAX - 1u))
    {
        g_cmd_len = 0u;
        out_line("Error: command line is too long");
        out_prompt();
        return;
    }
    g_cmd_line[g_cmd_len] = (char)byte;
    g_cmd_len++;
}

static void seq_state_byte(uint8_t byte)
{
    char c = lower_char((char)byte);

    if ((byte == '\r') || (byte == '\n'))
    {
        if (g_new_seq_len >= 2u)
        {
            cmd_finish_sequence_entry();
        }
        else
        {
            out_line("Error: a sequence must have 2 to 8 states");
            out_prompt();
            g_input_state = INPUT_STATE_CMD;
            cmd_clear_sequence();
        }
        out_prompt();
        return;
    }
    if ((c == 'g') || (c == 'y') || (c == 'r') || (c == 'n'))
    {
        cmd_seq_add_letter(c);
    }
}


static void period_state_byte(uint8_t byte)
{
    if ((byte == '\r') || (byte == '\n'))
    {
        if (g_period_len == 0u)
        {
            return;
        }
        g_period_line[g_period_len] = '\0';
        g_period_len = 0u;
        if (!cmd_parse_period(g_period_line))
        {
            out_line("Error: period must be fast (200), medium (500), slow (1000) or ms value 20..60000");
        }
        out_prompt();
        return;
    }
    if ((byte < 0x20u) || (byte > 0x7Eu))
    {
        return;
    }
    if (g_period_len >= (PERIOD_LINE_MAX - 1u))
    {
        g_period_len = 0u;
        out_line("Error: period value is too long");
        out_prompt();
        return;
    }
    g_period_line[g_period_len] = (char)byte;
    g_period_len++;
}

static void input_feed_byte(uint8_t byte)
{
    switch (g_input_state)
    {
    case INPUT_STATE_SEQ:
        seq_state_byte(byte);
        break;
    case INPUT_STATE_PERIOD:
        period_state_byte(byte);
        break;
    case INPUT_STATE_CMD:
    default:
        cmd_state_byte(byte);
        break;
    }
}

static void print_banner(void)
{
    out_line("SDK-1.1M Lab 2, variant 2: Garland");
    uart_drv_write_str("\r\nUSART6, 38400 baud. Driver mode: ");
    uart_drv_write_str((uart_drv_get_mode() == UART_MODE_INTERRUPT) ? "INTERRUPTS"
                                                                    : "POLLING");
    uart_drv_write_str(" (switch: set interrupts on|off)");
    out_line("Type ? for the command list.");
    out_prompt();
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
  MX_USART6_UART_Init();

  /* USER CODE BEGIN 2 */
  /*
   * Re-initialization of the used pins by the custom GPIO driver
   * (inherited from Lab work 1 part 2): LEDs PD13..PD15 and button PC15
   * are configured through gpio_drv, without HAL/LL GPIO functions.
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
  garland_seqs_init(now);

  /* UART drivers: default mode - interrupts with FIFO buffering */
  uart_drv_init(UART_MODE_INTERRUPT);
  print_banner();
  garland_activate(0u, now);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t byte;

    now = HAL_GetTick();

    /* Process all bytes received since the last loop pass */
    while (uart_drv_read_byte(&byte))
    {
        (void)uart_drv_write(&byte, 1u); /* echo of every received symbol */
        input_feed_byte(byte);
        now = HAL_GetTick();
    }

    /* Button switches to the next defined sequence */
    if (button_poll(&button, now) == BUTTON_EVENT_PRESSED)
    {
        garland_select_next(now);
    }

    /* Animation step of the active sequence */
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
