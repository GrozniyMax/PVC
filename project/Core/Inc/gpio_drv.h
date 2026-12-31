/**
  ******************************************************************************
  * @file    gpio_drv.h
  * @brief   Custom GPIO driver for STM32F4 (register-level, independent of HAL/LL).
  *
  *          Developed as a part 2 of Lab work 1 (SDK-1.1M).
  *          Depends only on the CMSIS device header (register definitions),
  *          no HAL/LL GPIO structures or functions are used.
  ******************************************************************************
  */
#ifndef GPIO_DRV_H
#define GPIO_DRV_H

#include <stdint.h>
#include "stm32f4xx.h"

/* Operating mode of a pin (field of the MODER register, 2 bits per pin) */
typedef enum
{
    GPIO_DRV_MODE_INPUT  = 0x0u, /* 00: input (floating)                       */
    GPIO_DRV_MODE_OUTPUT = 0x1u, /* 01: general purpose output                 */
    GPIO_DRV_MODE_AF     = 0x2u, /* 10: alternate function (not used here)     */
    GPIO_DRV_MODE_ANALOG = 0x3u  /* 11: analog (not used here)                 */
} GpioDrvMode;

/* Output type (field of the OTYPER register, 1 bit per pin) */
typedef enum
{
    GPIO_DRV_OUT_PUSH_PULL  = 0x0u, /* 0: push-pull (default)                  */
    GPIO_DRV_OUT_OPEN_DRAIN = 0x1u  /* 1: open-drain                           */
} GpioDrvOutType;

/* Pull-up/pull-down configuration (field of the PUPDR register, 2 bits per pin) */
typedef enum
{
    GPIO_DRV_PULL_NONE = 0x0u, /* 00: no pull                                   */
    GPIO_DRV_PULL_UP   = 0x1u, /* 01: pull-up                                   */
    GPIO_DRV_PULL_DOWN = 0x2u  /* 10: pull-down                                 */
} GpioDrvPull;

/* Output speed (field of the OSPEEDR register, 2 bits per pin) */
typedef enum
{
    GPIO_DRV_SPEED_LOW       = 0x0u,
    GPIO_DRV_SPEED_MEDIUM    = 0x1u,
    GPIO_DRV_SPEED_HIGH      = 0x2u,
    GPIO_DRV_SPEED_VERY_HIGH = 0x3u
} GpioDrvSpeed;

/* Logical state of a pin */
typedef enum
{
    GPIO_DRV_PIN_RESET = 0u, /* "0" (low level)                                */
    GPIO_DRV_PIN_SET   = 1u  /* "1" (high level)                               */
} GpioDrvPinState;

/* Full configuration of a single pin, as stored in the control registers */
typedef struct
{
    GpioDrvMode    mode;
    GpioDrvOutType out_type;
    GpioDrvPull    pull;
    GpioDrvSpeed   speed;
} GpioDrvPinConfig;

/* -- Initialization ---------------------------------------------------------*/

/* Enables the clock of a GPIO port in RCC->AHB1ENR. */
void gpio_drv_enable_clock(GPIO_TypeDef *port);

/*
 * Configures a group of pins of one port.
 * All pins of pin_mask get the same configuration; initial_state is applied
 * to every pin of the mask.
 *
 * The initial level is written to the ODR latch (via BSRR) BEFORE the mode
 * register is switched to output, so no glitches occur on the pins during
 * (re)initialization: when the pin becomes an output it immediately drives
 * the intended level.
 */
void gpio_drv_init(GPIO_TypeDef *port, uint16_t pin_mask,
                   const GpioDrvPinConfig *cfg, GpioDrvPinState initial_state);

/* Reads back the current configuration of a single pin from the registers. */
void gpio_drv_get_config(GPIO_TypeDef *port, uint16_t pin, GpioDrvPinConfig *cfg);

/* -- Reading ----------------------------------------------------------------*/

/* Reads the current level of a single pin (from the IDR register). */
GpioDrvPinState gpio_drv_read_pin(GPIO_TypeDef *port, uint16_t pin);

/* Reads the whole port input register (IDR). */
uint16_t gpio_drv_read_port(GPIO_TypeDef *port);

/*
 * Simultaneous read of several pins of one port: returns the state of the
 * pins selected by pin_mask (bits not selected by the mask are cleared).
 */
uint16_t gpio_drv_read_pins(GPIO_TypeDef *port, uint16_t pin_mask);

/* -- Writing ----------------------------------------------------------------*/

/* Writes a level to a single pin (atomic, via the BSRR register). */
void gpio_drv_write_pin(GPIO_TypeDef *port, uint16_t pin, GpioDrvPinState state);

/* Sets ("1") all pins selected by pin_mask (single BSRR write). */
void gpio_drv_set_pins(GPIO_TypeDef *port, uint16_t pin_mask);

/* Resets ("0") all pins selected by pin_mask (single BSRR write). */
void gpio_drv_reset_pins(GPIO_TypeDef *port, uint16_t pin_mask);

/*
 * Simultaneous write of several pins of one port in a single BSRR access:
 * each pin of pin_mask takes the value of the corresponding bit of values.
 */
void gpio_drv_write_pins(GPIO_TypeDef *port, uint16_t pin_mask, uint16_t values);

#endif /* GPIO_DRV_H */
