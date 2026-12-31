/**
  ******************************************************************************
  * @file    gpio_drv.c
  * @brief   Custom GPIO driver for STM32F4 (register-level, independent of HAL/LL).
  *
  *          Works directly with the GPIO control registers described in
  *          RM0090 ("General purpose I/O (GPIO)"): MODER, OTYPER, OSPEEDR,
  *          PUPDR, IDR, ODR, BSRR. Only the GPIO_TypeDef structure and
  *          bit-definition macros from the CMSIS device header are used.
  ******************************************************************************
  */
#include "gpio_drv.h"

/* Number of pins in one GPIO port (STM32F4: 16 pins per port) */
#define GPIO_DRV_PIN_COUNT 16u

/* Checks that the pin mask is valid: no bits outside pin 0..15 */
#define GPIO_DRV_PIN_MASK_VALID(mask) (((uint32_t)(mask) & 0xFFFF0000u) == 0u)

/* -- Internal helpers -------------------------------------------------------*/

/*
 * Returns the ordinal number of a port (GPIOA -> 0, GPIOB -> 1, ...).
 * GPIO ports on STM32F4 are placed in the address space with a fixed step
 * of 0x400 bytes, starting from GPIOA_BASE.
 */
static uint32_t gpio_drv_port_index(GPIO_TypeDef *port)
{
    return ((uint32_t)(uintptr_t)port - GPIOA_BASE) >> 10u;
}

/* Writes an initial level for all pins of pin_mask in a single BSRR access.
 * BSRR performs an atomic update of the ODR latch and does not require
 * a read-modify-write, unlike a direct ODR write. */
static void gpio_drv_apply_level(GPIO_TypeDef *port, uint16_t pin_mask,
                                 GpioDrvPinState state)
{
    if (state == GPIO_DRV_PIN_SET)
    {
        /* Upper half of BSRR resets pins, lower half sets them */
        port->BSRR = pin_mask;
    }
    else
    {
        port->BSRR = ((uint32_t)pin_mask) << 16u;
    }
}

/* -- Initialization ---------------------------------------------------------*/

void gpio_drv_enable_clock(GPIO_TypeDef *port)
{
    /* RCC->AHB1ENR: bit N enables the clock of the port with index N
     * (GPIOAEN = bit 0, GPIOBEN = bit 1, ..., GPIOKEN = bit 10). */
    uint32_t clock_bit = RCC_AHB1ENR_GPIOAEN << gpio_drv_port_index(port);
    RCC->AHB1ENR |= clock_bit;

    /* Several wait cycles after enabling the clock, so that the peripheral
     * is really clocked before the first register access. */
    (void)RCC->AHB1ENR;
}

void gpio_drv_init(GPIO_TypeDef *port, uint16_t pin_mask,
                   const GpioDrvPinConfig *cfg, GpioDrvPinState initial_state)
{
    uint32_t pin;
    uint32_t moder, pupdr, ospeedr, otyper;

    if ((port == 0) || (cfg == 0) || !GPIO_DRV_PIN_MASK_VALID(pin_mask) ||
        (pin_mask == 0u))
    {
        return;
    }

    /*
     * Step 1. Prepare the initial level BEFORE switching the pins to the
     * output mode: the ODR latch is written via BSRR, which works in any
     * pin mode. This way, at the moment MODER switches the pin to output,
     * it immediately drives the intended level - no glitches.
     */
    gpio_drv_apply_level(port, pin_mask, initial_state);

    /* Prepare new register values with read-modify-write: the 2-bit field
     * of each pin is cleared first, then the new value is placed there. */
    moder   = port->MODER;
    pupdr   = port->PUPDR;
    ospeedr = port->OSPEEDR;
    otyper  = port->OTYPER;

    for (pin = 0u; pin < GPIO_DRV_PIN_COUNT; pin++)
    {
        uint32_t bit = 1u << pin;
        if ((pin_mask & bit) == 0u)
        {
            continue;
        }

        moder = (moder & ~(0x3u << (pin * 2u))) | ((uint32_t)cfg->mode << (pin * 2u));
        pupdr = (pupdr & ~(0x3u << (pin * 2u))) | ((uint32_t)cfg->pull << (pin * 2u));
        ospeedr = (ospeedr & ~(0x3u << (pin * 2u))) | ((uint32_t)cfg->speed << (pin * 2u));

        if (cfg->out_type == GPIO_DRV_OUT_OPEN_DRAIN)
        {
            otyper |= bit;
        }
        else
        {
            otyper &= ~bit;
        }
    }

    /* Step 2. Apply the configuration. MODER is written LAST: until it is
     * updated the pins do not drive anything (or keep the old mode), and
     * the output latch already contains the correct level. */
    port->PUPDR   = pupdr;
    port->OTYPER  = otyper;
    port->OSPEEDR = ospeedr;
    port->MODER   = moder;
}

void gpio_drv_get_config(GPIO_TypeDef *port, uint16_t pin, GpioDrvPinConfig *cfg)
{
    uint32_t bit_pos;

    if ((port == 0) || (cfg == 0) ||
        !GPIO_DRV_PIN_MASK_VALID(pin) || (pin == 0u))
    {
        return;
    }

    bit_pos = 0u;
    while (((pin >> bit_pos) & 1u) == 0u)
    {
        bit_pos++;
    }

    cfg->mode     = (GpioDrvMode)((port->MODER >> (bit_pos * 2u)) & 0x3u);
    cfg->pull     = (GpioDrvPull)((port->PUPDR >> (bit_pos * 2u)) & 0x3u);
    cfg->speed    = (GpioDrvSpeed)((port->OSPEEDR >> (bit_pos * 2u)) & 0x3u);
    cfg->out_type = (GpioDrvOutType)((port->OTYPER >> bit_pos) & 0x1u);
}

/* -- Reading ----------------------------------------------------------------*/

GpioDrvPinState gpio_drv_read_pin(GPIO_TypeDef *port, uint16_t pin)
{
    if ((port == 0) || !GPIO_DRV_PIN_MASK_VALID(pin) || (pin == 0u))
    {
        return GPIO_DRV_PIN_RESET;
    }
    /* IDR reflects the real logical level present on the pin */
    return ((port->IDR & pin) != 0u) ? GPIO_DRV_PIN_SET : GPIO_DRV_PIN_RESET;
}

uint16_t gpio_drv_read_port(GPIO_TypeDef *port)
{
    if (port == 0)
    {
        return 0u;
    }
    return (uint16_t)(port->IDR & 0xFFFFu);
}

uint16_t gpio_drv_read_pins(GPIO_TypeDef *port, uint16_t pin_mask)
{
    if ((port == 0) || !GPIO_DRV_PIN_MASK_VALID(pin_mask))
    {
        return 0u;
    }
    return (uint16_t)(port->IDR & pin_mask);
}

/* -- Writing ----------------------------------------------------------------*/

void gpio_drv_write_pin(GPIO_TypeDef *port, uint16_t pin, GpioDrvPinState state)
{
    if ((port == 0) || !GPIO_DRV_PIN_MASK_VALID(pin) || (pin == 0u))
    {
        return;
    }
    /* Single atomic BSRR write: no read-modify-write of ODR,
     * other pins of the port are not affected */
    gpio_drv_apply_level(port, pin, state);
}

void gpio_drv_set_pins(GPIO_TypeDef *port, uint16_t pin_mask)
{
    if ((port == 0) || !GPIO_DRV_PIN_MASK_VALID(pin_mask) || (pin_mask == 0u))
    {
        return;
    }
    port->BSRR = pin_mask;
}

void gpio_drv_reset_pins(GPIO_TypeDef *port, uint16_t pin_mask)
{
    if ((port == 0) || !GPIO_DRV_PIN_MASK_VALID(pin_mask) || (pin_mask == 0u))
    {
        return;
    }
    port->BSRR = ((uint32_t)pin_mask) << 16u;
}

void gpio_drv_write_pins(GPIO_TypeDef *port, uint16_t pin_mask, uint16_t values)
{
    uint32_t set_mask;
    uint32_t reset_mask;

    if ((port == 0) || !GPIO_DRV_PIN_MASK_VALID(pin_mask) || (pin_mask == 0u))
    {
        return;
    }

    set_mask   = pin_mask & values;         /* pins to drive "1"  */
    reset_mask = pin_mask & (~values);      /* pins to drive "0"  */

    /* All pins of the group change state simultaneously:
     * set and reset parts are combined in one BSRR write */
    port->BSRR = (((uint32_t)reset_mask) << 16u) | set_mask;
}
