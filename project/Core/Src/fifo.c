/**
  ******************************************************************************
  * @file    fifo.c
  * @brief   Byte FIFO queue implementation (see fifo.h).
  ******************************************************************************
  */
#include "fifo.h"

#include "stm32f4xx.h"

/*
 * Critical section helpers.
 *
 * The queue is shared between the main program and the USART interrupt
 * handler. "Read state - modify state" sequences are not atomic, so every
 * operation is executed with interrupts (PRIMASK) disabled. The previous
 * PRIMASK value is saved and restored, so the functions are safe to call
 * even when the interrupts are already disabled by the caller.
 */
static uint32_t fifo_irq_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void fifo_irq_unlock(uint32_t primask)
{
    if (primask == 0u)
    {
        __enable_irq();
    }
}

void fifo_init(Fifo *f)
{
    uint32_t pm = fifo_irq_lock();
    f->head = 0u;
    f->count = 0u;
    fifo_irq_unlock(pm);
}

bool fifo_put(Fifo *f, uint8_t byte)
{
    uint32_t pm = fifo_irq_lock();
    bool ok = false;

    if (f->count < FIFO_CAPACITY)
    {
        f->buf[f->head] = byte;
        f->head = (uint16_t)((f->head + 1u) % FIFO_CAPACITY);
        f->count++;
        ok = true;
    }
    /* Full queue: the byte is dropped, pointers stay consistent */

    fifo_irq_unlock(pm);
    return ok;
}

bool fifo_get(Fifo *f, uint8_t *byte)
{
    uint32_t pm = fifo_irq_lock();
    bool ok = false;

    if (f->count > 0u)
    {
        /* Oldest element sits "behind" the head pointer by count slots */
        uint16_t tail = (uint16_t)((f->head + FIFO_CAPACITY - f->count) % FIFO_CAPACITY);
        *byte = f->buf[tail];
        f->count--;
        ok = true;
    }

    fifo_irq_unlock(pm);
    return ok;
}

bool fifo_is_empty(const Fifo *f)
{
    return f->count == 0u;
}

void fifo_flush(Fifo *f)
{
    uint32_t pm = fifo_irq_lock();
    f->head = 0u;
    f->count = 0u;
    fifo_irq_unlock(pm);
}
