/**
  ******************************************************************************
  * @file    fifo.h
  * @brief   Byte FIFO queue (ring buffer) used by the interrupt-driven UART
  *          driver. Developed as a part of Lab work 2 (SDK-1.1M).
  *
  *          The queue is a statically allocated array with a write pointer
  *          and a counter of stored elements (the manual, section 1.4).
  *          The read position is computed as (head - count) modulo capacity.
  *          All operations are protected with a critical section, because
  *          the queue links the main program and the interrupt handler.
  ******************************************************************************
  */
#ifndef FIFO_H
#define FIFO_H

#include <stdint.h>
#include <stdbool.h>

/* Maximum number of bytes stored in one queue (must exceed the longest
 * single message of the application, e.g. the help text) */
#define FIFO_CAPACITY 512u

typedef struct
{
    uint8_t         buf[FIFO_CAPACITY]; /* data storage                   */
    volatile uint16_t head;             /* index of the next free slot    */
    volatile uint16_t count;            /* number of bytes in the queue   */
} Fifo;

/* Empties the queue (head = 0, count = 0). */
void fifo_init(Fifo *f);

/*
 * Puts one byte into the queue.
 * Returns false if the queue is full: the byte is dropped, the internal
 * state is not modified (data loss is reported to the caller).
 */
bool fifo_put(Fifo *f, uint8_t byte);

/*
 * Extracts one byte from the queue (FIFO order).
 * Returns false if the queue is empty, *byte is not modified then.
 */
bool fifo_get(Fifo *f, uint8_t *byte);

/* Returns true if the queue holds no data. */
bool fifo_is_empty(const Fifo *f);

/* Discards all stored bytes. */
void fifo_flush(Fifo *f);

#endif /* FIFO_H */
