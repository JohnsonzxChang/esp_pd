#pragma once

#include <stdint.h>
#include <stdbool.h>

#define RING_BUF_SIZE 4096  /* Must be power of 2 */
#define RING_BUF_MASK (RING_BUF_SIZE - 1)

typedef struct {
    volatile uint32_t head;  /* Written by producer */
    volatile uint32_t tail;  /* Written by consumer */
    uint16_t data[RING_BUF_SIZE];
} ring_buf_t;

void     ring_buf_init(ring_buf_t *rb);
bool     ring_buf_put(ring_buf_t *rb, uint16_t val);
bool     ring_buf_get(ring_buf_t *rb, uint16_t *val);
uint32_t ring_buf_count(const ring_buf_t *rb);
