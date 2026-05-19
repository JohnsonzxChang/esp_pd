#include "ring_buffer.h"

void ring_buf_init(ring_buf_t *rb)
{
    rb->head = 0;
    rb->tail = 0;
}

bool ring_buf_put(ring_buf_t *rb, uint16_t val)
{
    uint32_t next = (rb->head + 1) & RING_BUF_MASK;
    if (next == rb->tail) {
        return false;  /* Full */
    }
    rb->data[rb->head] = val;
    rb->head = next;
    return true;
}

bool ring_buf_get(ring_buf_t *rb, uint16_t *val)
{
    if (rb->head == rb->tail) {
        return false;  /* Empty */
    }
    *val = rb->data[rb->tail];
    rb->tail = (rb->tail + 1) & RING_BUF_MASK;
    return true;
}

uint32_t ring_buf_count(const ring_buf_t *rb)
{
    return (rb->head - rb->tail) & RING_BUF_MASK;
}
