#ifndef VP_RINGBUF_H
#define VP_RINGBUF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Fixed-size, zero-heap circular byte ring buffer for deterministic C99 I/O.
 * Distinguishes empty vs full via explicit count (all `capacity` bytes usable).
 */
typedef struct {
    uint8_t *buf;
    size_t capacity;
    size_t head;           /* Next write index */
    size_t tail;           /* Next read index */
    size_t count;          /* Current occupied byte count */
    uint32_t overflow_cnt; /* Bytes dropped due to full buffer */
} vp_ringbuf_t;

bool vp_ringbuf_init(vp_ringbuf_t *rb, uint8_t *storage, size_t capacity);
void vp_ringbuf_reset(vp_ringbuf_t *rb);
size_t vp_ringbuf_count(const vp_ringbuf_t *rb);
size_t vp_ringbuf_free(const vp_ringbuf_t *rb);
bool vp_ringbuf_is_empty(const vp_ringbuf_t *rb);
bool vp_ringbuf_is_full(const vp_ringbuf_t *rb);

/* Writes up to `len` bytes; increments overflow_cnt for any dropped bytes. */
size_t vp_ringbuf_write(vp_ringbuf_t *rb, const uint8_t *data, size_t len);
bool vp_ringbuf_push(vp_ringbuf_t *rb, uint8_t byte);

/* Reads up to `max_len` bytes without blocking. */
size_t vp_ringbuf_read(vp_ringbuf_t *rb, uint8_t *out, size_t max_len);
bool vp_ringbuf_pop(vp_ringbuf_t *rb, uint8_t *out);
bool vp_ringbuf_peek_at(const vp_ringbuf_t *rb, size_t offset, uint8_t *out);

#endif /* VP_RINGBUF_H */
