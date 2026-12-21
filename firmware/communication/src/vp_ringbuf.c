#include "vp_ringbuf.h"
#include <string.h>

bool vp_ringbuf_init(vp_ringbuf_t *rb, uint8_t *storage, size_t capacity) {
    if (rb == NULL || storage == NULL || capacity == 0U) {
        return false;
    }
    rb->buf = storage;
    rb->capacity = capacity;
    rb->head = 0U;
    rb->tail = 0U;
    rb->count = 0U;
    rb->overflow_cnt = 0U;
    return true;
}

void vp_ringbuf_reset(vp_ringbuf_t *rb) {
    if (rb == NULL) {
        return;
    }
    rb->head = 0U;
    rb->tail = 0U;
    rb->count = 0U;
    rb->overflow_cnt = 0U;
}

size_t vp_ringbuf_count(const vp_ringbuf_t *rb) {
    return (rb != NULL) ? rb->count : 0U;
}

size_t vp_ringbuf_free(const vp_ringbuf_t *rb) {
    if (rb == NULL || rb->count >= rb->capacity) {
        return 0U;
    }
    return rb->capacity - rb->count;
}

bool vp_ringbuf_is_empty(const vp_ringbuf_t *rb) {
    return (rb == NULL) || (rb->count == 0U);
}

bool vp_ringbuf_is_full(const vp_ringbuf_t *rb) {
    return (rb != NULL) && (rb->capacity > 0U) && (rb->count >= rb->capacity);
}

bool vp_ringbuf_push(vp_ringbuf_t *rb, uint8_t byte) {
    if (rb == NULL || rb->buf == NULL || rb->capacity == 0U) {
        return false;
    }
    if (rb->count >= rb->capacity) {
        rb->overflow_cnt++;
        return false;
    }
    rb->buf[rb->head] = byte;
    rb->head = (rb->head + 1U) % rb->capacity;
    rb->count++;
    return true;
}

size_t vp_ringbuf_write(vp_ringbuf_t *rb, const uint8_t *data, size_t len) {
    if (rb == NULL || rb->buf == NULL || data == NULL || len == 0U) {
        return 0U;
    }
    size_t written = 0U;
    for (size_t i = 0U; i < len; ++i) {
        if (rb->count >= rb->capacity) {
            rb->overflow_cnt += (uint32_t)(len - i);
            break;
        }
        rb->buf[rb->head] = data[i];
        rb->head = (rb->head + 1U) % rb->capacity;
        rb->count++;
        written++;
    }
    return written;
}

bool vp_ringbuf_pop(vp_ringbuf_t *rb, uint8_t *out) {
    if (rb == NULL || rb->buf == NULL || out == NULL || rb->count == 0U) {
        return false;
    }
    *out = rb->buf[rb->tail];
    rb->tail = (rb->tail + 1U) % rb->capacity;
    rb->count--;
    return true;
}

size_t vp_ringbuf_read(vp_ringbuf_t *rb, uint8_t *out, size_t max_len) {
    if (rb == NULL || rb->buf == NULL || out == NULL || max_len == 0U) {
        return 0U;
    }
    size_t read_n = 0U;
    while (read_n < max_len && rb->count > 0U) {
        out[read_n] = rb->buf[rb->tail];
        rb->tail = (rb->tail + 1U) % rb->capacity;
        rb->count--;
        read_n++;
    }
    return read_n;
}

bool vp_ringbuf_peek_at(const vp_ringbuf_t *rb, size_t offset, uint8_t *out) {
    if (rb == NULL || rb->buf == NULL || out == NULL || offset >= rb->count) {
        return false;
    }
    size_t idx = (rb->tail + offset) % rb->capacity;
    *out = rb->buf[idx];
    return true;
}
