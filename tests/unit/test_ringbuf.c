#include "vp_test.h"
#include "vp_ringbuf.h"
#include <stdint.h>
#include <string.h>

static void test_ringbuf_empty_full_overflow_wrap(void) {
    uint8_t storage[8];
    vp_ringbuf_t rb;
    VP_ASSERT_TRUE(vp_ringbuf_init(&rb, storage, sizeof(storage)));
    VP_ASSERT_TRUE(vp_ringbuf_is_empty(&rb));
    VP_ASSERT_TRUE(!vp_ringbuf_is_full(&rb));
    VP_ASSERT_EQ_INT(8, (int)vp_ringbuf_free(&rb));

    uint8_t b = 0U;
    VP_ASSERT_TRUE(!vp_ringbuf_pop(&rb, &b));

    const uint8_t chunk1[6] = {1, 2, 3, 4, 5, 6};
    VP_ASSERT_EQ_INT(6, (int)vp_ringbuf_write(&rb, chunk1, 6));
    VP_ASSERT_EQ_INT(6, (int)vp_ringbuf_count(&rb));
    VP_ASSERT_EQ_INT(2, (int)vp_ringbuf_free(&rb));

    /* Partial read */
    uint8_t out[6];
    VP_ASSERT_EQ_INT(4, (int)vp_ringbuf_read(&rb, out, 4));
    VP_ASSERT_EQ_INT(1, out[0]);
    VP_ASSERT_EQ_INT(4, out[3]);
    VP_ASSERT_EQ_INT(2, (int)vp_ringbuf_count(&rb));

    /* Wraparound write filling buffer exactly + overflow of 2 bytes */
    const uint8_t chunk2[8] = {7, 8, 9, 10, 11, 12, 13, 14};
    size_t w = vp_ringbuf_write(&rb, chunk2, 8);
    VP_ASSERT_EQ_INT(6, (int)w);
    VP_ASSERT_TRUE(vp_ringbuf_is_full(&rb));
    VP_ASSERT_EQ_INT(2, (int)rb.overflow_cnt);
    VP_ASSERT_TRUE(!vp_ringbuf_push(&rb, 99));
    VP_ASSERT_EQ_INT(3, (int)rb.overflow_cnt);

    uint8_t peek = 0U;
    VP_ASSERT_TRUE(vp_ringbuf_peek_at(&rb, 0, &peek));
    VP_ASSERT_EQ_INT(5, peek);
    VP_ASSERT_TRUE(vp_ringbuf_peek_at(&rb, 7, &peek));
    VP_ASSERT_EQ_INT(12, peek);
    VP_ASSERT_TRUE(!vp_ringbuf_peek_at(&rb, 8, &peek));

    uint8_t all[8];
    VP_ASSERT_EQ_INT(8, (int)vp_ringbuf_read(&rb, all, 8));
    for (int i = 0; i < 8; ++i) {
        VP_ASSERT_EQ_INT(5 + i, all[i]);
    }
    VP_ASSERT_TRUE(vp_ringbuf_is_empty(&rb));

    vp_ringbuf_reset(&rb);
    VP_ASSERT_EQ_INT(0, (int)rb.overflow_cnt);
}

int main(void) {
    test_ringbuf_empty_full_overflow_wrap();
    VP_TEST_SUMMARY("test_ringbuf");
}
