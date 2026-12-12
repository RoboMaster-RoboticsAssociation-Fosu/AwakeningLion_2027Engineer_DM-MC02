/* Exercise the production FIFO with the host's non-recursive POSIX mutex. */
#include "FIFO.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>

int main(void)
{
    const uint32_t capacity = (uint32_t)UINT16_MAX + 1U;
    uint8_t *data = malloc(capacity);
    uint8_t *out = malloc(capacity);
    pthread_mutex_t lock;
    pthread_mutexattr_t attr;
    assert(data && out);
    assert(pthread_mutexattr_init(&attr) == 0);
    assert(pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ERRORCHECK) == 0);
    assert(pthread_mutex_init(&lock, &attr) == 0);
    fifo_s_t *fifo = fifo_s_create(capacity, &lock);
    assert(fifo);
    for (uint32_t i = 0; i < capacity; ++i) { data[i] = (uint8_t)i; }

    /* Neither an empty read nor an oversized request may consume unreported bytes. */
    assert(fifo_s_get(fifo) == 0 && fifo_used_count(fifo) == 0);
    assert(fifo_s_puts(fifo, data, UINT16_MAX));
    assert(fifo_s_put(fifo, 255) == 0 && fifo_is_full(fifo));
    assert(fifo_s_put(fifo, 0) == -1 && !fifo_s_puts(fifo, data, 1));
    assert(fifo_s_gets(fifo, out, capacity) == UINT16_MAX);
    assert(!memcmp(data, out, UINT16_MAX) && fifo_used_count(fifo) == 1);
    assert(fifo_s_gets(fifo, out, capacity) == 1 && out[0] == 255);
    assert(fifo_is_empty(fifo) && fifo_free_count(fifo) == capacity);

    /* Force a write and a read across the physical end of a short ring. */
    fifo_s_t small;
    uint8_t ring[257];
    assert(fifo_s_init(&small, ring, sizeof(ring), &lock) == 0);
    assert(fifo_s_puts(&small, data, 255));
    assert(fifo_s_gets(&small, out, 255) == 255 && !memcmp(out, data, 255));
    assert(fifo_s_puts(&small, data, 256));
    assert(fifo_s_pre_read(&small, 255) == 255);
    assert(fifo_s_gets(&small, out, 256) == 256 && !memcmp(out, data, 256));
    assert(fifo_s_put(&small, 43) == 0 && fifo_flush(&small) == 0);
    assert(fifo_is_empty(&small) && fifo_s_pre_read(&small, 0) == 0);
    fifo_s_destory(fifo);
    assert(pthread_mutex_destroy(&lock) == 0);
    assert(pthread_mutexattr_destroy(&attr) == 0);
    free(data);
    free(out);
    return 0;
}
