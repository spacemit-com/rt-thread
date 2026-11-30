/*
 * SPDX-License-Identifier: Apache-2.0
 * Native implementations of common memory workloads used by stress-ng.
 * No upstream stress-ng source is incorporated in this file: bandwidth,
 * pattern and heap methods, including pattern methods that share upstream
 * names (checkerboard, walk-0d, walk-1d, move-inv), are independent and
 * their counters are not stress-ng bogo-ops. The optional --test=upstream
 * methods adapted from stress-ng live in memstress_upstream.c (GPL-2.0+).
 */
#include "memstress.h"

const char *ms_test_name(enum ms_test test)
{
    static const char *names[] = {"bandwidth", "pattern", "heap", "upstream"};
    return names[test];
}

const char *ms_method_name(enum ms_method method)
{
    static const char *names[] = {"read", "write", "rw", "copy", "memset",
        "all", "zero", "one", "checkerboard", "walk-0d", "walk-1d",
        "random", "move-inv",
        "all", "checkerboard", "gray", "incdec", "read64", "walk-0d",
        "walk-1d", "write64", "zero-one"};
    return names[method];
}

#if defined(MEMSTRESS_PATTERN) || defined(MEMSTRESS_HEAP)
static rt_uint32_t ms_random(rt_uint32_t *state)
{
    rt_uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static void ms_error(struct ms_stats *s, rt_size_t offset,
                     rt_uint64_t expected, rt_uint64_t actual)
{
    if (!s->errors)
    {
        s->first_offset = offset;
        s->expected = expected;
        s->actual = actual;
    }
    s->errors++;
}
#endif

/* Called at most once per 64 KiB, never once per word. Sleep periodically so
 * idle can reclaim defunct threads even with all CPUs under sustained load. */
rt_bool_t ms_checkpoint(struct ms_worker *w, struct ms_stats *s,
                        rt_tick_t *last_sleep)
{
    rt_tick_t now = rt_tick_get();
    ms_publish(w, s);
    if ((rt_tick_t)(now - *last_sleep) >= (RT_TICK_PER_SECOND / 100 + 1))
    {
        rt_thread_delay(1);
        *last_sleep = rt_tick_get();
    }
    return !ms_stopping();
}

static void ms_bandwidth(struct ms_worker *w, struct ms_stats *s)
{
    enum ms_method m = w->options->method;
    rt_tick_t last_sleep = rt_tick_get();
    rt_size_t offset;
    rt_uint64_t value = w->options->seed;

    /* Preparation is bounded and interruptible, but is excluded from traffic
     * counters. Elapsed time includes preparation and scheduler delays. */
    for (offset = 0; offset < w->size; offset += MS_CHUNK)
    {
        rt_size_t n = w->size - offset;
        if (n > MS_CHUNK) n = MS_CHUNK;
        rt_memset(w->buffer + offset, 0xa5, n);
        if (!ms_checkpoint(w, s, &last_sleep)) return;
    }
    while (!ms_stopping())
    {
        for (offset = 0; offset < w->size; offset += MS_CHUNK)
        {
            rt_size_t n = w->size - offset, i;
            volatile rt_uint64_t *p = (volatile rt_uint64_t *)(w->buffer + offset);
            if (n > MS_CHUNK) n = MS_CHUNK;
            if (m == MS_COPY)
            {
                rt_memcpy(w->buffer + w->size + offset, w->buffer + offset, n);
                /* Make copied data observable independently of libc inlining. */
                s->checksum ^= *(volatile rt_uint64_t *)(w->buffer + w->size + offset);
                s->read_bytes += n;
                s->write_bytes += n;
            }
            else if (m == MS_SET)
            {
                rt_memset(w->buffer + offset, (int)value, n);
                s->checksum ^= *p;
                s->write_bytes += n;
            }
            else
            {
                rt_uint64_t sum = 0;
                for (i = 0; i < n / sizeof(*p); i++)
                {
                    if (m == MS_READ || m == MS_RW) sum += p[i];
                    if (m == MS_WRITE || m == MS_RW) p[i] = value + i;
                }
                s->checksum ^= sum;
                if (m == MS_READ || m == MS_RW) s->read_bytes += n;
                if (m == MS_WRITE || m == MS_RW) s->write_bytes += n;
            }
            s->operations++;
            if (!ms_checkpoint(w, s, &last_sleep)) return;
        }
        s->passes++;
        value++;
    }
}

#ifdef MEMSTRESS_PATTERN
static rt_uint64_t ms_pattern_value(enum ms_method m, unsigned phase,
                                    rt_uint32_t *rng)
{
    switch (m)
    {
    case MS_ZERO: return 0;
    case MS_ONE: return ~(rt_uint64_t)0;
    case MS_CHECKER: return phase ? 0xaaaaaaaaaaaaaaaaULL : 0x5555555555555555ULL;
    case MS_WALK0: return ~((rt_uint64_t)1 << phase);
    case MS_WALK1: return (rt_uint64_t)1 << phase;
    default:
    {
        rt_uint64_t hi = ms_random(rng);
        return (hi << 32) | ms_random(rng);
    }
    }
}

/* Full-buffer fill then full-buffer verification, rather than immediate
 * write/read of each word. Moving inversion additionally verifies ~pattern. */
static rt_bool_t ms_pattern_pass(struct ms_worker *w, struct ms_stats *s,
                                 enum ms_method m, unsigned phase,
                                 rt_tick_t *last_sleep)
{
    rt_uint32_t seed = ms_random(&w->rng);
    unsigned stage, stages = m == MS_MOVE_INV ? 3 : 2;
    for (stage = 0; stage < stages; stage++)
    {
        rt_size_t offset;
        rt_uint32_t rng = seed;
        for (offset = 0; offset < w->size; offset += MS_CHUNK)
        {
            rt_size_t n = w->size - offset, i;
            volatile rt_uint64_t *p = (volatile rt_uint64_t *)(w->buffer + offset);
            if (n > MS_CHUNK) n = MS_CHUNK;
            for (i = 0; i < n / sizeof(*p); i++)
            {
                rt_uint64_t expected = ms_pattern_value(m, phase, &rng);
                if (!stage) p[i] = expected;
                else
                {
                    rt_uint64_t actual = p[i];
                    if (stage == 2) expected = ~expected;
                    if (actual != expected)
                        ms_error(s, offset + i * sizeof(*p), expected, actual);
                    if (m == MS_MOVE_INV && stage == 1) p[i] = ~expected;
                }
            }
            if (!stage || (m == MS_MOVE_INV && stage == 1)) s->write_bytes += n;
            if (stage)
            {
                s->read_bytes += n;
                s->verified_bytes += n;
            }
            s->operations++;
            if (!ms_checkpoint(w, s, last_sleep)) return RT_FALSE;
        }
    }
    s->passes++;
    return RT_TRUE;
}

static void ms_pattern(struct ms_worker *w, struct ms_stats *s)
{
    rt_tick_t last_sleep = rt_tick_get();
    while (!ms_stopping())
    {
        enum ms_method first = w->options->method, last = first, m;
        if (first == MS_ALL) { first = MS_ZERO; last = MS_MOVE_INV; }
        for (m = first; m <= last; m++)
        {
            unsigned phase, count = 1;
            if (m == MS_CHECKER) count = 2;
            if (m == MS_WALK0 || m == MS_WALK1) count = 64;
            for (phase = 0; phase < count; phase++)
                if (!ms_pattern_pass(w, s, m, phase, &last_sleep)) return;
        }
    }
}
#endif

#ifdef MEMSTRESS_HEAP
struct ms_slot
{
    rt_uint8_t *ptr;
    rt_size_t size;
    rt_uint8_t value;
};

static void ms_heap_free(struct ms_slot *slot, struct ms_stats *s, unsigned index,
                         rt_bool_t verify)
{
    if (slot->ptr)
    {
        if (verify)
        {
            rt_size_t i;
            for (i = 0; i < slot->size; i++)
            {
                rt_uint8_t actual = ((volatile rt_uint8_t *)slot->ptr)[i];
                if (actual != slot->value) ms_error(s, i, slot->value, actual);
            }
            s->read_bytes += slot->size;
            s->verified_bytes += slot->size;
        }
        /* Heap first_offset is relative to a released block; checksum also
         * records the last processed slot, not an address after free. */
        s->checksum = index;
        rt_free(slot->ptr);
        s->live -= slot->size;
        s->frees++;
        slot->ptr = RT_NULL;
    }
}

static void ms_heap(struct ms_worker *w, struct ms_stats *s)
{
    struct ms_slot slots[MS_SLOTS] = {{0}};
    rt_tick_t last_sleep = rt_tick_get();
    unsigned i;
    while (!ms_stopping())
    {
        unsigned index = ms_random(&w->rng) % MS_SLOTS;
        struct ms_slot *slot = &slots[index];
        if (slot->ptr)
            ms_heap_free(slot, s, index, RT_TRUE);
        else
        {
            /* Log-distributed 8 B..64 KiB requests exercise small slab classes
             * as well as larger allocations. The live-byte budget is strict. */
            rt_size_t size = (rt_size_t)8 << (ms_random(&w->rng) % 14);
            size = size / 2 + ms_random(&w->rng) % (size / 2 + 1);
            if (size > w->budget - s->live) size = w->budget - s->live;
            if (size)
            {
                slot->ptr = rt_malloc(size);
                if (!slot->ptr) s->failures++;
                else
                {
                    slot->size = size;
                    slot->value = (rt_uint8_t)ms_random(&w->rng);
                    rt_memset(slot->ptr, slot->value, size);
                    s->allocations++;
                    s->write_bytes += size;
                    s->live += size;
                    if (s->live > s->peak) s->peak = s->live;
                }
            }
        }
        s->operations++;
        if (!ms_checkpoint(w, s, &last_sleep)) break;
    }
    /* Stop cleanup is bounded by the slot count; do not keep validating
     * after a stop request. All remaining blocks are still released. */
    for (i = 0; i < MS_SLOTS; i++) ms_heap_free(&slots[i], s, i, RT_FALSE);
}
#endif

void ms_workload(struct ms_worker *w)
{
    struct ms_stats stats = {0};
    if (w->options->test == MS_BANDWIDTH) ms_bandwidth(w, &stats);
#ifdef MEMSTRESS_PATTERN
    else if (w->options->test == MS_PATTERN) ms_pattern(w, &stats);
#endif
#ifdef MEMSTRESS_HEAP
    else if (w->options->test == MS_HEAP) ms_heap(w, &stats);
#endif
#ifdef MEMSTRESS_UPSTREAM
    else if (w->options->test == MS_UPSTREAM) ms_upstream(w, &stats);
#endif
    ms_publish(w, &stats);
}
