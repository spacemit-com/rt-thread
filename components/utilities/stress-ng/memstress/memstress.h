/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MEMSTRESS_H
#define MEMSTRESS_H

#include <rtthread.h>
#include <rthw.h>
#include <rtatomic.h>

#define MS_CHUNK       (64U * 1024U)
#define MS_STACK       8192U
#define MS_SLOTS       32U
#define MS_MIN_BYTES   4096U
#define MS_ALIGN       64U
#define MS_UP_PAGE     4096U /* upstream vm buf_sz is page aligned */

#ifndef MEMSTRESS_MAX_WORKERS
#define MEMSTRESS_MAX_WORKERS 4
#endif
#ifndef MEMSTRESS_RESERVE_KB
#define MEMSTRESS_RESERVE_KB 4096
#endif

enum ms_test { MS_BANDWIDTH, MS_PATTERN, MS_HEAP, MS_UPSTREAM };
enum ms_method
{
    MS_READ, MS_WRITE, MS_RW, MS_COPY, MS_SET,
    MS_ALL, MS_ZERO, MS_ONE, MS_CHECKER, MS_WALK0, MS_WALK1,
    MS_RANDOM, MS_MOVE_INV,
    /* --test=upstream: stress-ng V0.18.12 vm methods (memstress_upstream.c).
     * Same-named pattern methods above are independent implementations. */
    MS_UP_ALL, MS_UP_CHECKERBOARD, MS_UP_GRAY, MS_UP_INCDEC, MS_UP_READ64,
    MS_UP_WALK0, MS_UP_WALK1, MS_UP_WRITE64, MS_UP_ZERO_ONE
};

struct ms_options
{
    enum ms_test test;
    enum ms_method method;
    rt_size_t bytes;
    rt_uint32_t seconds;
    rt_uint32_t seed;
    unsigned workers;
    unsigned priority;
    int cpu;
    rt_bool_t bind;
};

struct ms_stats
{
    rt_uint64_t read_bytes, write_bytes, verified_bytes;
    rt_uint64_t passes, operations, allocations, frees, failures, errors;
    rt_size_t live, peak;
    rt_size_t first_offset;
    rt_uint64_t expected, actual;
    rt_uint64_t checksum;
    rt_uint64_t bogo;     /* upstream vm bogo counter, before >> 12 */
};

struct ms_worker
{
    unsigned id;
    int cpu;
    rt_thread_t thread;
    rt_uint8_t *buffer;
    rt_size_t budget;
    rt_size_t size;
    rt_uint32_t rng;
    const struct ms_options *options;
    struct rt_spinlock stats_lock;
    struct ms_stats published;
    rt_atomic_t done;
};

rt_bool_t ms_stopping(void);
void ms_publish(struct ms_worker *worker, const struct ms_stats *stats);
void ms_workload(struct ms_worker *worker);
rt_bool_t ms_checkpoint(struct ms_worker *worker, struct ms_stats *stats,
                        rt_tick_t *last_sleep);
#ifdef MEMSTRESS_UPSTREAM
void ms_upstream(struct ms_worker *worker, struct ms_stats *stats);
rt_uint64_t ms_up_bogo_ops(const struct ms_stats *stats);
#endif
const char *ms_test_name(enum ms_test test);
const char *ms_method_name(enum ms_method method);

#endif
