/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * cpustress: RT-Thread CPU stress test with methods adapted from
 * stress-ng V0.18.12 stress-cpu.c.
 *
 * Copyright (C) 2013-2021 Canonical, Ltd.
 * Copyright (C) 2022-2025 Colin Ian King.
 * RT-Thread adaptation 2026-11-09; see cpustress_methods.c and README.md.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 */
#ifndef CPUSTRESS_H
#define CPUSTRESS_H

#include <rtthread.h>
#include <rthw.h>
#include <rtatomic.h>

#ifdef RT_USING_SMP
#define CS_CPUS RT_CPUS_NR
#else
#define CS_CPUS 1
#endif

#define CS_STACK            8192U   /* libm + FPU context headroom */
#define CS_ALIGN            64U
#define CS_MATRIX_SIZE      128     /* upstream MATRIX_PROD_SIZE */
#define CS_MATRIX_ROWS_STEP 8       /* matrixprod rows per cooperative step */
#define CS_MATRIX_BYTES     (3U * CS_MATRIX_SIZE * CS_MATRIX_SIZE * sizeof(long double))
#define CS_VERIFY_INTERVAL  16U     /* FP methods: 1 reference op in 16 */
#define CS_SLICE_MS         10U     /* busy slice between load decisions */

#define CS_DEFAULT_LOAD     90

/* matrixprod is built with the FP methods on RT-Smart. */
#ifdef CPUSTRESS_FLOAT
#define CS_HAVE_MATRIXPROD
#endif

#ifndef CPUSTRESS_YIELD_MS
#define CPUSTRESS_YIELD_MS 100
#endif
#ifndef CPUSTRESS_RESERVE_KB
#define CPUSTRESS_RESERVE_KB 1024
#endif

/* Same relative order as the upstream stress_cpu_methods[] table. */
enum cs_method
{
    CS_ALL, CS_BITOPS, CS_DOUBLE, CS_FLOAT, CS_GCD, CS_INT64, CS_INT32,
    CS_MATRIXPROD, CS_METHODS
};

/* Per-worker multiply-with-carry state (upstream core-mwc.c w/z pair). */
struct cs_mwc
{
    rt_uint32_t w, z;
};

struct cs_result
{
    rt_bool_t ok;          /* method result passed its check */
    rt_bool_t exact;       /* compared against an exact expected value */
    rt_bool_t range_error; /* FP result outside its sanity range or NaN */
    rt_uint64_t expected, actual; /* integers, or IEEE double bits for FP */
    rt_uint64_t fold;      /* folded into the worker checksum */
#ifdef CPUSTRESS_FLOAT
    rt_bool_t fp;
    long double value;
#endif
};

struct cs_kernel
{
    enum cs_method method;
    rt_bool_t reference;   /* FP: use the default-seeded reference stream */
    struct cs_mwc rng;     /* worker stream, persists across operations */
    struct cs_mwc ref;     /* reseeded at the start of each reference op */
#ifdef CPUSTRESS_FLOAT
    long double *matrix;   /* matrixprod a | b | r, owned by the manager */
    unsigned phase, row;
#endif
};

struct cs_options
{
    enum cs_method method;
    unsigned workers;
    unsigned load;
    rt_uint32_t seconds;
    unsigned priority;
    int cpu;        /* --cpu: single worker pinned to this CPU, or -1 */
    rt_bool_t bind; /* --bind: worker i pinned to CPU i */
};

struct cs_stats
{
    rt_uint64_t ops, verified, errors;
    rt_uint64_t method_ops[CS_METHODS];
    rt_uint64_t busy_ticks, sleep_ticks;
    rt_uint64_t checksum;
    enum cs_method error_method;
    rt_bool_t error_range;
    rt_uint64_t expected, actual;
};

struct cs_worker
{
    unsigned id;
    int cpu;
    rt_thread_t thread;
    struct cs_kernel kernel;
    const struct cs_options *options;
    struct rt_spinlock stats_lock;
    struct cs_stats published;
    rt_atomic_t done;
};

const char *cs_method_name(enum cs_method method);
rt_bool_t cs_method_enabled(enum cs_method method);
rt_bool_t cs_method_is_fp(enum cs_method method);
void cs_mwc_seed_worker(struct cs_mwc *mwc, unsigned index);
void cs_kernel_begin(struct cs_kernel *kernel, enum cs_method method,
                     rt_bool_t reference);
/* Runs one bounded batch. Returns RT_TRUE when one method invocation (one
 * upstream bogo-op call) has completed and *result is valid. */
rt_bool_t cs_kernel_step(struct cs_kernel *kernel, struct cs_result *result);
rt_uint64_t cs_fp_bits(long double value);

#endif
