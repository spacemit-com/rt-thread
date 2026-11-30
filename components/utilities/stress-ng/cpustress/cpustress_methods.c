/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * CPU stress methods adapted from stress-ng V0.18.12
 * (https://github.com/ColinIanKing/stress-ng, tag V0.18.12):
 *   stress-cpu.c   sha256 4ab54e0cc13a1a8cca7c9abdc83ba7c66b2e0014eb4e424aea594c1c750120e3
 *   core-bitops.h  sha256 462280a93a1d7b05ca2b8f063eb372024ac529d87abeaa0af7d9ce8aa7414401
 *   core-mwc.c     sha256 60f01c4997e016b7a46d7265a1704015dfe03cc5a9fe10472e550e5ea034861b
 *
 * Copyright (C) 2013-2021 Canonical, Ltd.
 * Copyright (C) 2022-2025 Colin Ian King.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301, USA.
 *
 * RT-Thread adaptation, 2026-11-09. Changes from upstream:
 *   - Only the portable bitops, double, float, gcd, int32, int64 and
 *     matrixprod methods are carried. Operation sequences, loop counts,
 *     seeds and expected values are unchanged.
 *   - The global MWC generator becomes per-worker state passed explicitly
 *     (workers are threads sharing one address space, not processes).
 *     int32/int64 still reseed with the upstream default seed every call.
 *   - core-bitops.h generic (non-builtin) helper bodies are used, so the
 *     bitops result does not depend on compiler builtins.
 *   - Verification is always on instead of depending on --verify. The gcd
 *     check fails if EITHER checksum differs; upstream requires both.
 *   - float/double/matrixprod have no upstream check. Each result is range
 *     checked here; the caller also compares periodic reference operations
 *     (default-seeded inputs) for exact numeric equality with a manager result.
 *   - float_thresh() casts through int64_t rather than long, avoiding
 *     undefined conversion on ILP32 targets; identical on LP64.
 *   - matrixprod is compiled only when the including tree defines
 *     CS_HAVE_MATRIXPROD (decided by that tree's Kconfig). It uses
 *     manager-allocated per-worker buffers instead of function statics and
 *     runs as a resumable state machine of CS_MATRIX_ROWS_STEP-row batches
 *     so stop, load and yield decisions stay responsive.
 *   - This file is shared unchanged by the RT-Smart and ESOS trees; each
 *     tree's cpustress.h supplies the configuration and helpers.
 *   - Upstream attributes (OPTIMIZE3, TARGET_CLONES), subnormal FP control,
 *     the stress_*_put() sinks and pr_fail() reporting are replaced by the
 *     component's -O2 build flags, result checksums and status output.
 */
#include "cpustress.h"
#ifdef CPUSTRESS_FLOAT
#include <math.h>
#endif

/* Host tests define these to inject one-shot faults after a kernel loop. */
#ifndef CS_FAULT_INT
#define CS_FAULT_INT(method, value) do { } while (0)
#endif
#ifndef CS_FAULT_FP
#define CS_FAULT_FP(method, value) do { } while (0)
#endif

/* do nothing (upstream FORCE_DO_NOTHING with HAVE_ASM_NOP) */
#if defined(__GNUC__)
#define FORCE_DO_NOTHING() __asm__ __volatile__("nop")
#else
#define FORCE_DO_NOTHING() while (0)
#endif

static const char *const cs_names[CS_METHODS] = {
    "all", "bitops", "double", "float", "gcd", "int64", "int32", "matrixprod"
};

const char *cs_method_name(enum cs_method method)
{
    return method < CS_METHODS ? cs_names[method] : "?";
}

rt_bool_t cs_method_is_fp(enum cs_method method)
{
    return method == CS_DOUBLE || method == CS_FLOAT || method == CS_MATRIXPROD;
}

rt_bool_t cs_method_enabled(enum cs_method method)
{
    if (method >= CS_METHODS) return RT_FALSE;
#ifndef CPUSTRESS_FLOAT
    if (cs_method_is_fp(method)) return RT_FALSE;
#endif
#ifndef CS_HAVE_MATRIXPROD
    if (method == CS_MATRIXPROD) return RT_FALSE;
#endif
    return RT_TRUE;
}

/* ---- core-mwc.c ------------------------------------------------------- */

/* MWC random number initial seed */
#define STRESS_MWC_SEED_W (521288629UL)
#define STRESS_MWC_SEED_Z (362436069UL)

/* stress_mwc_seed(): set default mwc seed */
static void stress_mwc_seed(struct cs_mwc *mwc)
{
    mwc->w = STRESS_MWC_SEED_W;
    mwc->z = STRESS_MWC_SEED_Z;
}

/* stress_mwc32(): Multiply-with-carry random numbers, fast pseudo random
 * number generator, see http://www.cse.yorku.ca/~oz/marsaglia-rng.html */
static inline rt_uint32_t stress_mwc32(struct cs_mwc *mwc)
{
    mwc->z = 36969 * (mwc->z & 65535) + (mwc->z >> 16);
    mwc->w = 18000 * (mwc->w & 65535) + (mwc->w >> 16);
    return (mwc->z << 16) + mwc->w;
}

/* Deterministic, distinct per-worker streams; worker 0 uses the upstream
 * default seed. Upstream instead reseeds from time/pid/etc. Neither half
 * may be zero, which would make that MWC half constant. */
void cs_mwc_seed_worker(struct cs_mwc *mwc, unsigned index)
{
    stress_mwc_seed(mwc);
    mwc->w ^= 0x9e3779b9U * index;
    mwc->z ^= 0x85ebca6bU * index;
    if (!mwc->w) mwc->w = STRESS_MWC_SEED_W;
    if (!mwc->z) mwc->z = STRESS_MWC_SEED_Z;
}

/* ---- core-bitops.h (generic implementations) -------------------------- */

/* stress_bitreverse32(): reverse bits in a uint32_t value */
static inline rt_uint32_t stress_bitreverse32(const rt_uint32_t val)
{
    register rt_uint32_t r, v, s = (sizeof(val) * 8) - 1;

    r = v = val;
    for (v >>= 1; v; v >>= 1, s--) {
        r <<= 1;
        r |= v & 1;
    }
    r <<= s;

    return r;
}

/* stress_popcount32(): population count (count number of 1 bits) */
static inline rt_uint32_t stress_popcount32(const rt_uint32_t val)
{
    /* Brian Kernighan's count bits */
    register rt_uint32_t j, v = val;

    for (j = 0; v; j++)
        v &= v - 1;
    return j;
}

/* stress_parity32: parity check in a uint32_t value */
static inline rt_uint32_t stress_parity32(const rt_uint32_t val)
{
    /* parity check */
    register rt_uint32_t v = val;

    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v &= 0xf;
    return (0x6996 >> v) & 1;
}

/* stress_nextpwr2(): round to next power of 2 */
static inline rt_uint32_t stress_nextpwr2(const rt_uint32_t val)
{
    register rt_uint32_t v = val - 1;

    v |= v >> 1;
    v |= v >> 2;
    v |= v >> 4;
    v |= v >> 8;
    v |= v >> 16;
    return v + 1;
}

/* ---- stress-cpu.c ----------------------------------------------------- */

static void cs_int_result(struct cs_result *res, rt_uint64_t expected,
                          rt_uint64_t actual)
{
    res->exact = RT_TRUE;
    res->ok = expected == actual;
    res->expected = expected;
    res->actual = actual;
    res->fold = actual;
}

/* stress_cpu_gcd(): compute Greatest Common Divisor */
static void stress_cpu_gcd(struct cs_result *res)
{
    rt_uint32_t i, gcd_sum = 0;
    const rt_uint32_t gcd_checksum = 63000868UL;
    rt_uint64_t lcm_sum = 0;
    const rt_uint64_t lcm_checksum = 41637399273ULL;

    for (i = 0; i < 16384; i++) {
        register rt_uint32_t a = i, b = i % (3 + (1997 ^ i));
        register rt_uint64_t lcm = ((rt_uint64_t)a * b);

        while (b != 0) {
            register const rt_uint32_t r = b;

            b = a % b;
            a = r;
        }
        if (a)
            lcm_sum += (lcm / a);
        gcd_sum += a;
        FORCE_DO_NOTHING();
    }
    CS_FAULT_INT(CS_GCD, gcd_sum);
    /* Report the first differing checksum; fail if either differs. */
    if (gcd_sum != gcd_checksum)
        cs_int_result(res, gcd_checksum, gcd_sum);
    else
        cs_int_result(res, lcm_checksum, lcm_sum);
    res->fold = ((rt_uint64_t)gcd_sum << 32) ^ lcm_sum;
}

/* stress_cpu_bitops(): various bit manipulation hacks from bithacks
 * https://graphics.stanford.edu/~seander/bithacks.html */
static void stress_cpu_bitops(struct cs_result *res)
{
    rt_uint32_t i, i_sum = 0;
    const rt_uint32_t sum = 0x8aac4aab;

    for (i = 0; i < 16384; i++) {
        i_sum += stress_bitreverse32(i);
        i_sum += stress_parity32(i);
        i_sum += stress_popcount32(i);
        i_sum += stress_nextpwr2(i);
    }
    CS_FAULT_INT(CS_BITOPS, i_sum);
    cs_int_result(res, sum, i_sum);
}

#define int_ops(type, a, b, c1, c2, c3, mwc) \
    do {                                \
        a += b;                         \
        b ^= a;                         \
        a >>= 1;                        \
        b <<= 2;                        \
        b -= a;                         \
        a ^= (type)~0;                  \
        b ^= ~(c1);                     \
        a *= 3;                         \
        b *= 7;                         \
        a += 2;                         \
        b -= 3;                         \
        a /= 77;                        \
        b /= 3;                         \
        a <<= 1;                        \
        b <<= 2;                        \
        a |= 1;                         \
        b |= 3;                         \
        a *= stress_mwc32(mwc);         \
        b ^= stress_mwc32(mwc);         \
        a += stress_mwc32(mwc);         \
        b -= stress_mwc32(mwc);         \
        a /= 7;                         \
        b /= 9;                         \
        a |= (c2);                      \
        b &= (c3);                      \
    } while (0);

#define C1 (0xf0f0f0f0f0f0f0f0ULL)
#define C2 (0x1000100010001000ULL)
#define C3 (0xffeffffefebefffeULL)

/* Generic int stressor macro */
#define stress_cpu_int(type, sz, int_a, int_b, int_c1, int_c2, int_c3) \
static void stress_cpu_int ## sz(struct cs_result *res)         \
{                                                               \
    const type mask = (type)~(type)0;                           \
    const type a_final = int_a;                                 \
    const type b_final = int_b;                                 \
    const type c1 = int_c1 & mask;                              \
    const type c2 = int_c2 & mask;                              \
    const type c3 = int_c3 & mask;                              \
    register type a, b;                                         \
    struct cs_mwc mwc;                                          \
    int i;                                                      \
                                                                \
    stress_mwc_seed(&mwc);                                      \
    a = (type)stress_mwc32(&mwc);                               \
    b = (type)stress_mwc32(&mwc);                               \
                                                                \
    for (i = 0; i < 1000; i++) {                                \
        int_ops(type, a, b, c1, c2, c3, &mwc)                   \
    }                                                           \
    CS_FAULT_INT(CS_INT ## sz, a);                              \
                                                                \
    if (a != a_final)                                           \
        cs_int_result(res, a_final, a);                         \
    else                                                        \
        cs_int_result(res, b_final, b);                         \
    res->fold = ((rt_uint64_t)a << 1) ^ b;                      \
}

stress_cpu_int(rt_uint64_t, 64, \
    0x013f7f6dc1d79197cULL, 0x01863d2c6969a51ceULL,
    C1, C2, C3)

stress_cpu_int(rt_uint32_t, 32, \
    0x1ce9b547UL, 0xa24b33aUL,
    C1, C2, C3)

#ifdef CPUSTRESS_FLOAT
rt_uint64_t cs_fp_bits(long double value)
{
    union { double d; rt_uint64_t u; } bits;
    bits.d = (double)value;
    return bits.u;
}

/* Sanity range for one result. NaN fails both comparisons. Bounds are
 * loose: float/double results stay within about +-8, matrixprod sums
 * products of [0, 1] values over 128^3 terms. */
static void cs_fp_result(struct cs_result *res, long double value,
                         long double low, long double high)
{
    res->fp = RT_TRUE;
    res->value = value;
    res->range_error = !(value >= low && value <= high);
    res->ok = !res->range_error;
    res->actual = cs_fp_bits(value);
    res->expected = 0;
    res->fold = res->actual;
}

#define CS_FP_LIMIT 64.0L

#define float_thresh(x, type) x = (type)                 \
    ((fabs((double)x) > 1.0) ?                           \
    ((type)(0.1 + (double)x - (double)(rt_int64_t)x)) :  \
    ((type)(x)))

#define float_ops(type, a, b, c, d, f_sin, f_cos) \
    do {                                        \
        a = a + b;                              \
        b = a * c;                              \
        c = a - b;                              \
        d = a / (type)8.1;                      \
        float_thresh(d, type);                  \
        a = c / (type)5.1923;                   \
        float_thresh(a, type);                  \
        float_thresh(c, type);                  \
        b = c + a;                              \
        c = b * (type)f_sin(b);                 \
        d = d + b + (type)f_sin(a);             \
        a = (type)f_cos(b + c);                 \
        b = b * c;                              \
        c = c + (type)1.5;                      \
        d = d - (type)f_sin(c);                 \
        a = a * (type)f_cos(b);                 \
        b = b + (type)f_cos(c);                 \
        c = (type)f_sin(a + b) / (type)2.344;   \
        b = d - (type)0.5;                      \
    } while (0)

/* Generic floating point stressor macro */
#define stress_cpu_fp(type, fp_name, f_sin, f_cos, method) \
static void stress_cpu_ ## fp_name(struct cs_mwc *mwc, struct cs_result *res) \
{                                                       \
    int i;                                              \
    const rt_uint32_t r1 = stress_mwc32(mwc),           \
                      r2 = stress_mwc32(mwc);           \
    type a = (type)0.18728L,                            \
         b = (type)((double)r1 / 65536.0),              \
         c = (type)((double)r2 / 65536.0),              \
         d = (type)0.0,                                 \
         r;                                             \
                                                        \
    for (i = 0; i < 1000; i++) {                        \
        float_ops(type, a, b, c, d,                     \
            f_sin, f_cos);                              \
    }                                                   \
    r = a + b + c + d;                                  \
    CS_FAULT_FP(method, r);                             \
    cs_fp_result(res, (long double)r, -CS_FP_LIMIT, CS_FP_LIMIT); \
}

stress_cpu_fp(float, float, sinf, cosf, CS_FLOAT)
stress_cpu_fp(double, double, sin, cos, CS_DOUBLE)

#ifdef CS_HAVE_MATRIXPROD
typedef long double cs_matrix_t[CS_MATRIX_SIZE][CS_MATRIX_SIZE];

/* stress_cpu_matrix_prod(): matrix product. Phase 0 fills a and b in the
 * upstream draw order, phase 1 computes CS_MATRIX_ROWS_STEP rows of r per
 * call and, after the last row, sums r in upstream order. */
static rt_bool_t stress_cpu_matrix_prod(struct cs_kernel *k, struct cs_mwc *mwc,
                                        struct cs_result *res)
{
    int i, j, l;
    cs_matrix_t *a = (cs_matrix_t *)k->matrix;
    cs_matrix_t *b = a + 1, *r = a + 2;
    const long double v = 1 / (long double)((rt_uint32_t)~0);
    long double sum = 0.0L;

    if (k->phase == 0) {
        for (i = 0; i < CS_MATRIX_SIZE; i++) {
            for (j = 0; j < CS_MATRIX_SIZE; j++) {
                const rt_uint32_t r1 = stress_mwc32(mwc);
                const rt_uint32_t r2 = stress_mwc32(mwc);

                (*a)[i][j] = (long double)r1 * v;
                (*b)[i][j] = (long double)r2 * v;
                (*r)[i][j] = 0.0L;
            }
        }
        k->phase = 1;
        k->row = 0;
        return RT_FALSE;
    }

    for (i = (int)k->row; i < (int)k->row + CS_MATRIX_ROWS_STEP &&
         i < CS_MATRIX_SIZE; i++) {
        for (j = 0; j < CS_MATRIX_SIZE; j++) {
            for (l = 0; l < CS_MATRIX_SIZE; l++) {
                (*r)[i][j] += (*a)[i][l] * (*b)[l][j];
            }
        }
    }
    k->row = (unsigned)i;
    if (k->row < CS_MATRIX_SIZE)
        return RT_FALSE;

    for (i = 0; i < CS_MATRIX_SIZE; i++)
        for (j = 0; j < CS_MATRIX_SIZE; j++)
            sum += (*r)[i][j];
    CS_FAULT_FP(CS_MATRIXPROD, sum);
    cs_fp_result(res, sum, 0.0L,
                 (long double)CS_MATRIX_SIZE * CS_MATRIX_SIZE * CS_MATRIX_SIZE);
    k->phase = 0;
    return RT_TRUE;
}
#endif /* CS_HAVE_MATRIXPROD */
#else
rt_uint64_t cs_fp_bits(long double value)
{
    (void)value;
    return 0;
}
#endif

/* ---- RT-Thread cooperative dispatch ----------------------------------- */

void cs_kernel_begin(struct cs_kernel *k, enum cs_method method,
                     rt_bool_t reference)
{
    k->method = method;
    k->reference = reference;
    if (reference) stress_mwc_seed(&k->ref);
#ifdef CPUSTRESS_FLOAT
    k->phase = 0;
    k->row = 0;
#endif
}

rt_bool_t cs_kernel_step(struct cs_kernel *k, struct cs_result *res)
{
#ifdef CPUSTRESS_FLOAT
    struct cs_mwc *mwc = k->reference ? &k->ref : &k->rng;
#endif
    rt_memset(res, 0, sizeof(*res));
    switch (k->method)
    {
    case CS_BITOPS: stress_cpu_bitops(res); return RT_TRUE;
    case CS_GCD:    stress_cpu_gcd(res);    return RT_TRUE;
    case CS_INT64:  stress_cpu_int64(res);  return RT_TRUE;
    case CS_INT32:  stress_cpu_int32(res);  return RT_TRUE;
#ifdef CPUSTRESS_FLOAT
    case CS_DOUBLE: stress_cpu_double(mwc, res); return RT_TRUE;
    case CS_FLOAT:  stress_cpu_float(mwc, res);  return RT_TRUE;
#endif
#ifdef CS_HAVE_MATRIXPROD
    case CS_MATRIXPROD:
        if (!k->matrix) break;
        return stress_cpu_matrix_prod(k, mwc, res);
#endif
    default:
        break;
    }
    /* Unsupported dispatch is a harness bug; report it as a failed op. */
    res->ok = RT_FALSE;
    res->exact = RT_TRUE;
    return RT_TRUE;
}
