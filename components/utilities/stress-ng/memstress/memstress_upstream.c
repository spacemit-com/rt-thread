/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Memory methods adapted from stress-ng V0.18.12
 * (https://github.com/ColinIanKing/stress-ng, tag V0.18.12):
 *   stress-vm.c  sha256 9da25676ef407280f1bc020c51ce0328144ae336ca2970678fdf500f62cfce3a
 *   COPYING      sha256 8177f97513213526df2cf6184d8ff986c675afb514d4e68a404010521b880643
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
 * RT-Thread adaptation, 2026-11-09. This file is byte-identical in the
 * RT-Thread (components/utilities/stress-ng/memstress) and ESOS
 * (components/utilities/memstress) trees. Upstream functions carried:
 *   stress_vm_checkerboard      -> ms_up_checkerboard  ("checkerboard")
 *   stress_vm_gray              -> ms_up_gray          ("gray")
 *   stress_vm_incdec            -> ms_up_incdec        ("incdec")
 *   stress_vm_read64            -> ms_up_read64        ("read64")
 *   stress_vm_walking_zero_data -> ms_up_walk(zero)    ("walk-0d")
 *   stress_vm_walking_one_data  -> ms_up_walk(one)     ("walk-1d")
 *   stress_vm_write64           -> ms_up_write64       ("write64")
 *   stress_vm_zero_one          -> ms_up_zero_one      ("zero-one")
 *   stress_vm_all (subset only) -> ms_upstream         ("all")
 *   stress_vm_count_bits (generic K&R branch), SET_AND_TEST,
 *   STRESS_VM_CHECKERBOARD_SWAP, VM_BOGO_SHIFT.
 * Data patterns, write/read order, expected values, error units (words for
 * checkerboard, bytes for gray/incdec/walk, bits for zero-one) and bogo
 * counter increments are unchanged. Changes from upstream:
 *   - Each pass is processed in MS_CHUNK (64 KiB) pieces. Between pieces the
 *     component checkpoint publishes stats, sleeps one tick periodically and
 *     reads the stop flag, instead of calling stress_continue_flag() every 4,
 *     8 or 64 bytes. incdec and zero-one memsets, which upstream never
 *     interrupts, also stop at these checkpoints. A stop at a point where
 *     upstream "return 0"s still aborts the pass without committing the bogo
 *     counter, but mismatches already found are kept rather than discarded.
 *   - Function-static state (gray val, incdec val, write64 val, the
 *     stress_vm_all index) is per worker, as upstream statics are per forked
 *     stressor instance. "all" cycles only over the eight carried methods in
 *     upstream table order; upstream cycles over every built method.
 *   - Accesses use volatile loads/stores (MS_UP_LOAD8/64, MS_UP_STORE8/64) in
 *     the upstream order instead of plain accesses separated by
 *     stress_asm_mb(), so the compiler cannot fold read-back checks. The
 *     32-word read64/write64 bodies are loops, not hand-unrolled.
 *   - Buffers come from rt_malloc_align() once per run, are zeroed once like
 *     a fresh anonymous mapping and are reused (upstream --vm-keep). mmap,
 *     guard page, madvise, mincore, NUMA, OOM handling, --vm-hang, max_ops,
 *     aggressive cache flushes and INJECT_BIT_ERRORS are not carried. Host
 *     tests inject faults through the access macros instead.
 *   - Verification is always on; the first mismatch offset/expected/actual
 *     is recorded. pr_fail() reporting becomes component statistics.
 *   - The bogo counter is a per-worker 64-bit value reported >> VM_BOGO_SHIFT
 *     as upstream does at stressor exit.
 */
#include "memstress.h"

#ifdef MEMSTRESS_UPSTREAM

#define MS_UP_BOGO_SHIFT 12 /* VM_BOGO_SHIFT */

/* Host tests may predefine these to model stuck bits on read-back and to
 * trace store order. Target builds use plain volatile accesses. */
#ifndef MS_UP_LOAD8
#define MS_UP_LOAD8(p)  (*(volatile rt_uint8_t *)(p))
#endif
#ifndef MS_UP_LOAD64
#define MS_UP_LOAD64(p) (*(volatile rt_uint64_t *)(p))
#endif
#ifndef MS_UP_STORE8
#define MS_UP_STORE8(p, v)  (*(volatile rt_uint8_t *)(p) = (rt_uint8_t)(v))
#endif
#ifndef MS_UP_STORE64
#define MS_UP_STORE64(p, v) (*(volatile rt_uint64_t *)(p) = (rt_uint64_t)(v))
#endif

#if defined(__GNUC__)
#define MS_UP_PREFETCH(p) __builtin_prefetch((const void *)(p), 0, 3)
#else
#define MS_UP_PREFETCH(p) do { (void)(p); } while (0)
#endif

/* Per-worker replacement for upstream function statics and bogo counter. */
struct ms_up_ctx
{
    struct ms_worker *w;
    struct ms_stats *s;
    rt_tick_t last_sleep;
    rt_uint8_t gray_val, incdec_val;
    rt_uint64_t write64_val;
    unsigned all_index;
};

typedef rt_bool_t (*ms_up_func)(struct ms_up_ctx *c);

static rt_size_t ms_up_len(const struct ms_up_ctx *c, rt_size_t off)
{
    rt_size_t n = c->w->size - off;
    return n > MS_CHUNK ? MS_CHUNK : n;
}

/* One processed chunk; returns RT_FALSE once a stop has been requested. */
static rt_bool_t ms_up_step(struct ms_up_ctx *c)
{
    c->s->operations++;
    return ms_checkpoint(c->w, c->s, &c->last_sleep);
}

static void ms_up_error(struct ms_up_ctx *c, rt_size_t off, rt_uint64_t count,
                        rt_uint64_t expected, rt_uint64_t actual)
{
    if (!c->s->errors)
    {
        c->s->first_offset = off;
        c->s->expected = expected;
        c->s->actual = actual;
    }
    c->s->errors += count;
}

/* stress_vm_count_bits(), generic K&R branch. The source avoids builtins;
 * GCC may still lower the loop to libgcc __popcountdi2. */
static unsigned ms_up_count_bits(rt_uint64_t v)
{
    unsigned n;
    for (n = 0; v; n++)
        v &= v - 1;
    return n;
}

/* SET_AND_TEST(ptr, val, bit_errors): count one error per failed byte. */
#define MS_UP_SET_AND_TEST(c, p, base, val)                        \
do {                                                               \
    rt_uint8_t sat_actual;                                         \
    MS_UP_STORE8(p, val);                                          \
    sat_actual = MS_UP_LOAD8(p);                                   \
    if (sat_actual != (rt_uint8_t)(val))                           \
        ms_up_error(c, (rt_size_t)((p) - (base)), 1, (val), sat_actual); \
} while (0)

/* STRESS_VM_CHECKERBOARD_SWAP(p1, p2) */
#define MS_UP_SWAP64(p1, p2)                                       \
do {                                                               \
    rt_uint64_t swap_tmp = MS_UP_LOAD64(p1);                       \
    MS_UP_STORE64(p1, MS_UP_LOAD64(p2));                           \
    MS_UP_STORE64(p2, swap_tmp);                                   \
} while (0)

/* stress_vm_checkerboard(): fill adjacent words with alternate patterns. */
static rt_bool_t ms_up_checkerboard(struct ms_up_ctx *c)
{
    static const rt_uint64_t v[8] = {
        0x5555aaaa5555aaaaULL, 0xaaaa5555aaaa5555ULL,
        0x5a5a5a5a5a5a5a5aULL, 0xa5a5a5a5a5a5a5a5ULL,
        0x55aa55aa55aa55aaULL, 0xaa55aa55aa55aa55ULL,
        0x5a5a5a5a5a5a5a5aULL, 0xa5a5a5a5a5a5a5a5ULL
    };
    rt_uint8_t *buf = c->w->buffer;
    rt_uint64_t bogo = 0;
    rt_size_t off, i, n;
    unsigned j;

    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i += 64)
        {
            rt_uint64_t *p = (rt_uint64_t *)(buf + off + i);
            for (j = 0; j < 8; j++) MS_UP_STORE64(p + j, v[j ^ 1]);
            for (j = 0; j < 8; j++) MS_UP_STORE64(p + j, v[j]);
        }
        c->s->write_bytes += 2 * n;
        if (!ms_up_step(c)) return RT_FALSE;
    }
    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i += 64)
        {
            rt_uint64_t *p = (rt_uint64_t *)(buf + off + i);
            for (j = 0; j < 8; j += 2) MS_UP_SWAP64(p + j, p + j + 1);
        }
        c->s->read_bytes += n;
        c->s->write_bytes += n;
        if (!ms_up_step(c)) return RT_FALSE; /* upstream: break, then return 0 */
    }
    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i += 64)
        {
            rt_uint64_t *p = (rt_uint64_t *)(buf + off + i);
            for (j = 0; j < 8; j++)
            {
                rt_uint64_t actual = MS_UP_LOAD64(p + j);
                if (actual != v[j ^ 1])
                    ms_up_error(c, off + i + j * 8, 1, v[j ^ 1], actual);
            }
            bogo++;
        }
        c->s->read_bytes += n;
        c->s->verified_bytes += n;
        if (!ms_up_step(c) && off + n < c->w->size)
            return RT_FALSE; /* upstream: return 0, bogo not committed */
    }
    c->s->bogo += bogo;
    return RT_TRUE;
}

/* stress_vm_gray(): fill memory with a gray code and check it. */
static rt_bool_t ms_up_gray(struct ms_up_ctx *c)
{
    rt_uint8_t *buf = c->w->buffer, v = c->gray_val;
    rt_uint64_t bogo = 0;
    rt_size_t off, i, n;
    rt_bool_t done = RT_TRUE;

    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i++, v++)
            MS_UP_STORE8(buf + off + i, (rt_uint8_t)((v >> 1) ^ v));
        c->s->write_bytes += n;
        if (!ms_up_step(c)) return RT_FALSE; /* upstream: return 0 */
    }
    for (v = c->gray_val, off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i++, v++)
        {
            rt_uint8_t mask = (rt_uint8_t)((v >> 1) ^ v);
            rt_uint8_t actual = MS_UP_LOAD8(buf + off + i);
            if (actual != mask) ms_up_error(c, off + i, 1, mask, actual);
        }
        bogo += n; /* upstream: c += 4 per 4 bytes */
        c->s->read_bytes += n;
        c->s->verified_bytes += n;
        if (!ms_up_step(c))
        {
            done = off + n >= c->w->size;
            break; /* upstream: break, then val++ and commit */
        }
    }
    c->gray_val++;
    c->s->bogo += bogo;
    return done;
}

/* stress_vm_incdec(): add then subtract a per-pass value; expect zero. */
static rt_bool_t ms_up_incdec(struct ms_up_ctx *c)
{
    rt_uint8_t *buf = c->w->buffer, val;
    rt_size_t off, i, n;

    val = ++c->incdec_val;
    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        rt_memset(buf + off, 0x00, n);
        c->s->write_bytes += n;
        if (!ms_up_step(c)) return RT_FALSE;
    }
    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i++)
            MS_UP_STORE8(buf + off + i, MS_UP_LOAD8(buf + off + i) + val);
        c->s->read_bytes += n;
        c->s->write_bytes += n;
        if (!ms_up_step(c)) return RT_FALSE;
    }
    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i++)
            MS_UP_STORE8(buf + off + i, MS_UP_LOAD8(buf + off + i) - val);
        c->s->read_bytes += n;
        c->s->write_bytes += n;
        if (!ms_up_step(c)) return RT_FALSE;
    }
    c->s->bogo += c->w->size; /* upstream: c += sz before the check loop */
    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i++)
        {
            rt_uint8_t actual = MS_UP_LOAD8(buf + off + i);
            if (actual != 0) ms_up_error(c, off + i, 1, 0, actual);
        }
        c->s->read_bytes += n;
        c->s->verified_bytes += n;
        if (!ms_up_step(c) && off + n < c->w->size) return RT_FALSE;
    }
    return RT_TRUE;
}

/* stress_vm_zero_one(): all zero then all one; errors are bit counts. */
static rt_bool_t ms_up_zero_one(struct ms_up_ctx *c)
{
    rt_uint8_t *buf = c->w->buffer;
    rt_size_t off, i, n;
    unsigned phase;

    for (phase = 0; phase < 2; phase++)
    {
        const rt_uint64_t fill = phase ? ~(rt_uint64_t)0 : 0;
        for (off = 0; off < c->w->size; off += n)
        {
            n = ms_up_len(c, off);
            rt_memset(buf + off, phase ? 0xff : 0x00, n);
            c->s->write_bytes += n;
            if (!ms_up_step(c)) return RT_FALSE;
        }
        c->s->bogo += c->w->size / 8; /* upstream: c += sz / 8 */
        for (off = 0; off < c->w->size; off += n)
        {
            n = ms_up_len(c, off);
            for (i = 0; i < n; i += 8)
            {
                rt_uint64_t actual = MS_UP_LOAD64(buf + off + i);
                unsigned bits = ms_up_count_bits(actual ^ fill);
                if (bits) ms_up_error(c, off + i, bits, fill, actual);
            }
            c->s->read_bytes += n;
            c->s->verified_bytes += n;
            /* upstream: goto abort after the zero check, break after ones */
            if (!ms_up_step(c) && (!phase || off + n < c->w->size))
                return RT_FALSE;
        }
    }
    return RT_TRUE;
}

/* stress_vm_walking_{zero,one}_data(): walk each bit through every byte. */
static rt_bool_t ms_up_walk(struct ms_up_ctx *c, rt_bool_t zero)
{
    rt_uint8_t *buf = c->w->buffer;
    rt_uint64_t bogo = 0;
    rt_size_t off, i, n;
    rt_bool_t done = RT_TRUE;

    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i < n; i++)
        {
            rt_uint8_t *p = buf + off + i;
            if (zero)
            {
                MS_UP_SET_AND_TEST(c, p, buf, 0xfe);
                MS_UP_SET_AND_TEST(c, p, buf, 0xfd);
                MS_UP_SET_AND_TEST(c, p, buf, 0xfb);
                MS_UP_SET_AND_TEST(c, p, buf, 0xf7);
                MS_UP_SET_AND_TEST(c, p, buf, 0xef);
                MS_UP_SET_AND_TEST(c, p, buf, 0xdf);
                MS_UP_SET_AND_TEST(c, p, buf, 0xbf);
                MS_UP_SET_AND_TEST(c, p, buf, 0x7f);
            }
            else
            {
                MS_UP_SET_AND_TEST(c, p, buf, 0x01);
                MS_UP_SET_AND_TEST(c, p, buf, 0x02);
                MS_UP_SET_AND_TEST(c, p, buf, 0x04);
                MS_UP_SET_AND_TEST(c, p, buf, 0x08);
                MS_UP_SET_AND_TEST(c, p, buf, 0x10);
                MS_UP_SET_AND_TEST(c, p, buf, 0x20);
                MS_UP_SET_AND_TEST(c, p, buf, 0x40);
                MS_UP_SET_AND_TEST(c, p, buf, 0x80);
            }
        }
        bogo += n; /* upstream: c++ per byte */
        c->s->read_bytes += 8 * n;
        c->s->write_bytes += 8 * n;
        c->s->verified_bytes += 8 * n;
        if (!ms_up_step(c))
        {
            done = off + n >= c->w->size;
            break; /* upstream: break, then commit */
        }
    }
    c->s->bogo += bogo;
    return done;
}

static rt_bool_t ms_up_walk0(struct ms_up_ctx *c) { return ms_up_walk(c, RT_TRUE); }
static rt_bool_t ms_up_walk1(struct ms_up_ctx *c) { return ms_up_walk(c, RT_FALSE); }

/* stress_vm_read64(): 32 x 64-bit reads per block, no check. */
static rt_bool_t ms_up_read64(struct ms_up_ctx *c)
{
    rt_uint8_t *buf = c->w->buffer;
    rt_uint64_t blocks = 0;
    rt_size_t off, i, n;
    unsigned j;
    rt_bool_t done = RT_TRUE;

    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i + 256 <= n; i += 256)
        {
            rt_uint64_t *p = (rt_uint64_t *)(buf + off + i);
            /* Prefetch is a hint; it may name bytes past the buffer end. */
            MS_UP_PREFETCH((rt_ubase_t)p + 1024);
            for (j = 0; j < 32; j++) (void)MS_UP_LOAD64(p + j);
            blocks++;
        }
        c->s->read_bytes += i;
        if (!ms_up_step(c))
        {
            done = off + n >= c->w->size;
            break;
        }
    }
    c->s->bogo += blocks; /* upstream: stress_bogo_add(args, i) */
    return done;
}

/* stress_vm_write64(): 32 x 64-bit writes of a per-pass value, no check. */
static rt_bool_t ms_up_write64(struct ms_up_ctx *c)
{
    rt_uint8_t *buf = c->w->buffer;
    const rt_uint64_t v = c->write64_val;
    rt_uint64_t blocks = 0;
    rt_size_t off, i, n;
    unsigned j;
    rt_bool_t done = RT_TRUE;

    for (off = 0; off < c->w->size; off += n)
    {
        n = ms_up_len(c, off);
        for (i = 0; i + 256 <= n; i += 256)
        {
            rt_uint64_t *p = (rt_uint64_t *)(buf + off + i);
            for (j = 0; j < 32; j++) MS_UP_STORE64(p + j, v);
            blocks++;
        }
        c->s->write_bytes += i;
        if (!ms_up_step(c))
        {
            done = off + n >= c->w->size;
            break;
        }
    }
    c->s->bogo += blocks;
    c->write64_val++;
    return done;
}

/* Subset of upstream vm_methods[], in upstream table order. */
static const struct
{
    enum ms_method method;
    ms_up_func func;
} ms_up_methods[] = {
    {MS_UP_CHECKERBOARD, ms_up_checkerboard},
    {MS_UP_GRAY, ms_up_gray},
    {MS_UP_INCDEC, ms_up_incdec},
    {MS_UP_READ64, ms_up_read64},
    {MS_UP_WALK0, ms_up_walk0},
    {MS_UP_WALK1, ms_up_walk1},
    {MS_UP_WRITE64, ms_up_write64},
    {MS_UP_ZERO_ONE, ms_up_zero_one},
};
#define MS_UP_METHODS (sizeof(ms_up_methods) / sizeof(ms_up_methods[0]))

static ms_up_func ms_up_lookup(enum ms_method m)
{
    unsigned i;
    for (i = 0; i < MS_UP_METHODS; i++)
        if (ms_up_methods[i].method == m) return ms_up_methods[i].func;
    return RT_NULL;
}

static void ms_up_init(struct ms_up_ctx *c, struct ms_worker *w, struct ms_stats *s)
{
    rt_memset(c, 0, sizeof(*c));
    c->w = w;
    c->s = s;
    c->last_sleep = rt_tick_get();
}

/* stress_vm_child() loop with --vm-keep semantics: one buffer, reused. */
void ms_upstream(struct ms_worker *w, struct ms_stats *s)
{
    struct ms_up_ctx c;
    ms_up_func func = ms_up_lookup(w->options->method);
    rt_size_t off, n;

    ms_up_init(&c, w, s);
    /* Zero once like a fresh anonymous mapping; not counted as traffic. */
    for (off = 0; off < w->size; off += n)
    {
        n = ms_up_len(&c, off);
        rt_memset(w->buffer + off, 0, n);
        if (!ms_checkpoint(w, s, &c.last_sleep)) return;
    }
    while (!ms_stopping())
    {
        ms_up_func f = func;
        if (!f)
        {
            /* stress_vm_all(): next method on every call. */
            f = ms_up_methods[c.all_index].func;
            if (++c.all_index >= MS_UP_METHODS) c.all_index = 0;
        }
        if (f(&c)) s->passes++;
    }
}

rt_uint64_t ms_up_bogo_ops(const struct ms_stats *s)
{
    return s->bogo >> MS_UP_BOGO_SHIFT;
}

#endif /* MEMSTRESS_UPSTREAM */
