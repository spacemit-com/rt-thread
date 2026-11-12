/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 pin controller (MFPR) register interface shared with the
 * shell test: the same pad addressing and hwspinlock protected updates the
 * provider uses internally, without exposing the instance layout.
 */
#ifndef __PINCTRL_K3_H__
#define __PINCTRL_K3_H__

#include <rtthread.h>

/* Last pad of the K3 pin table */
#define K3_PAD_MAX              163u

/* MFPR register fields */
#define K3_MFPR_MUX_MASK        (0x7u << 0)     /* [2:0]   mux function         */
#define K3_MFPR_STRONG_PULL     (1u << 3)       /* strong pull-up, with pull-up */
#define K3_MFPR_DRIVE_SHIFT     9               /* [12:9]  drive step           */
#define K3_MFPR_DRIVE_MASK      (0xfu << K3_MFPR_DRIVE_SHIFT)
#define K3_MFPR_PULLDOWN        (1u << 13)
#define K3_MFPR_PULLUP          (1u << 14)
#define K3_MFPR_PULL_EN         (1u << 15)

/* IO rail declared by "power-source", in mV */
#define K3_POWER_1V8            1800u
#define K3_POWER_3V3            3300u

/*
 * Read the raw MFPR word of @pad. Returns -RT_ENOSYS when the provider is not
 * probed, -RT_EINVAL for a pad outside the pin table or mapping.
 */
rt_err_t k3_pinctrl_pad_read(rt_uint32_t pad, rt_uint32_t *out_value);

/*
 * Read-modify-write the @mask bits of the MFPR word of @pad under the MFPR
 * hwspinlock, the serialization the driver applies to its mux-only updates.
 * Returns RT_EOK, -RT_EBUSY when the lock stays held, or the pad addressing
 * error.
 */
rt_err_t k3_pinctrl_pad_update(rt_uint32_t pad, rt_uint32_t mask, rt_uint32_t value);

/*
 * Translate a drive strength in mA into the MFPR drive step of @power_mV.
 * Returns -RT_EINVAL when the value is not in the table of that rail.
 */
rt_err_t k3_pinctrl_drive_step(rt_uint32_t mA, rt_uint32_t power_mV,
                               rt_uint32_t *out_step);

#endif /* __PINCTRL_K3_H__ */
