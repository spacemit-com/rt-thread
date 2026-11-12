/*
 * Copyright (c) 2026, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * MSH test command for the K3 pin controller (pinctrl_test). Kept in its own
 * file so the test scaffolding does not clutter pinctrl-k3.c.
 *
 * Every write command saves the MFPR word it touches, programs the field,
 * reads it back and restores the saved word, so a run leaves the pads as it
 * found them.
 *
 *   pinctrl_test get    <pad>
 *   pinctrl_test mux    <pad> <func>
 *   pinctrl_test bias   <pad> <none|up|up-strong|down>
 *   pinctrl_test drive  <pad> <mA> <1800|3300>
 *   pinctrl_test stress <pad> <cycles>
 */
#include <rtthread.h>

#if defined(BSP_USING_PINCTRL_TEST) && defined(RT_USING_FINSH) && defined(FINSH_USING_MSH)

#include <finsh.h>
#include <stdlib.h>
#include <errno.h>

#include "pinctrl-k3.h"

static rt_err_t pinctrl_test_number(const char *text, rt_uint32_t min,
                                    rt_uint32_t max, rt_uint32_t *value)
{
    unsigned long number;
    char *end;

    errno = 0;
    number = strtoul(text, &end, 0);
    if (errno || end == text || *end || text[0] == '-' ||
        number < min || number > max)
    {
        rt_kprintf("Invalid argument '%s': expected %u..%u\n", text, min, max);
        return -RT_EINVAL;
    }

    *value = (rt_uint32_t)number;
    return RT_EOK;
}

static rt_err_t pinctrl_test_pad(const char *text, rt_uint32_t *pad)
{
    return pinctrl_test_number(text, 0, K3_PAD_MAX, pad);
}

/* Program @mask bits, check the readback, restore the original word. */
static rt_err_t pinctrl_test_field(rt_uint32_t pad, rt_uint32_t mask,
                                   rt_uint32_t value, const char *what)
{
    rt_uint32_t saved, readback;
    rt_err_t err;

    err = k3_pinctrl_pad_read(pad, &saved);
    if (err)
    {
        rt_kprintf("FAIL pinctrl_test %s pad=%u: read (%d)\n", what, pad, (int)err);
        return err;
    }

    err = k3_pinctrl_pad_update(pad, mask, value);
    if (err)
    {
        rt_kprintf("FAIL pinctrl_test %s pad=%u: write (%d)\n", what, pad, (int)err);
        return err;
    }

    err = k3_pinctrl_pad_read(pad, &readback);
    if (err)
    {
        rt_kprintf("FAIL pinctrl_test %s pad=%u: readback (%d)\n", what, pad, (int)err);
        return err;
    }

    /* restore before reporting, so a mismatch still leaves the pad as found */
    k3_pinctrl_pad_update(pad, mask, saved & mask);

    if ((readback & mask) != (value & mask))
    {
        rt_kprintf("FAIL pinctrl_test %s pad=%u: wrote 0x%x read 0x%x\n",
                   what, pad, value & mask, readback & mask);
        return -RT_ERROR;
    }

    rt_kprintf("PASS pinctrl_test %s pad=%u mask=0x%x value=0x%x raw=0x%08x\n",
               what, pad, mask, value & mask, readback);
    return RT_EOK;
}

static int pinctrl_test_get(int argc, char **argv)
{
    rt_uint32_t pad, raw;
    rt_err_t err;

    if (argc != 3)
    {
        rt_kprintf("usage: pinctrl_test get <pad>\n");
        return -RT_EINVAL;
    }

    if (pinctrl_test_pad(argv[2], &pad))
    {
        return -RT_EINVAL;
    }

    err = k3_pinctrl_pad_read(pad, &raw);
    if (err)
    {
        rt_kprintf("FAIL pinctrl_test get pad=%u (%d)\n", pad, (int)err);
        return err;
    }

    rt_kprintf("PASS pinctrl_test get pad=%u mux=%u drive_step=%u bias=0x%x raw=0x%08x\n",
               pad, raw & K3_MFPR_MUX_MASK,
               (raw & K3_MFPR_DRIVE_MASK) >> K3_MFPR_DRIVE_SHIFT,
               raw & (K3_MFPR_STRONG_PULL | K3_MFPR_PULLDOWN |
                      K3_MFPR_PULLUP | K3_MFPR_PULL_EN), raw);
    return 0;
}

static int pinctrl_test_mux(int argc, char **argv)
{
    rt_uint32_t pad, func;

    if (argc != 4)
    {
        rt_kprintf("usage: pinctrl_test mux <pad> <func 0..7>\n");
        return -RT_EINVAL;
    }

    if (pinctrl_test_pad(argv[2], &pad) ||
        pinctrl_test_number(argv[3], 0, K3_MFPR_MUX_MASK, &func))
    {
        return -RT_EINVAL;
    }

    return pinctrl_test_field(pad, K3_MFPR_MUX_MASK, func, "mux") ? -RT_ERROR : 0;
}

static int pinctrl_test_bias(int argc, char **argv)
{
    const rt_uint32_t bias_mask = K3_MFPR_STRONG_PULL | K3_MFPR_PULLDOWN |
                                  K3_MFPR_PULLUP | K3_MFPR_PULL_EN;
    rt_uint32_t pad, value;

    if (argc != 4)
    {
        rt_kprintf("usage: pinctrl_test bias <pad> <none|up|up-strong|down>\n");
        return -RT_EINVAL;
    }

    if (0 == rt_strcmp(argv[3], "none"))
    {
        value = 0;
    }
    else if (0 == rt_strcmp(argv[3], "up"))
    {
        value = K3_MFPR_PULL_EN | K3_MFPR_PULLUP;
    }
    else if (0 == rt_strcmp(argv[3], "up-strong"))
    {
        value = K3_MFPR_PULL_EN | K3_MFPR_PULLUP | K3_MFPR_STRONG_PULL;
    }
    else if (0 == rt_strcmp(argv[3], "down"))
    {
        value = K3_MFPR_PULL_EN | K3_MFPR_PULLDOWN;
    }
    else
    {
        rt_kprintf("Invalid bias '%s': expected none, up, up-strong or down\n", argv[3]);
        return -RT_EINVAL;
    }

    if (pinctrl_test_pad(argv[2], &pad))
    {
        return -RT_EINVAL;
    }

    return pinctrl_test_field(pad, bias_mask, value, "bias") ? -RT_ERROR : 0;
}

static int pinctrl_test_drive(int argc, char **argv)
{
    rt_uint32_t pad, mA, power_mV, step;
    rt_err_t err;

    if (argc != 5)
    {
        rt_kprintf("usage: pinctrl_test drive <pad> <mA> <1800|3300>\n");
        return -RT_EINVAL;
    }

    if (pinctrl_test_pad(argv[2], &pad) ||
        pinctrl_test_number(argv[3], 1, 100, &mA) ||
        pinctrl_test_number(argv[4], K3_POWER_1V8, K3_POWER_3V3, &power_mV))
    {
        return -RT_EINVAL;
    }

    err = k3_pinctrl_drive_step(mA, power_mV, &step);
    if (err)
    {
        rt_kprintf("FAIL pinctrl_test drive: %u mA is not in the %u mV table\n",
                   mA, power_mV);
        return err;
    }

    return pinctrl_test_field(pad, K3_MFPR_DRIVE_MASK,
                              step << K3_MFPR_DRIVE_SHIFT, "drive") ? -RT_ERROR : 0;
}

/* Alternate the mux field between 0 and 1, verifying every readback. */
static int pinctrl_test_stress(int argc, char **argv)
{
    rt_uint32_t pad, cycles, saved, readback, func, value, i, failures = 0;
    rt_err_t err;

    if (argc != 4)
    {
        rt_kprintf("usage: pinctrl_test stress <pad> <cycles>\n");
        return -RT_EINVAL;
    }

    if (pinctrl_test_pad(argv[2], &pad) ||
        pinctrl_test_number(argv[3], 1, 1000000u, &cycles))
    {
        return -RT_EINVAL;
    }

    err = k3_pinctrl_pad_read(pad, &saved);
    if (err)
    {
        rt_kprintf("FAIL pinctrl_test stress pad=%u: read (%d)\n", pad, (int)err);
        return err;
    }

    for (i = 0; i < cycles; i++)
    {
        func = i & 1u;

        if (k3_pinctrl_pad_update(pad, K3_MFPR_MUX_MASK, func) ||
            k3_pinctrl_pad_read(pad, &readback) ||
            (readback & K3_MFPR_MUX_MASK) != func)
        {
            failures++;
            break;
        }

        if ((i + 1) % 1000u == 0)
        {
            rt_kprintf("pinctrl_test stress: %u/%u cycles\n", i + 1, cycles);
        }
    }

    value = saved & K3_MFPR_MUX_MASK;
    err = k3_pinctrl_pad_update(pad, K3_MFPR_MUX_MASK, value);

    if (failures || err)
    {
        rt_kprintf("FAIL pinctrl_test stress pad=%u cycles=%u failures=%u restore=%d\n",
                   pad, cycles, failures, (int)err);
        return -RT_ERROR;
    }

    rt_kprintf("PASS pinctrl_test stress pad=%u cycles=%u restored_mux=%u\n",
               pad, cycles, value);
    return 0;
}

static int pinctrl_test(int argc, char **argv)
{
    if (argc < 2)
    {
        goto _usage;
    }

    if (0 == rt_strcmp(argv[1], "get"))
    {
        return pinctrl_test_get(argc, argv);
    }
    else if (0 == rt_strcmp(argv[1], "mux"))
    {
        return pinctrl_test_mux(argc, argv);
    }
    else if (0 == rt_strcmp(argv[1], "bias"))
    {
        return pinctrl_test_bias(argc, argv);
    }
    else if (0 == rt_strcmp(argv[1], "drive"))
    {
        return pinctrl_test_drive(argc, argv);
    }
    else if (0 == rt_strcmp(argv[1], "stress"))
    {
        return pinctrl_test_stress(argc, argv);
    }

_usage:
    rt_kprintf("usage: pinctrl_test <command>\n"
               "       get    <pad>                          read the MFPR word\n"
               "       mux    <pad> <func>                   mux field write/readback\n"
               "       bias   <pad> <none|up|up-strong|down> bias bits write/readback\n"
               "       drive  <pad> <mA> <1800|3300>         drive step write/readback\n"
               "       stress <pad> <cycles>                 mux 0/1 aging loop\n"
               "       Write commands restore the pad when they finish.\n");
    return -RT_EINVAL;
}

MSH_CMD_EXPORT(pinctrl_test, K3 pinctrl attribute write and aging test);

#endif /* BSP_USING_PINCTRL_TEST && RT_USING_FINSH && FINSH_USING_MSH */
