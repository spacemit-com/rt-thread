/*
 * Copyright (c) 2026, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * MSH test command for the K3 GPIO controller (gpio_test). Kept in its own
 * file so the test scaffolding does not clutter gpio-k3.c.
 *
 * The commands drive one output line and observe a second line shorted to it:
 *
 *   gpio_test level     <out> <in> <cycles>
 *   gpio_test irq       <out> <in> <rising|falling|both> <cycles>
 *   gpio_test lifecycle <pin>
 *   gpio_test stress    <out> <in> <cycles>
 *
 * Lines are RT-Thread pin numbers 0..127; both pads must be muxed to the GPIO
 * function beforehand.
 */
#include <rtthread.h>

#if defined(BSP_USING_GPIO_TEST) && defined(RT_USING_FINSH) && defined(FINSH_USING_MSH)

#include <rtdevice.h>
#include <finsh.h>
#include <stdlib.h>
#include <errno.h>

#define GPIO_TEST_LINE_MAX      127u
#define GPIO_TEST_CYCLE_MAX     1000000u
#define GPIO_TEST_TIMEOUT_MS    1000u
#define GPIO_TEST_PROGRESS      1000u

static volatile rt_uint32_t gpio_test_irq_count;

static void gpio_test_irq_hdr(void *args)
{
    (void)args;

    gpio_test_irq_count++;
}

static rt_err_t gpio_test_number(const char *text, rt_uint32_t min,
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

/* Wait until the callback counter reaches @expected. */
static rt_bool_t gpio_test_wait_edges(rt_uint32_t expected)
{
    rt_uint32_t waited;

    if (gpio_test_irq_count >= expected)
    {
        return RT_TRUE;
    }

    for (waited = 0; waited < GPIO_TEST_TIMEOUT_MS; waited++)
    {
        rt_thread_mdelay(1);
        if (gpio_test_irq_count >= expected)
        {
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static int gpio_test_level(int argc, char **argv)
{
    rt_uint32_t out, in, cycles, errors = 0, i;

    if (argc != 5)
    {
        rt_kprintf("usage: gpio_test level <out> <in> <cycles>\n");
        return -RT_EINVAL;
    }

    if (gpio_test_number(argv[2], 0, GPIO_TEST_LINE_MAX, &out) ||
        gpio_test_number(argv[3], 0, GPIO_TEST_LINE_MAX, &in) ||
        gpio_test_number(argv[4], 1, GPIO_TEST_CYCLE_MAX, &cycles) ||
        out == in)
    {
        return -RT_EINVAL;
    }

    rt_pin_mode(out, PIN_MODE_OUTPUT);
    rt_pin_mode(in, PIN_MODE_INPUT);
    rt_pin_write(out, PIN_LOW);

    for (i = 0; i < cycles; i++)
    {
        rt_pin_write(out, PIN_HIGH);
        rt_hw_us_delay(100);
        if (rt_pin_read(in) != PIN_HIGH)
        {
            errors++;
        }

        rt_pin_write(out, PIN_LOW);
        rt_hw_us_delay(100);
        if (rt_pin_read(in) != PIN_LOW)
        {
            errors++;
        }
    }

    if (errors)
    {
        rt_kprintf("FAIL gpio_test level out=%u in=%u cycles=%u errors=%u\n",
                   out, in, cycles, errors);
        return -RT_ERROR;
    }

    rt_kprintf("PASS gpio_test level out=%u in=%u cycles=%u\n", out, in, cycles);
    return 0;
}

static int gpio_test_irq(int argc, char **argv)
{
    rt_uint32_t out, in, cycles, expect = 0, i, failures = 0;
    rt_uint8_t mode;
    rt_bool_t rising, falling, high_first;
    rt_err_t err;

    if (argc != 6)
    {
        rt_kprintf("usage: gpio_test irq <out> <in> <rising|falling|both> <cycles>\n");
        return -RT_EINVAL;
    }

    if (0 == rt_strcmp(argv[4], "rising"))
    {
        rising = RT_TRUE;
        falling = RT_FALSE;
        mode = PIN_IRQ_MODE_RISING;
        high_first = RT_FALSE;
    }
    else if (0 == rt_strcmp(argv[4], "falling"))
    {
        rising = RT_FALSE;
        falling = RT_TRUE;
        mode = PIN_IRQ_MODE_FALLING;
        high_first = RT_TRUE;
    }
    else if (0 == rt_strcmp(argv[4], "both"))
    {
        rising = RT_TRUE;
        falling = RT_TRUE;
        mode = PIN_IRQ_MODE_RISING_FALLING;
        high_first = RT_FALSE;
    }
    else
    {
        rt_kprintf("Invalid edge '%s': expected rising, falling or both\n", argv[4]);
        return -RT_EINVAL;
    }

    if (gpio_test_number(argv[2], 0, GPIO_TEST_LINE_MAX, &out) ||
        gpio_test_number(argv[3], 0, GPIO_TEST_LINE_MAX, &in) ||
        gpio_test_number(argv[5], 1, GPIO_TEST_CYCLE_MAX, &cycles) ||
        out == in)
    {
        return -RT_EINVAL;
    }

    rt_pin_mode(out, PIN_MODE_OUTPUT);
    rt_pin_mode(in, PIN_MODE_INPUT);
    /* settle the line at the level that makes the first driven edge the
     * one being counted */
    rt_pin_write(out, high_first ? PIN_HIGH : PIN_LOW);

    gpio_test_irq_count = 0;

    err = rt_pin_attach_irq(in, mode, gpio_test_irq_hdr, RT_NULL);
    if (err)
    {
        rt_kprintf("FAIL gpio_test irq: attach on %u failed (%d)\n", in, (int)err);
        return err;
    }

    err = rt_pin_irq_enable(in, PIN_IRQ_ENABLE);
    if (err)
    {
        rt_kprintf("FAIL gpio_test irq: enable on %u failed (%d)\n", in, (int)err);
        rt_pin_detach_irq(in);
        return err;
    }

    for (i = 0; i < cycles; i++)
    {
        rt_pin_write(out, PIN_HIGH);
        if (rising)
        {
            expect++;
            if (!gpio_test_wait_edges(expect))
            {
                failures++;
                break;
            }
        }

        rt_pin_write(out, PIN_LOW);
        if (falling)
        {
            expect++;
            if (!gpio_test_wait_edges(expect))
            {
                failures++;
                break;
            }
        }
    }

    rt_pin_irq_enable(in, PIN_IRQ_DISABLE);
    rt_pin_detach_irq(in);

    if (failures || gpio_test_irq_count != expect)
    {
        rt_kprintf("FAIL gpio_test irq out=%u in=%u mode=%s cycles=%u edges=%u callbacks=%u\n",
                   out, in, argv[4], cycles, expect, gpio_test_irq_count);
        return -RT_ERROR;
    }

    rt_kprintf("PASS gpio_test irq out=%u in=%u mode=%s cycles=%u edges=%u callbacks=%u\n",
               out, in, argv[4], cycles, expect, gpio_test_irq_count);
    return 0;
}

/*
 * Registration lifecycle: enable, repeated enable, mode change on a live
 * route, disable, re-enable and detach.
 */
static int gpio_test_lifecycle(int argc, char **argv)
{
    rt_uint32_t pin, failures = 0;
    rt_err_t err;

    if (argc != 3)
    {
        rt_kprintf("usage: gpio_test lifecycle <pin>\n");
        return -RT_EINVAL;
    }

    if (gpio_test_number(argv[2], 0, GPIO_TEST_LINE_MAX, &pin))
    {
        return -RT_EINVAL;
    }

    rt_pin_mode(pin, PIN_MODE_INPUT);

    err = rt_pin_attach_irq(pin, PIN_IRQ_MODE_RISING, gpio_test_irq_hdr, RT_NULL);
    if (err)
    {
        rt_kprintf("FAIL lifecycle: attach (%d)\n", (int)err);
        return err;
    }

    err = rt_pin_irq_enable(pin, PIN_IRQ_ENABLE);
    if (err)
    {
        rt_kprintf("FAIL lifecycle: enable (%d)\n", (int)err);
        failures++;
    }

    err = rt_pin_irq_enable(pin, PIN_IRQ_ENABLE);
    if (err)
    {
        rt_kprintf("FAIL lifecycle: repeated enable is not idempotent (%d)\n", (int)err);
        failures++;
    }

    err = rt_pin_attach_irq(pin, PIN_IRQ_MODE_FALLING, gpio_test_irq_hdr, RT_NULL);
    if (err != -RT_EBUSY)
    {
        rt_kprintf("FAIL lifecycle: mode change on a live route returned %d, expected %d\n",
                   (int)err, (int)-RT_EBUSY);
        failures++;
    }

    err = rt_pin_irq_enable(pin, PIN_IRQ_DISABLE);
    if (err)
    {
        rt_kprintf("FAIL lifecycle: disable (%d)\n", (int)err);
        failures++;
    }

    err = rt_pin_irq_enable(pin, PIN_IRQ_ENABLE);
    if (err)
    {
        rt_kprintf("FAIL lifecycle: re-enable (%d)\n", (int)err);
        failures++;
    }

    err = rt_pin_detach_irq(pin);
    if (err)
    {
        rt_kprintf("FAIL lifecycle: detach (%d)\n", (int)err);
        failures++;
    }

    if (failures)
    {
        rt_kprintf("FAIL gpio_test lifecycle pin=%u failures=%u\n", pin, failures);
        return -RT_ERROR;
    }

    rt_kprintf("PASS gpio_test lifecycle pin=%u\n", pin);
    return 0;
}

/* Both-edge interrupt aging: cycles of high/low with 1:1 callback checks. */
static int gpio_test_stress(int argc, char **argv)
{
    rt_uint32_t out, in, cycles, expect = 0, i, failures = 0;
    rt_err_t err;

    if (argc != 5)
    {
        rt_kprintf("usage: gpio_test stress <out> <in> <cycles>\n");
        return -RT_EINVAL;
    }

    if (gpio_test_number(argv[2], 0, GPIO_TEST_LINE_MAX, &out) ||
        gpio_test_number(argv[3], 0, GPIO_TEST_LINE_MAX, &in) ||
        gpio_test_number(argv[4], 1, GPIO_TEST_CYCLE_MAX, &cycles) ||
        out == in)
    {
        return -RT_EINVAL;
    }

    rt_pin_mode(out, PIN_MODE_OUTPUT);
    rt_pin_mode(in, PIN_MODE_INPUT);
    rt_pin_write(out, PIN_LOW);

    gpio_test_irq_count = 0;

    err = rt_pin_attach_irq(in, PIN_IRQ_MODE_RISING_FALLING,
                            gpio_test_irq_hdr, RT_NULL);
    if (err)
    {
        rt_kprintf("FAIL gpio_test stress: attach on %u failed (%d)\n", in, (int)err);
        return err;
    }

    err = rt_pin_irq_enable(in, PIN_IRQ_ENABLE);
    if (err)
    {
        rt_kprintf("FAIL gpio_test stress: enable on %u failed (%d)\n", in, (int)err);
        rt_pin_detach_irq(in);
        return err;
    }

    for (i = 0; i < cycles; i++)
    {
        rt_pin_write(out, PIN_HIGH);
        expect++;
        if (!gpio_test_wait_edges(expect))
        {
            failures++;
            break;
        }

        rt_pin_write(out, PIN_LOW);
        expect++;
        if (!gpio_test_wait_edges(expect))
        {
            failures++;
            break;
        }

        if ((i + 1) % GPIO_TEST_PROGRESS == 0)
        {
            rt_kprintf("gpio_test stress: %u/%u cycles, callbacks=%u\n",
                       i + 1, cycles, gpio_test_irq_count);
        }
    }

    rt_pin_irq_enable(in, PIN_IRQ_DISABLE);
    rt_pin_detach_irq(in);

    if (failures || gpio_test_irq_count != expect)
    {
        rt_kprintf("FAIL gpio_test stress out=%u in=%u cycles=%u edges=%u callbacks=%u\n",
                   out, in, cycles, expect, gpio_test_irq_count);
        return -RT_ERROR;
    }

    rt_kprintf("PASS gpio_test stress out=%u in=%u cycles=%u edges=%u callbacks=%u\n",
               out, in, cycles, expect, gpio_test_irq_count);
    return 0;
}

static int gpio_test(int argc, char **argv)
{
    if (argc < 2)
    {
        goto _usage;
    }

    if (0 == rt_strcmp(argv[1], "level"))
    {
        return gpio_test_level(argc, argv);
    }
    else if (0 == rt_strcmp(argv[1], "irq"))
    {
        return gpio_test_irq(argc, argv);
    }
    else if (0 == rt_strcmp(argv[1], "lifecycle"))
    {
        return gpio_test_lifecycle(argc, argv);
    }
    else if (0 == rt_strcmp(argv[1], "stress"))
    {
        return gpio_test_stress(argc, argv);
    }

_usage:
    rt_kprintf("usage: gpio_test <command>\n"
               "       level     <out> <in> <cycles>                       level loopback\n"
               "       irq       <out> <in> <rising|falling|both> <cycles> edge count check\n"
               "       lifecycle <pin>                                     route lifecycle\n"
               "       stress    <out> <in> <cycles>                       both-edge aging\n"
               "       <out> and <in> must be shorted and muxed to GPIO.\n");
    return -RT_EINVAL;
}

MSH_CMD_EXPORT(gpio_test, K3 GPIO level IRQ lifecycle stress test);

#endif /* BSP_USING_GPIO_TEST && RT_USING_FINSH && FINSH_USING_MSH */
