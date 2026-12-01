/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 hardware spinlock provider.
 *
 * One lock is one 32-bit word at 0x0 + 4 * id: reading the word claims it and
 * returns 0 on success, writing 0 releases it. The window and the SSTAT lock
 * count are validated at probe; a block that fails the check stays unregistered
 * and every operation on it fails.
 */
#include <rthw.h>
#include <rtthread.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/ofw_io.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>

#include "hwspinlock-k3.h"

#define DBG_TAG "hwspinlock.k3"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

/* Register offsets of the K3 lock block. */
#define K3_HWSPINLOCK_LOCK      0x00u   /* one 32-bit word per lock, at 4 * id */
#define K3_HWSPINLOCK_SSTAT     0x104u  /* number of implemented locks */

/* Value a lock word read returns when the lock was taken, and the release value. */
#define K3_HWSPINLOCK_NOTTAKEN  0u

/*
 * Smallest register window accepted at probe: SSTAT is a 32-bit word, so the
 * window must cover SSTAT through SSTAT + 4.
 */
#define K3_HWSPINLOCK_WINDOW_MIN (K3_HWSPINLOCK_SSTAT + 4u)

/*
 * Upper bound accepted for the lock count. A count above this is rejected
 * before the block is registered.
 */
#define K3_HWSPINLOCK_MAX       64u

/* The registered block. Both fields are set once, by the probe. */
static void        *k3_hwspinlock_base;
static rt_uint32_t  k3_hwspinlock_num;

/* The lock word, addressed as a volatile lvalue so both accesses reach it. */
rt_inline volatile rt_uint32_t *k3_hwspinlock_word(rt_uint32_t id)
{
    return (volatile rt_uint32_t *)((rt_uint8_t *)k3_hwspinlock_base +
                                    K3_HWSPINLOCK_LOCK + 4u * id);
}

/* Order the claim read before the protected accesses, the release store after them. */
rt_inline void k3_hwspinlock_barrier(void)
{
    __asm__ volatile("fence iorw, iorw" : : : "memory");
}

rt_inline rt_bool_t k3_hwspinlock_id_valid(rt_uint32_t id)
{
    return k3_hwspinlock_base != RT_NULL && id < k3_hwspinlock_num;
}

rt_uint32_t k3_hwspinlock_count(void)
{
    return k3_hwspinlock_num;
}

rt_err_t k3_hwspinlock_trylock(rt_uint32_t id)
{
    rt_uint32_t taken;

    if (!k3_hwspinlock_id_valid(id))
    {
        return -RT_EINVAL;
    }

    /* The load is the claim; a single attempt is made and it does not wait. */
    taken = *k3_hwspinlock_word(id);

    if (taken != K3_HWSPINLOCK_NOTTAKEN)
    {
        return -RT_EBUSY;
    }

    k3_hwspinlock_barrier();

    return RT_EOK;
}

rt_err_t k3_hwspinlock_unlock(rt_uint32_t id)
{
    if (!k3_hwspinlock_id_valid(id))
    {
        return -RT_EINVAL;
    }

    /* The protected accesses precede the store that makes the lock available. */
    k3_hwspinlock_barrier();

    *k3_hwspinlock_word(id) = K3_HWSPINLOCK_NOTTAKEN;

    return RT_EOK;
}

static rt_err_t k3_hwspinlock_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    rt_uint64_t size;
    rt_uint32_t num;
    rt_err_t err;
    void *base;

    /* The provider has one block; a second matching node is refused. */
    if (k3_hwspinlock_base != RT_NULL)
    {
        LOG_E("block already registered, node ignored");

        return -RT_EBUSY;
    }

    base = rt_dm_dev_iomap(dev, 0);
    if (!base)
    {
        return -RT_EIO;
    }

    err = rt_dm_dev_get_address(dev, 0, RT_NULL, &size);
    if (err != RT_EOK || size < K3_HWSPINLOCK_WINDOW_MIN)
    {
        LOG_E("reg window smaller than %u, block not registered",
              K3_HWSPINLOCK_WINDOW_MIN);
        rt_iounmap(base);

        return -RT_EIO;
    }

    num = HWREG32((rt_uint8_t *)base + K3_HWSPINLOCK_SSTAT);

    if (num == 0u || num > K3_HWSPINLOCK_MAX)
    {
        LOG_E("lock count %u is not usable, block not registered", num);
        rt_iounmap(base);

        return -RT_EIO;
    }

    k3_hwspinlock_base = base;
    k3_hwspinlock_num  = num;

    LOG_I("%u locks registered", num);

    return RT_EOK;
}

static rt_err_t k3_hwspinlock_remove(struct rt_platform_device *pdev)
{
    /* The block is registered once and is kept; there is no unregister path. */
    RT_UNUSED(pdev);

    LOG_W("hwspinlock-k3 cannot be removed, the block stays registered");

    return -RT_ENOSYS;
}

static const struct rt_ofw_node_id k3_hwspinlock_ids[] =
{
    { .compatible = "spacemit,hwspinlock" },
    { /* sentinel */ }
};

static struct rt_platform_driver k3_hwspinlock_driver =
{
    .name   = "hwspinlock-k3",
    .ids    = k3_hwspinlock_ids,
    .probe  = k3_hwspinlock_probe,
    .remove = k3_hwspinlock_remove,
};

static int k3_hwspinlock_driver_register(void)
{
    return rt_platform_driver_register(&k3_hwspinlock_driver);
}

INIT_SUBSYS_EXPORT(k3_hwspinlock_driver_register);
#if defined(RT_USING_FINSH) && defined(FINSH_USING_MSH) && defined(BSP_USING_HWSPINLOCK)

#include <stdlib.h>

/*
 * Refuse an id that is not a decimal number or that the registered block does
 * not implement. The block count is the probe result: a provider that refused
 * its node has count 0 and every command then fails.
 */
static rt_err_t k3_hwspinlock_cmd_id(const char *arg, rt_uint32_t *id)
{
    rt_uint32_t num = k3_hwspinlock_count();
    char *end;
    unsigned long value;

    if (num == 0u)
    {
        rt_kprintf("hwspinlock: block not registered, no lock is usable\n");

        return -RT_ENOSYS;
    }

    if (arg == RT_NULL || *arg == '\0')
    {
        rt_kprintf("hwspinlock: invalid id, expected 0..%u\n", num - 1u);

        return -RT_EINVAL;
    }

    value = strtoul(arg, &end, 10);

    if (*end != '\0' || value >= (unsigned long)num)
    {
        rt_kprintf("hwspinlock: invalid id '%s', expected 0..%u\n", arg, num - 1u);

        return -RT_EINVAL;
    }

    *id = (rt_uint32_t)value;

    return RT_EOK;
}

static rt_err_t k3_hwspinlock_cmd_trylock(int argc, char **argv)
{
    rt_uint32_t id;
    rt_err_t err;

    if (argc != 3)
    {
        return -RT_EINVAL;
    }

    err = k3_hwspinlock_cmd_id(argv[2], &id);

    if (err != RT_EOK)
    {
        return err;
    }

    err = k3_hwspinlock_trylock(id);

    if (err == RT_EOK)
    {
        rt_kprintf("hwspinlock: id %u claimed\n", id);
    }
    else if (err == -RT_EBUSY)
    {
        rt_kprintf("hwspinlock: id %u is held elsewhere\n", id);
    }
    else
    {
        rt_kprintf("hwspinlock: id %u, k3_hwspinlock_trylock() returned %d\n",
                   id, (int)err);
    }

    return err;
}

static rt_err_t k3_hwspinlock_cmd_unlock(int argc, char **argv)
{
    rt_uint32_t id;
    rt_err_t err;

    if (argc != 3)
    {
        return -RT_EINVAL;
    }

    err = k3_hwspinlock_cmd_id(argv[2], &id);

    if (err != RT_EOK)
    {
        return err;
    }

    err = k3_hwspinlock_unlock(id);

    if (err == RT_EOK)
    {
        rt_kprintf("hwspinlock: id %u released\n", id);
    }
    else
    {
        rt_kprintf("hwspinlock: id %u, k3_hwspinlock_unlock() returned %d\n",
                   id, (int)err);
    }

    return err;
}

static void k3_hwspinlock_cmd_usage(void)
{
    rt_kprintf("usage: hwspinlock trylock <id>\n"
               "       hwspinlock unlock <id>\n"
               "       id 0..count-1 of the registered block\n");
}

static int hwspinlock(int argc, char **argv)
{
    rt_err_t ret;

    if (argc < 2)
    {
        k3_hwspinlock_cmd_usage();

        return -RT_EINVAL;
    }

    if (rt_strcmp(argv[1], "trylock") == 0)
    {
        ret = k3_hwspinlock_cmd_trylock(argc, argv);
    }
    else if (rt_strcmp(argv[1], "unlock") == 0)
    {
        ret = k3_hwspinlock_cmd_unlock(argc, argv);
    }
    else
    {
        rt_kprintf("hwspinlock: unknown subcommand '%s'\n", argv[1]);
        k3_hwspinlock_cmd_usage();

        return -RT_EINVAL;
    }

    if (ret == -RT_EINVAL)
    {
        k3_hwspinlock_cmd_usage();
    }

    /* The MSH entry point reports an int, the subcommands an rt_err_t. */
    return (int)ret;
}
MSH_CMD_EXPORT(hwspinlock, hwspinlock simple cmd);

#endif /* RT_USING_FINSH && FINSH_USING_MSH && BSP_USING_HWSPINLOCK */
