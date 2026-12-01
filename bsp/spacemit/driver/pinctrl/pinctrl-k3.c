/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 pin controller - RT-Thread DM/OFW pinctrl provider.
 *
 * The provider applies pin configuration from group nodes and their pin child
 * nodes. Supported properties are pinmux, bias-pull-up, bias-pull-down,
 * bias-disable, drive-strength and power-source.
 */
#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/ofw_io.h>
#include <drivers/dev_pin.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/syscon.h>

#include "hwspinlock-k3.h"
#include "pinctrl-k3.h"

#define DBG_TAG "pinctrl.k3"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

/* ------------------------------------------------------------------ */
/* K3 pad numbering and "pinmux" cell packing                         */
/* ------------------------------------------------------------------ */
#define K3_PAD_OFFSET_GAP   130u        /* pads above 130 skip two MFPR words */
#define K3_PINMUX_PAD_SHIFT 16
#define K3_PINMUX_FUNC_MASK 0xffffu

/* ------------------------------------------------------------------ */
/* K3 IO power domain and APBC secure access                          */
/* ------------------------------------------------------------------ */
#define K3_IO_PD_V18EN      (1u << 2)   /* 1.8V rail enable of the domain    */
#define K3_APBC_ASFAR       0x00u       /* AIB secure access, first key      */
#define K3_APBC_ASSAR       0x04u       /* AIB secure access, second key     */
#define K3_APBC_ASFAR_AKEY  0xbaba
#define K3_APBC_ASSAR_AKEY  0xeb10

#define K3_ARRAY_SIZE(a)    (sizeof(a) / sizeof((a)[0]))

/* One trylock attempt per millisecond, up to 100 ms of waiting. */
#define K3_PINCTRL_HWSPIN_ATTEMPTS  100u

/* ------------------------------------------------------------------ */
/* Per-instance state                                                  */
/* ------------------------------------------------------------------ */
struct k3_pinctrl
{
    struct rt_device_pin pin;       /* bound to the OFW node by probe()  */
    void                *regs;      /* mapped MFPR block                 */
    rt_uint64_t          reg_size;  /* size of that mapping              */
    void                *io_pd;     /* mapped IO power domain registers  */
    rt_uint64_t          io_pd_size;
    struct rt_syscon    *apbc;      /* APBC secure access window (syscon) */
    rt_uint32_t          apbc_offset;
    rt_uint32_t          lock_mfpr; /* hwspinlock ids from "hwlocks"     */
    rt_uint32_t          lock_io_pd;
    struct rt_spinlock   lock;      /* serializes MFPR read-modify-write */
};

#define to_k3_pinctrl(d)    rt_container_of(d, struct k3_pinctrl, pin.parent)

/*
 * K3 IO rail of a pad, some pads have a fixed 1.8V rail, the GPIO/MMC/QSPI banks are
 * fed by a board rail which the device tree has to declare with power-source.
 */
enum
{
    K3_IO_FIXED_1V8 = 0,
    K3_IO_EXTERNAL,
    K3_IO_UNKNOWN,
};

static rt_uint8_t k3_pad_io_rail(rt_uint32_t pad)
{
    if (pad <= 41u)
    {
        return K3_IO_EXTERNAL;      /* GPIO1 / GPIO2 banks            */
    }
    if (pad <= 75u)
    {
        return K3_IO_FIXED_1V8;
    }
    if (pad <= 127u)
    {
        return K3_IO_EXTERNAL;      /* GPIO3 / GPIO4 banks            */
    }
    if (pad <= 131u)
    {
        return K3_IO_FIXED_1V8;     /* EMMC D0..D2                    */
    }
    if (pad <= 144u)
    {
        return K3_IO_EXTERNAL;      /* MMC1 / QSPI                    */
    }
    if (pad <= 152u)
    {
        return K3_IO_FIXED_1V8;     /* PMIC / PWR_SSP                 */
    }
    return K3_IO_UNKNOWN;           /* EMMC: no vendor rail data      */
}

/*
 * K3 IO power domain register of a pad. Only pads with an external
 * rail have a domain entry, so RT_FALSE means "no domain to program".
 */
static rt_bool_t k3_pad_io_pd_offset(rt_uint32_t pad, rt_uint32_t *out_offset)
{
    if (pad <= 20u)
    {
        *out_offset = 0x04u;        /* GPIO1                          */
    }
    else if (pad <= 41u)
    {
        *out_offset = 0x0cu;        /* GPIO2                          */
    }
    else if (pad >= 76u && pad <= 98u)
    {
        *out_offset = 0x20u;        /* GPIO4                          */
    }
    else if (pad >= 99u && pad <= 127u)
    {
        *out_offset = 0x10u;        /* GPIO5                          */
    }
    else if (pad >= 132u && pad <= 137u)
    {
        *out_offset = 0x1cu;        /* MMC1                           */
    }
    else if (pad >= 138u && pad <= 144u)
    {
        *out_offset = 0x2cu;        /* QSPI                           */
    }
    else
    {
        return RT_FALSE;
    }

    return RT_TRUE;
}

/* Vendor drive strength tables: MFPR step -> output current */
struct k3_ds_step
{
    rt_uint8_t val;
    rt_uint8_t mA;
};

static const struct k3_ds_step k3_ds_1v8_tbl[] =
{
    { 0, 2 }, { 1, 4 }, { 2, 6 }, { 3, 7 }, { 4, 9 }, { 5, 11 }, { 6, 13 },
    { 7, 14 }, { 8, 21 }, { 9, 23 }, { 10, 25 }, { 11, 26 }, { 12, 28 },
    { 13, 30 }, { 14, 31 }, { 15, 33 },
};

static const struct k3_ds_step k3_ds_3v3_tbl[] =
{
    { 0, 3 }, { 1, 5 }, { 2, 7 }, { 3, 9 }, { 4, 11 }, { 5, 13 }, { 6, 15 },
    { 7, 17 }, { 8, 25 }, { 9, 27 }, { 10, 29 }, { 11, 31 }, { 12, 33 },
    { 13, 35 }, { 14, 37 }, { 15, 38 },
};

/*
 * Parsed description of one conf (group) node. Pad independent parts only:
 * the drive field depends on the rail of each pad and is computed per pad.
 */
struct k3_conf
{
    rt_uint32_t bias;       /* MFPR bias bits of the group               */
    rt_uint32_t drive_mA;   /* drive-strength property, in mA            */
    rt_uint32_t power_mV;   /* power-source property, 0 when absent      */
    rt_bool_t   has_bias;   /* group carries a bias* property            */
    rt_bool_t   has_drive;  /* group carries drive-strength              */
};

/*
 * Translate a K3 PAD number into its MFPR word offset, both bounds checked
 * against the pin table and against the mapped reg region.
 */
static rt_err_t k3_pinctrl_pad_offset(struct k3_pinctrl *pctl, rt_uint32_t pad,
                                      rt_uint32_t *out_offset)
{
    rt_uint32_t offset;

    if (pad > K3_PAD_MAX)
    {
        LOG_E("pad %u out of range (max %u)", pad, K3_PAD_MAX);
        return -RT_EINVAL;
    }

    offset = (pad > K3_PAD_OFFSET_GAP ? pad + 2u : pad) << 2;

    if ((rt_uint64_t)offset + sizeof(rt_uint32_t) > pctl->reg_size)
    {
        LOG_E("pad %u offset 0x%x outside of the mapped MFPR region (%u bytes)",
              pad, offset, (rt_uint32_t)pctl->reg_size);
        return -RT_EINVAL;
    }

    *out_offset = offset;
    return RT_EOK;
}

static rt_err_t k3_pinctrl_drive_field(rt_uint32_t pad, const struct k3_conf *conf,
                                       rt_uint32_t *out_field)
{
    const struct k3_ds_step *tbl;
    rt_size_t nr, i;

    switch (k3_pad_io_rail(pad))
    {
    case K3_IO_FIXED_1V8:
        tbl = k3_ds_1v8_tbl;
        nr  = K3_ARRAY_SIZE(k3_ds_1v8_tbl);
        break;

    case K3_IO_EXTERNAL:
        if (conf->power_mV == K3_POWER_1V8)
        {
            tbl = k3_ds_1v8_tbl;
            nr  = K3_ARRAY_SIZE(k3_ds_1v8_tbl);
        }
        else if (conf->power_mV == K3_POWER_3V3)
        {
            tbl = k3_ds_3v3_tbl;
            nr  = K3_ARRAY_SIZE(k3_ds_3v3_tbl);
        }
        else
        {
            LOG_E("pad %u has an external IO rail and needs power-source = <%u> or <%u>",
                  pad, K3_POWER_1V8, K3_POWER_3V3);
            return -RT_EINVAL;
        }
        break;

    default:
        LOG_E("pad %u has no known IO rail, drive-strength is not supported", pad);
        return -RT_ENOSYS;
    }

    for (i = 0; i < nr; i++)
    {
        if (conf->drive_mA <= tbl[i].mA)
        {
            break;
        }
    }

    if (i == nr)
    {
        i = nr - 1;     /* clamp to the strongest step, as the vendor driver */
    }

    *out_field = (rt_uint32_t)tbl[i].val << K3_MFPR_DRIVE_SHIFT;
    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* Register access shared with the shell test                         */
/* ------------------------------------------------------------------ */
static rt_err_t k3_pinctrl_hwspin_lock(rt_uint32_t id);

/* Instance bound to the "spacemit,k3-pinctrl" node, RT_NULL when not probed. */
static struct k3_pinctrl *k3_pinctrl_instance(void)
{
    struct rt_ofw_node *np;
    struct rt_device_pin *pin;

    np = rt_ofw_find_node_by_compatible(RT_NULL, "spacemit,k3-pinctrl");
    if (!np)
    {
        return RT_NULL;
    }

    pin = rt_ofw_data(np);
    rt_ofw_node_put(np);

    return pin ? to_k3_pinctrl(&pin->parent) : RT_NULL;
}

rt_err_t k3_pinctrl_pad_read(rt_uint32_t pad, rt_uint32_t *out_value)
{
    struct k3_pinctrl *pctl = k3_pinctrl_instance();
    rt_uint32_t offset;
    rt_base_t level;
    rt_err_t err;

    if (!pctl)
    {
        return -RT_ENOSYS;
    }

    err = k3_pinctrl_pad_offset(pctl, pad, &offset);
    if (err)
    {
        return err;
    }

    level = rt_spin_lock_irqsave(&pctl->lock);
    *out_value = HWREG32((rt_uint8_t *)pctl->regs + offset);
    rt_spin_unlock_irqrestore(&pctl->lock, level);

    return RT_EOK;
}

rt_err_t k3_pinctrl_pad_update(rt_uint32_t pad, rt_uint32_t mask, rt_uint32_t value)
{
    struct k3_pinctrl *pctl = k3_pinctrl_instance();
    rt_uint32_t offset, raw;
    rt_base_t level;
    rt_err_t err;

    if (!pctl)
    {
        return -RT_ENOSYS;
    }

    err = k3_pinctrl_pad_offset(pctl, pad, &offset);
    if (err)
    {
        return err;
    }

    /* the read-modify-write keeps the fields outside @mask */
    err = k3_pinctrl_hwspin_lock(pctl->lock_mfpr);
    if (err)
    {
        return err;
    }

    level = rt_spin_lock_irqsave(&pctl->lock);
    raw  = HWREG32((rt_uint8_t *)pctl->regs + offset);
    raw &= ~mask;
    raw |= value & mask;
    HWREG32((rt_uint8_t *)pctl->regs + offset) = raw;
    rt_spin_unlock_irqrestore(&pctl->lock, level);

    return k3_hwspinlock_unlock(pctl->lock_mfpr);
}

rt_err_t k3_pinctrl_drive_step(rt_uint32_t mA, rt_uint32_t power_mV,
                               rt_uint32_t *out_step)
{
    const struct k3_ds_step *tbl;
    rt_size_t nr, i;

    if (power_mV == K3_POWER_1V8)
    {
        tbl = k3_ds_1v8_tbl;
        nr  = K3_ARRAY_SIZE(k3_ds_1v8_tbl);
    }
    else if (power_mV == K3_POWER_3V3)
    {
        tbl = k3_ds_3v3_tbl;
        nr  = K3_ARRAY_SIZE(k3_ds_3v3_tbl);
    }
    else
    {
        return -RT_EINVAL;
    }

    for (i = 0; i < nr; i++)
    {
        if (tbl[i].mA == mA)
        {
            *out_step = tbl[i].val;
            return RT_EOK;
        }
    }

    return -RT_EINVAL;
}

/* ------------------------------------------------------------------ */
/* Pin node parsing                                                   */
/* ------------------------------------------------------------------ */

/*
 * Parse the pin configuration properties of a pin node ("uart0-0-pins"):
 * bias-*, drive-strength (mA) and power-source (mV). Nothing is written here,
 * the result is used by k3_pinctrl_walk_pins().
 */
static rt_err_t k3_pinctrl_parse_conf(struct rt_ofw_node *np, struct k3_conf *conf)
{
    rt_uint32_t value;
    rt_bool_t up, down, disable;
    rt_size_t i;

    up      = rt_ofw_prop_read_bool(np, "bias-pull-up");
    down    = rt_ofw_prop_read_bool(np, "bias-pull-down");
    disable = rt_ofw_prop_read_bool(np, "bias-disable");

    if ((up ? 1 : 0) + (down ? 1 : 0) + (disable ? 1 : 0) > 1)
    {
        LOG_E("%s: conflicting bias properties", rt_ofw_node_name(np));
        return -RT_EINVAL;
    }

    if (up)
    {
        conf->has_bias = RT_TRUE;
        conf->bias     = K3_MFPR_PULL_EN | K3_MFPR_PULLUP;

        /* gives "bias-pull-up" the default argument 1 */
        value = 0;
        if (rt_ofw_prop_read_u32(np, "bias-pull-up", &value) != RT_EOK)
        {
            value = 1;
        }

        if (value == 1u)
        {
            conf->bias |= K3_MFPR_STRONG_PULL;
        }
    }
    else if (down)
    {
        conf->has_bias = RT_TRUE;
        conf->bias     = K3_MFPR_PULL_EN | K3_MFPR_PULLDOWN;
    }
    else if (disable)
    {
        conf->has_bias = RT_TRUE;
        conf->bias     = 0;     /* bias disabled */
    }

    value = 0;
    if (rt_ofw_prop_read_u32(np, "drive-strength", &value) == RT_EOK)
    {
        if (value == 0u)
        {
            LOG_E("%s: drive-strength must not be 0", rt_ofw_node_name(np));
            return -RT_EINVAL;
        }

        conf->has_drive = RT_TRUE;
        conf->drive_mA  = value;
    }

    value = 0;
    if (rt_ofw_prop_read_u32(np, "power-source", &value) == RT_EOK)
    {
        if (value != K3_POWER_1V8 && value != K3_POWER_3V3)
        {
            LOG_E("%s: unsupported power-source <%u>", rt_ofw_node_name(np), value);
            return -RT_EINVAL;
        }

        conf->power_mV = value;
    }

    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* Group programming                                                  */
/* ------------------------------------------------------------------ */

/*
 * Take the hwspinlock @id with a bounded wait: one trylock attempt per
 * millisecond. Returns RT_EOK, -RT_EBUSY when the lock stays held for the
 * whole wait, or the trylock error when the provider is not usable.
 */
static rt_err_t k3_pinctrl_hwspin_lock(rt_uint32_t id)
{
    rt_uint32_t attempt;

    for (attempt = 0; attempt < K3_PINCTRL_HWSPIN_ATTEMPTS; attempt++)
    {
        rt_err_t err = k3_hwspinlock_trylock(id);

        if (err == RT_EOK)
        {
            return RT_EOK;
        }

        if (err != -RT_EBUSY)
        {
            return err;
        }

        rt_thread_mdelay(1);
    }

    return -RT_EBUSY;
}

static void k3_io_pd_write(struct k3_pinctrl *pctl, rt_uint32_t pd_offset, rt_uint32_t value)
{
    rt_uint32_t *pd = (rt_uint32_t *)((rt_uint8_t *)pctl->io_pd + pd_offset);

    rt_syscon_write(pctl->apbc, pctl->apbc_offset + K3_APBC_ASFAR, K3_APBC_ASFAR_AKEY);
    rt_syscon_write(pctl->apbc, pctl->apbc_offset + K3_APBC_ASSAR, K3_APBC_ASSAR_AKEY);

    /* order the key writes before the single protected access */
    __asm__ volatile("fence iorw, iorw" : : : "memory");

    HWREG32(pd) = value;
}

/*
 * Validate (and, when commit is set, program) the IO power domain of one pad of
 * a pin node that declares power-source.
 */
static rt_err_t k3_io_pd_apply(struct k3_pinctrl *pctl, struct rt_ofw_node *np,
                               rt_uint32_t pd_offset, rt_uint32_t power_mV)
{
    rt_uint32_t value;
    rt_base_t level;
    rt_err_t err;

    if (!pctl->io_pd)
    {
        LOG_E("%s: IO power domain needs the second reg of the pinctrl node",
              rt_ofw_node_name(np));
        return -RT_ENOSYS;
    }

    if (!pctl->apbc)
    {
        LOG_E("%s: IO power domain needs 'spacemit,apbc = <xxxxx>'",
              rt_ofw_node_name(np));
        return -RT_ENOSYS;
    }

    if ((rt_uint64_t)pd_offset + sizeof(rt_uint32_t) > pctl->io_pd_size)
    {
        LOG_E("IO power domain offset 0x%x outside of the mapped region (%u bytes)",
              pd_offset, (rt_uint32_t)pctl->io_pd_size);
        return -RT_EINVAL;
    }

    /* the 1.8V rail sets V18EN, the 3.3V rail leaves it clear */
    value = power_mV == K3_POWER_1V8 ? K3_IO_PD_V18EN : 0;

    /*
     * The unlock keys and the protected write are one critical section:
     * the keys are shared state and only one protected access is allowed
     * after them, so the section runs under the IO power domain hwspinlock.
     */
    err = k3_pinctrl_hwspin_lock(pctl->lock_io_pd);
    if (err)
    {
        LOG_E("%s: io power domain hwspinlock %u not taken (%d)",
              rt_ofw_node_name(np), pctl->lock_io_pd, (int)err);
        return err;
    }

    level = rt_spin_lock_irqsave(&pctl->lock);
    k3_io_pd_write(pctl, pd_offset, value);
    rt_spin_unlock_irqrestore(&pctl->lock, level);

    err = k3_hwspinlock_unlock(pctl->lock_io_pd);
    if (err)
    {
        LOG_E("io power domain hwspinlock %u release failed (%d)",
              pctl->lock_io_pd, (int)err);
        return err;
    }

    return RT_EOK;
}

static rt_err_t k3_pinctrl_walk_pins(struct k3_pinctrl *pctl, struct rt_ofw_node *np,
                                     const struct k3_conf *conf)
{
    struct rt_ofw_prop *prop;
    const fdt32_t *cell = RT_NULL;
    rt_ssize_t length = 0;
    rt_uint32_t packed, pad, mux, offset, drive, pd_offset;
    rt_err_t err;

    prop = rt_ofw_get_prop(np, "pinmux", &length);

    if (!prop || length <= 0 || (length % (rt_ssize_t)sizeof(rt_uint32_t)))
    {
        LOG_E("%s: missing or malformed pinmux property", rt_ofw_node_name(np));
        return -RT_EINVAL;
    }

    while ((cell = rt_ofw_prop_next_u32(prop, cell, &packed)))
    {
        pad = packed >> K3_PINMUX_PAD_SHIFT;
        mux = packed & K3_PINMUX_FUNC_MASK;

        if (k3_pinctrl_pad_offset(pctl, pad, &offset) != RT_EOK)
        {
            return -RT_EINVAL;
        }

        if (mux > K3_MFPR_MUX_MASK)
        {
            LOG_E("%s: mux value 0x%x of pad %u does not fit into the MFPR mux field",
                  rt_ofw_node_name(np), mux, pad);
            return -RT_EINVAL;
        }

        drive = 0;
        if (conf->has_drive && k3_pinctrl_drive_field(pad, conf, &drive) != RT_EOK)
        {
            return -RT_EINVAL;
        }

        if (conf->power_mV && k3_pad_io_pd_offset(pad, &pd_offset))
        {
            err = k3_io_pd_apply(pctl, np, pd_offset, conf->power_mV);
            if (err)
            {
                return err;
            }
        }

        /*
         * A pin node that carries a pin configuration property is written as
         * (mux | bias | drive). A mux-only pin node updates the mux field
         * alone and keeps the other bits.
         */
        {
            rt_uint32_t *reg = (rt_uint32_t *)((rt_uint8_t *)pctl->regs + offset);
            rt_uint32_t value;
            rt_base_t level;
            rt_bool_t rmw = !conf->has_bias && !conf->has_drive;

            if (rmw)
            {
                /*
                 * Keeping the other fields makes this update a
                 * read-modify-write: take the MFPR hwspinlock first.
                 */
                err = k3_pinctrl_hwspin_lock(pctl->lock_mfpr);
                if (err)
                {
                    LOG_E("%s: MFPR hwspinlock %u not taken (%d)",
                          rt_ofw_node_name(np), pctl->lock_mfpr, (int)err);
                    return err;
                }
            }

            level = rt_spin_lock_irqsave(&pctl->lock);

            if (rmw)
            {
                value  = HWREG32(reg) & ~K3_MFPR_MUX_MASK;
                value |= mux;
            }
            else
            {
                value = mux | conf->bias | drive;
            }

            HWREG32(reg) = value;
            rt_spin_unlock_irqrestore(&pctl->lock, level);

            if (rmw)
            {
                err = k3_hwspinlock_unlock(pctl->lock_mfpr);
                if (err)
                {
                    LOG_E("%s: MFPR hwspinlock %u release failed (%d)",
                          rt_ofw_node_name(np), pctl->lock_mfpr, (int)err);
                    return err;
                }
            }
        }

        LOG_D("pad %u (offset 0x%x) mux %u, bias 0x%x, drive 0x%x",
              pad, offset, mux, conf->bias, drive);
    }

    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* Pinctrl framework entry point                                      */
/* ------------------------------------------------------------------ */
/*
 * Apply one pin node ("uart0-0-pins"): it carries the pads of the group in
 * "pinmux" and the configuration properties (bias*, drive-strength,
 * power-source) shared by those pads.
 */
static rt_err_t k3_pinctrl_apply_pin_node(struct k3_pinctrl *pctl, struct rt_ofw_node *pin_np)
{
    struct k3_conf conf;
    rt_err_t err;

    rt_memset(&conf, 0, sizeof(conf));

    err = k3_pinctrl_parse_conf(pin_np, &conf);
    if (err)
    {
        return err;
    }

    return k3_pinctrl_walk_pins(pctl, pin_np, &conf);
}

/*
 * Apply the conf node the framework resolved from a consumer's "pinctrl-N":
 * it is the group node whose children are the pin nodes to program.
 */
static rt_err_t k3_pinctrl_apply_group(struct k3_pinctrl *pctl, struct rt_ofw_node *group_np)
{
    struct rt_ofw_node *pin_np;
    rt_err_t err;

    rt_ofw_foreach_available_child_node(group_np, pin_np)
    {
        err = k3_pinctrl_apply_pin_node(pctl, pin_np);
        if (err)
        {
            return err;
        }
    }

    return RT_EOK;
}

static rt_err_t k3_pinctrl_confs_apply(struct rt_device *device, void *fw_conf_np)
{
    struct k3_pinctrl *pctl = to_k3_pinctrl(device);
    struct rt_ofw_node *conf_np = fw_conf_np;
    rt_err_t err;

    if (!conf_np)
    {
        return -RT_EINVAL;
    }

    err = k3_pinctrl_apply_group(pctl, conf_np);
    if (err == RT_EOK)
    {
        LOG_I("%s applied", rt_ofw_node_name(conf_np));
    }

    return err;
}

static const struct rt_pin_ops k3_pinctrl_pin_ops =
{
    .pin_ctrl_confs_apply = k3_pinctrl_confs_apply,
};

/* ------------------------------------------------------------------ */
/* DM platform driver                                                 */
/* ------------------------------------------------------------------ */
static rt_err_t k3_pinctrl_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct rt_ofw_node *np = dev->ofw_node;
    struct k3_pinctrl *pctl;
    rt_uint64_t size = 0;
    rt_err_t err;

    pctl = rt_calloc(1, sizeof(*pctl));
    if (!pctl)
    {
        return -RT_ENOMEM;
    }

    pctl->regs = rt_dm_dev_iomap(dev, 0);
    if (!pctl->regs)
    {
        err = -RT_EIO;
        goto _free;
    }

    err = rt_dm_dev_get_address(dev, 0, RT_NULL, &pctl->reg_size);
    if (err || !pctl->reg_size)
    {
        err = -RT_EINVAL;
        goto _unmap;
    }

    /* IO power domain registers (reg index 1) */
    pctl->io_pd = rt_dm_dev_iomap(dev, 1);
    if (pctl->io_pd)
    {
        if (rt_dm_dev_get_address(dev, 1, RT_NULL, &size) != RT_EOK)
        {
            size = 0;
        }
        pctl->io_pd_size = size;
    }

    /* APBC secure access window: "spacemit,apbc = <xxxx>" */
    {
        pctl->apbc = rt_syscon_find_by_ofw_phandle(np, "spacemit,apbc");

        if (pctl->apbc)
        {
            if (rt_ofw_prop_read_u32_index(np, "spacemit,apbc", 1, &pctl->apbc_offset) != RT_EOK)
            {
                pctl->apbc_offset = 0;
            }
        }
    }

    /* hwspinlock ids: "hwlocks = <&hwspinlock MFPR>, <&hwspinlock IO_PD>" */
    {
        struct rt_ofw_cell_args args;

        err = rt_ofw_parse_phandle_cells(np, "hwlocks", "#hwlock-cells", 0, &args);
        if (err || args.args_count != 1)
        {
            LOG_E("hwlocks[0] missing or not a single cell");
            err = -RT_EINVAL;
            goto _unmap;
        }
        pctl->lock_mfpr = args.args[0];

        err = rt_ofw_parse_phandle_cells(np, "hwlocks", "#hwlock-cells", 1, &args);
        if (err || args.args_count != 1)
        {
            LOG_E("hwlocks[1] missing or not a single cell");
            err = -RT_EINVAL;
            goto _unmap;
        }
        pctl->lock_io_pd = args.args[0];
    }

    rt_spin_lock_init(&pctl->lock);
    pctl->pin.ops = &k3_pinctrl_pin_ops;

    /* Register the provider in the OFW/DM book keeping: the framework finds it
     * with rt_ofw_data(provider_np) and casts it to struct rt_device_pin *. */
    rt_dm_dev_bind_fwdata(&pctl->pin.parent, np, &pctl->pin);

    dev->user_data = pctl;

    LOG_I("K3 MFPR %u bytes, pads 0..%u, io power domain %s, APBC %s",
          (rt_uint32_t)pctl->reg_size, K3_PAD_MAX,
          pctl->io_pd ? "yes" : "no", pctl->apbc ? "yes" : "no");

    return RT_EOK;

_unmap:
    rt_iounmap(pctl->regs);
    if (pctl->io_pd)
    {
        rt_iounmap(pctl->io_pd);
    }
_free:
    rt_free(pctl);

    return err;
}

static rt_err_t k3_pinctrl_remove(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct k3_pinctrl *pctl = dev->user_data;

    if (!pctl)
    {
        return -RT_EINVAL;
    }

    dev->user_data = RT_NULL;

    rt_dm_dev_unbind_fwdata(&pctl->pin.parent, RT_NULL);

    if (pctl->io_pd)
    {
        rt_iounmap(pctl->io_pd);
    }
    rt_iounmap(pctl->regs);
    rt_free(pctl);

    return RT_EOK;
}

static const struct rt_ofw_node_id k3_pinctrl_ids[] =
{
    { .compatible = "spacemit,k3-pinctrl" },
    { /* sentinel */ }
};

static struct rt_platform_driver k3_pinctrl_driver =
{
    .name   = "pinctrl-k3",
    .ids    = k3_pinctrl_ids,
    .probe  = k3_pinctrl_probe,
    .remove = k3_pinctrl_remove,
};

static int k3_pinctrl_driver_register(void)
{
    rt_platform_driver_register(&k3_pinctrl_driver);

    return 0;
}

INIT_SUBSYS_EXPORT(k3_pinctrl_driver_register);

/* ------------------------------------------------------------------ */
/* Read-only PAD attribute dump (finsh/MSH command)                   */
/* ------------------------------------------------------------------ */
/*
 * "pinctrl_dump [first [count]]" prints the live MFPR attributes of the K3 pads.
 *
 */
#if defined(RT_USING_FINSH) && defined(FINSH_USING_MSH)

#include <stdlib.h>

/*
 * Bias fields of an MFPR word, see the K3_MFPR_* definitions above.
 */
static const char *k3_pinctrl_dump_bias_name(rt_uint32_t raw)
{
    if (!(raw & K3_MFPR_PULL_EN))
    {
        return "none";
    }

    if (raw & K3_MFPR_PULLUP)
    {
        return (raw & K3_MFPR_STRONG_PULL) ? "up-strong" : "up";
    }

    if (raw & K3_MFPR_PULLDOWN)
    {
        return "down";
    }

    return "?";     /* pull enabled without a direction bit */
}

static const char *k3_pinctrl_dump_power_name(rt_uint32_t pad)
{
    switch (k3_pad_io_rail(pad))
    {
    case K3_IO_FIXED_1V8:
        return "1V8";

    case K3_IO_EXTERNAL:
        return "ext?";

    default:
        return "?";
    }
}

static rt_bool_t k3_pinctrl_dump_drive_mA(rt_uint32_t pad, rt_uint32_t code, rt_uint32_t *out_mA)
{
    rt_size_t i;

    if (k3_pad_io_rail(pad) != K3_IO_FIXED_1V8)
    {
        return RT_FALSE;
    }

    for (i = 0; i < K3_ARRAY_SIZE(k3_ds_1v8_tbl); i++)
    {
        if (k3_ds_1v8_tbl[i].val == code)
        {
            *out_mA = k3_ds_1v8_tbl[i].mA;
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static void k3_pinctrl_dump_pad(struct k3_pinctrl *pctl, rt_uint32_t pad, rt_uint32_t offset)
{
    rt_uint32_t *reg = (rt_uint32_t *)((rt_uint8_t *)pctl->regs + offset);
    rt_uint32_t raw, mux, code, mA = 0;
    rt_base_t level;
    char mA_str[8];

    level = rt_spin_lock_irqsave(&pctl->lock);
    raw = HWREG32(reg);
    rt_spin_unlock_irqrestore(&pctl->lock, level);

    mux  = raw & K3_MFPR_MUX_MASK;
    code = (raw >> K3_MFPR_DRIVE_SHIFT) & 0xfu;     /* [12:9] drive step */

    if (k3_pinctrl_dump_drive_mA(pad, code, &mA))
    {
        rt_snprintf(mA_str, sizeof(mA_str), "%u", mA);
    }
    else
    {
        mA_str[0] = '?';
        mA_str[1] = '\0';
    }

    rt_kprintf("%3u %4u %-10s %10u %8s %-6s 0x%03x  0x%08x\n",
               pad, mux, k3_pinctrl_dump_bias_name(raw), code, mA_str,
               k3_pinctrl_dump_power_name(pad), offset, raw);
}

static rt_err_t k3_pinctrl_dump_arg(const char *arg, rt_uint32_t max, rt_uint32_t *out)
{
    unsigned long value;
    char *end;

    if (*arg < '0' || *arg > '9')
    {
        return -RT_EINVAL;
    }

    value = strtoul(arg, &end, 10);
    if (*end != '\0' || value > max)
    {
        return -RT_EINVAL;
    }

    *out = (rt_uint32_t)value;

    return RT_EOK;
}

static int pinctrl_dump(int argc, char **argv)
{
    struct rt_ofw_node *np;
    struct rt_device_pin *pin;
    struct k3_pinctrl *pctl;
    rt_uint32_t first = 0, count = K3_PAD_MAX + 1u;
    rt_uint32_t requested = 0, offset = 0, i;

    if (argc > 3)
    {
        goto _usage;
    }

    np = rt_ofw_find_node_by_compatible(RT_NULL, "spacemit,k3-pinctrl");
    if (!np)
    {
        rt_kprintf("pinctrl_dump: no 'spacemit,k3-pinctrl' node in the device tree\n");
        return -RT_ENOENT;
    }

    /*
     * What the pinctrl framework resolves with rt_ofw_data() on that node: the
     * provider instance probe() bound to it. Without it there is no mapped
     * MFPR region, so never dereference it.
     */
    pin = rt_ofw_data(np);
    rt_ofw_node_put(np);

    if (!pin)
    {
        rt_kprintf("pinctrl_dump: 'spacemit,k3-pinctrl' is not probed, no instance bound\n");
        return -RT_ENOSYS;
    }

    pctl = to_k3_pinctrl(&pin->parent);

    if (argc >= 2)
    {
        if (k3_pinctrl_dump_arg(argv[1], K3_PAD_MAX, &first) != RT_EOK)
        {
            rt_kprintf("pinctrl_dump: invalid first pad '%s', expected 0..%u\n",
                       argv[1], K3_PAD_MAX);
            goto _usage;
        }

        count = K3_PAD_MAX + 1u - first;
    }

    if (argc == 3)
    {
        if (k3_pinctrl_dump_arg(argv[2], count, &requested) != RT_EOK || requested == 0u)
        {
            rt_kprintf("pinctrl_dump: invalid count '%s', expected 1..%u from pad %u\n",
                       argv[2], count, first);
            goto _usage;
        }

        count = requested;
    }

    rt_kprintf("K3 pinctrl PAD dump pads %u..%u of 0..%u\n", first, first + count - 1u, K3_PAD_MAX);
    rt_kprintf("PAD FUNC BIAS       DRIVE_CODE DRIVE_mA POWER  OFFSET MFPR\n");

    for (i = 0; i < count; i++)
    {
        if (k3_pinctrl_pad_offset(pctl, first + i, &offset) != RT_EOK)
        {
            rt_kprintf("pinctrl_dump: pad %u is not addressable, stopped\n", first + i);
            return -RT_EINVAL;
        }

        k3_pinctrl_dump_pad(pctl, first + i, offset);
    }

    return 0;

_usage:
    rt_kprintf("usage: pinctrl_dump [first [count]]\n"
               "       K3 PAD numbers 0..%u; without arguments every valid pad is\n"
               "       dumped. Read only, no pinmux, bias, drive, rail or IRQ change.\n",
               K3_PAD_MAX);
    return -RT_EINVAL;
}

MSH_CMD_EXPORT(pinctrl_dump, dump the K3 pinctrl PAD attributes (read only));

#endif /* RT_USING_FINSH && FINSH_USING_MSH */
