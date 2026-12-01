/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 GPIO controller - RT-Thread DM/OFW pin provider.
 *
 * The controller drives 128 lines as four banks of 32 lines; the bank register
 * windows and the per-bank register layout are the K3 layout defined below.
 *
 * Data and direction are direct register writes. The interrupt path has two
 * modes: the legacy aggregation path, with the controller interrupt of the
 * four banks as parent and GAPMASK, the edge enables and GEDR written from
 * the driver; and the M-mode relay path selected by
 * "spacemit,m-mode-gpio-dispatcher", where those registers are written in
 * M-mode and per-line routes are registered through the GPIO SBI extension.
 */
#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <ioremap.h>

#include <drivers/ofw.h>
#include <drivers/ofw_io.h>
#include <drivers/ofw_irq.h>
#include <drivers/dev_pin.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/pic.h>

#include "dev_pin_dm.h"
#include "pic-riscv-imsic.h"
#include "sbi.h"

#define DBG_TAG "gpio.k3"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#define K3_GPIO_NR_BANKS        4u
#define K3_GPIO_PINS_PER_BANK   32u
#define K3_GPIO_NR_PINS         (K3_GPIO_NR_BANKS * K3_GPIO_PINS_PER_BANK)

/* Per-bank register offsets of the K3 layout. */
#define K3_GPIO_GPLR            0x00u   /* port level, read */
#define K3_GPIO_GPDR            0x04u   /* port direction */
#define K3_GPIO_GPSR            0x08u   /* port set */
#define K3_GPIO_GPCR            0x0cu   /* port clear */
#define K3_GPIO_GRER            0x10u   /* rising edge detect enable */
#define K3_GPIO_GFER            0x14u   /* falling edge detect enable */
#define K3_GPIO_GEDR            0x18u   /* edge detect status, write 1 to clear */
#define K3_GPIO_GSDR            0x1cu   /* set direction (output) */
#define K3_GPIO_GCDR            0x20u   /* clear direction (input) */
#define K3_GPIO_GSRER           0x24u   /* set rising edge enable */
#define K3_GPIO_GCRER           0x28u   /* clear rising edge enable */
#define K3_GPIO_GSFER           0x2cu   /* set falling edge enable */
#define K3_GPIO_GCFER           0x30u   /* clear falling edge enable */
#define K3_GPIO_GAPMASK         0x34u   /* interrupt mask, 0 masked, 1 enabled */

/* M-mode GPIO IRQ relay SBI extension (vendor extension space). */
#define SBI_EXT_VENDOR_START            0x09000000UL
#define SBI_EXT_VENDOR_END              0x09FFFFFFUL
#define SBI_EXT_VENDOR_MASK             (SBI_EXT_VENDOR_END - SBI_EXT_VENDOR_START)

#define K3_GPIO_SBI_REGISTER_ROUTE      0x100   /* a0=pin a1=hartid a2=eiid a3=type */
#define K3_GPIO_SBI_UNREGISTER_ROUTE    0x101   /* a0=pin */

#define K3_GPIO_IRQ_RISING              1
#define K3_GPIO_IRQ_FALLING             2
#define K3_GPIO_IRQ_BOTH                3

/* Register window of each bank inside the controller. */
static const rt_uint32_t k3_gpio_bank_offset[K3_GPIO_NR_BANKS] =
{
    0x00u, 0x40u, 0x80u, 0x100u,
};

/*
 * Per-instance state.
 *
 * @base is the mapped controller register window (all four banks).
 * @irq is the aggregation interrupt shared by the four banks, -1 on the relay
 * path.
 * @relay selects the M-mode IRQ relay path, @sbi_ext is its vendor SBI
 * extension ID.
 * @relay_pic carries the per-line pirqs the IMSIC dispatch delivers the route
 * EIIDs to; @relay_lines holds, per line, the owner, the line number, the
 * target hart, the EIID and the registration state of its route.
 * @lock serializes the bank GAPMASK read-modify-write, the mirrors below and
 * the relay route state.
 * @irq_rising/@irq_falling hold, per bank, the lines whose rising and falling
 * edge detection is configured, so that a disable and a later enable can
 * clear and re-arm the edge detection.
 * @irq_enabled holds, per bank, the lines whose delivery this driver has
 * enabled, so that the shared aggregation interrupt is enabled with the first
 * of them and disabled with the last.
 */
struct k3_gpio_relay_line
{
    struct k3_gpio *owner;  /* controller instance, set at probe            */
    rt_uint32_t     line;   /* line number of this entry                    */
    rt_uint32_t     hart;   /* hart the route targets, 0 when none          */
    rt_uint32_t     eiid;   /* EIID the route delivers to, 0 when none      */
    rt_bool_t       registered; /* route is live in M-mode                  */
};

struct k3_gpio
{
    struct rt_device_pin pin;
    void                *base;
    int                  irq;
    rt_bool_t            relay;
    long                 sbi_ext;
    struct rt_pic        relay_pic;
    struct k3_gpio_relay_line relay_lines[K3_GPIO_NR_PINS];
    struct rt_spinlock   lock;
    rt_uint32_t          irq_rising[K3_GPIO_NR_BANKS];
    rt_uint32_t          irq_falling[K3_GPIO_NR_BANKS];
    rt_uint32_t          irq_enabled[K3_GPIO_NR_BANKS];
};

#define to_k3_gpio(d)   rt_container_of(d, struct k3_gpio, pin.parent)

rt_inline rt_uint32_t k3_gpio_rd(struct k3_gpio *gpio, rt_uint32_t bank, rt_uint32_t reg)
{
    return HWREG32((rt_uint8_t *)gpio->base + k3_gpio_bank_offset[bank] + reg);
}

rt_inline void k3_gpio_wr(struct k3_gpio *gpio, rt_uint32_t bank, rt_uint32_t reg,
                          rt_uint32_t value)
{
    HWREG32((rt_uint8_t *)gpio->base + k3_gpio_bank_offset[bank] + reg) = value;
}

rt_inline rt_bool_t k3_gpio_line_valid(rt_base_t line)
{
    return line >= 0 && line < (rt_base_t)K3_GPIO_NR_PINS;
}

rt_inline rt_uint32_t k3_gpio_line_bank(rt_base_t line)
{
    return (rt_uint32_t)line / K3_GPIO_PINS_PER_BANK;
}

rt_inline rt_uint32_t k3_gpio_line_bit(rt_base_t line)
{
    return 1u << ((rt_uint32_t)line % K3_GPIO_PINS_PER_BANK);
}

/* ------------------------------------------------------------------ */
/* Bank GAPMASK interrupt mask                                         */
/* ------------------------------------------------------------------ */

/*
 * Set or clear one line's bit of a bank GAPMASK word. The word has no per-bit
 * write register, so the update is a read-modify-write. gpio->lock serializes
 * it against the other pin operations of this controller; it does not serialize
 * against a second domain that writes the same word.
 */
static void k3_gpio_gapmask_update(struct k3_gpio *gpio, rt_uint32_t bank,
                                   rt_uint32_t bit, rt_bool_t set)
{
    rt_uint32_t mask = k3_gpio_rd(gpio, bank, K3_GPIO_GAPMASK);

    if (set)
    {
        mask |= bit;
    }
    else
    {
        mask &= ~bit;
    }

    k3_gpio_wr(gpio, bank, K3_GPIO_GAPMASK, mask);
}

/* ------------------------------------------------------------------ */
/* M-mode IRQ relay path                                               */
/* ------------------------------------------------------------------ */

/*
 * The relay SBI extension ID: the vendor extension space base plus the lower
 * 24 bits of mvendorid, read through the SBI base extension.
 */
static long k3_gpio_sbi_ext_id(void)
{
    long mvendorid = SBI_CALL0(SBI_EXT_ID_BASE, SBI_BASE_GET_MVENDORID).value;

    return SBI_EXT_VENDOR_START + (mvendorid & SBI_EXT_VENDOR_MASK);
}

/* Register one route with its target hart, EIID and edge type. */
static long k3_gpio_sbi_register(struct k3_gpio *gpio, rt_uint32_t line,
                                  rt_uint32_t hart, rt_uint32_t eiid,
                                  rt_uint32_t type)
{
    return SBI_CALL4(gpio->sbi_ext, K3_GPIO_SBI_REGISTER_ROUTE,
                     line, hart, eiid, type).error;
}

/* Remove one route; the firmware clears its hardware state first. */
static long k3_gpio_sbi_unregister(struct k3_gpio *gpio, rt_uint32_t line)
{
    return SBI_CALL1(gpio->sbi_ext, K3_GPIO_SBI_UNREGISTER_ROUTE, line).error;
}

/* Translate a relay SBI error code to an RT-Thread error. */
static rt_err_t k3_gpio_sbi_err(long sbi_err)
{
    switch (sbi_err)
    {
    case SBI_SUCCESS:
        return RT_EOK;

    case SBI_ERR_INVALID_PARAM:
    case SBI_ERR_DENIED:
        return -RT_EINVAL;

    case SBI_ERR_ALREADY_AVAILABLE:
        return -RT_EBUSY;

    default:
        return -RT_ERROR;
    }
}

static const struct rt_pic_ops k3_gpio_relay_pic_ops =
{
    .name = "GPIO-relay",
};

/*
 * Entry of one relay line. The IMSIC dispatch delivers the EIID registered
 * for the route; the line goes to the pin framework through the same call the
 * aggregation handler uses on the legacy path.
 */
static void k3_gpio_relay_isr(int irqno, void *param)
{
    struct k3_gpio_relay_line *relay = param;

    (void)irqno;

    pin_pic_handle_isr(&relay->owner->pin, (rt_base_t)relay->line);
}

/*
 * Register or unregister one relay line. gpio->lock covers the route state
 * and the SBI call, which serializes lifecycle operations on one line.
 *
 * Enable allocates an EIID on the target hart and registers the route with its
 * saved edge type when no route is active; an already registered route is left
 * unchanged. Disable unregisters the route and releases the EIID only after
 * the firmware confirms removal; a failed unregister keeps the route state and
 * vector reserved.
 */
static rt_err_t k3_gpio_relay_enable(struct k3_gpio *gpio, rt_uint32_t line,
                                     rt_uint32_t bank, rt_uint32_t bit,
                                     rt_bool_t enabled)
{
    struct k3_gpio_relay_line *relay = &gpio->relay_lines[line];
    rt_uint32_t rising, falling, type;
    rt_uint32_t hart = (rt_uint32_t)rt_hw_cpu_id();
    rt_base_t level;
    long sbi_err;
    int eiid;

    level = rt_spin_lock_irqsave(&gpio->lock);

    if (!enabled)
    {
        if (!relay->registered)
        {
            rt_spin_unlock_irqrestore(&gpio->lock, level);
            return RT_EOK;
        }

        sbi_err = k3_gpio_sbi_unregister(gpio, line);
        if (sbi_err != SBI_SUCCESS)
        {
            rt_spin_unlock_irqrestore(&gpio->lock, level);
            LOG_E("line %u: UNREGISTER_ROUTE failed (%ld)", line, sbi_err);
            return k3_gpio_sbi_err(sbi_err);
        }

        imsic_set_id_pirq((int)relay->hart, (int)relay->eiid, RT_NULL);
        imsic_free_id((int)relay->hart, (int)relay->eiid);
        relay->eiid = 0;
        relay->hart = 0;
        relay->registered = RT_FALSE;

        rt_spin_unlock_irqrestore(&gpio->lock, level);
        return RT_EOK;
    }

    if (relay->registered)
    {
        rt_spin_unlock_irqrestore(&gpio->lock, level);
        return RT_EOK;
    }

    rising  = gpio->irq_rising[bank] & bit;
    falling = gpio->irq_falling[bank] & bit;

    if (!rising && !falling)
    {
        rt_spin_unlock_irqrestore(&gpio->lock, level);
        LOG_E("line %u: no edge mode, not enabled", line);
        return -RT_EINVAL;
    }

    type = (rising && falling) ? K3_GPIO_IRQ_BOTH :
           (rising ? K3_GPIO_IRQ_RISING : K3_GPIO_IRQ_FALLING);

    eiid = imsic_alloc_id((int)hart);
    if (eiid < 0)
    {
        rt_spin_unlock_irqrestore(&gpio->lock, level);
        LOG_E("line %u: no IMSIC EIID left on hart %u", line, hart);
        return -RT_ENOMEM;
    }

    /* Install the local delivery before the firmware enables the route. */
    imsic_set_id_pirq((int)hart, eiid, &gpio->relay_pic.pirqs[line]);
    imsic_eie_set(eiid);

    sbi_err = k3_gpio_sbi_register(gpio, line, hart, (rt_uint32_t)eiid, type);
    if (sbi_err != SBI_SUCCESS)
    {
        imsic_eie_clear(eiid);
        imsic_set_id_pirq((int)hart, eiid, RT_NULL);
        imsic_free_id((int)hart, eiid);
        rt_spin_unlock_irqrestore(&gpio->lock, level);
        LOG_E("line %u: REGISTER_ROUTE hart %u eiid %u type %u failed (%ld)",
              line, hart, eiid, type, sbi_err);
        return k3_gpio_sbi_err(sbi_err);
    }

    relay->eiid = (rt_uint32_t)eiid;
    relay->hart = hart;
    relay->registered = RT_TRUE;

    rt_spin_unlock_irqrestore(&gpio->lock, level);

    return RT_EOK;
}

/* ------------------------------------------------------------------ */
/* Pin operations                                                      */
/* ------------------------------------------------------------------ */

static void k3_gpio_pin_mode(struct rt_device *device, rt_base_t line, rt_uint8_t mode)
{
    struct k3_gpio *gpio = to_k3_gpio(device);
    rt_uint32_t bank, bit;

    if (!k3_gpio_line_valid(line))
    {
        LOG_E("line %d out of range 0..%u", (int)line, K3_GPIO_NR_PINS - 1u);
        return;
    }

    bank = k3_gpio_line_bank(line);
    bit  = k3_gpio_line_bit(line);

    /*
     * Direction only. The pull-up/pull-down of a K3 line is a pad (MFPR)
     * attribute owned by the pinctrl provider, not a GPIO register field, so
     * PIN_MODE_INPUT_PULLUP and PIN_MODE_INPUT_PULLDOWN both clear the
     * direction bit here.
     */
    switch (mode)
    {
    case PIN_MODE_OUTPUT:
    case PIN_MODE_OUTPUT_OD:
        k3_gpio_wr(gpio, bank, K3_GPIO_GSDR, bit);
        break;

    case PIN_MODE_INPUT:
    case PIN_MODE_INPUT_PULLUP:
    case PIN_MODE_INPUT_PULLDOWN:
        k3_gpio_wr(gpio, bank, K3_GPIO_GCDR, bit);
        break;

    default:
        LOG_E("line %d: mode %u is not a pin mode, direction unchanged",
              (int)line, mode);
        break;
    }
}

static void k3_gpio_pin_write(struct rt_device *device, rt_base_t line, rt_uint8_t value)
{
    struct k3_gpio *gpio = to_k3_gpio(device);
    rt_uint32_t bank, bit;

    if (!k3_gpio_line_valid(line))
    {
        LOG_E("line %d out of range 0..%u", (int)line, K3_GPIO_NR_PINS - 1u);
        return;
    }

    bank = k3_gpio_line_bank(line);
    bit  = k3_gpio_line_bit(line);

    /* GPSR and GPCR are per-bit write registers, only the line bit is written. */
    k3_gpio_wr(gpio, bank, value ? K3_GPIO_GPSR : K3_GPIO_GPCR, bit);
}

static rt_ssize_t k3_gpio_pin_read(struct rt_device *device, rt_base_t line)
{
    struct k3_gpio *gpio = to_k3_gpio(device);
    rt_uint32_t bank, bit;

    if (!k3_gpio_line_valid(line))
    {
        LOG_E("line %d out of range 0..%u", (int)line, K3_GPIO_NR_PINS - 1u);
        return -RT_EINVAL;
    }

    bank = k3_gpio_line_bank(line);
    bit  = k3_gpio_line_bit(line);

    return !!(k3_gpio_rd(gpio, bank, K3_GPIO_GPLR) & bit);
}

static rt_err_t k3_gpio_pin_irq_mode(struct rt_device *device, rt_base_t line,
                                     rt_uint8_t mode)
{
    struct k3_gpio *gpio = to_k3_gpio(device);
    rt_uint32_t bank, bit;
    rt_bool_t rising, falling;
    rt_base_t level;

    if (!k3_gpio_line_valid(line))
    {
        LOG_E("line %d out of range 0..%u", (int)line, K3_GPIO_NR_PINS - 1u);
        return -RT_EINVAL;
    }

    bank = k3_gpio_line_bank(line);
    bit  = k3_gpio_line_bit(line);

    switch (mode)
    {
    case PIN_IRQ_MODE_RISING:
        rising  = RT_TRUE;
        falling = RT_FALSE;
        break;

    case PIN_IRQ_MODE_FALLING:
        rising  = RT_FALSE;
        falling = RT_TRUE;
        break;

    case PIN_IRQ_MODE_RISING_FALLING:
        rising  = RT_TRUE;
        falling = RT_TRUE;
        break;

    default:
        LOG_E("line %d: irq mode %u is not an edge mode", (int)line, mode);
        return -RT_ENOSYS;
    }

    /* Save the mode; the next relay registration applies it. */
    level = rt_spin_lock_irqsave(&gpio->lock);

    if (gpio->relay && gpio->relay_lines[(rt_uint32_t)line].registered)
    {
        /*
         * A registered route has one edge type: a different mode is rejected
         * with -RT_EBUSY and the recorded mode is kept.
         */
        rt_bool_t cur_rising = (gpio->irq_rising[bank] & bit) != 0u;
        rt_bool_t cur_falling = (gpio->irq_falling[bank] & bit) != 0u;

        if (cur_rising != rising || cur_falling != falling)
        {
            rt_spin_unlock_irqrestore(&gpio->lock, level);
            LOG_E("line %d: route registered with another mode, change refused",
                  (int)line);
            return -RT_EBUSY;
        }

        rt_spin_unlock_irqrestore(&gpio->lock, level);
        return RT_EOK;
    }

    if (rising)
    {
        gpio->irq_rising[bank] |= bit;
    }
    else
    {
        gpio->irq_rising[bank] &= ~bit;
    }

    if (falling)
    {
        gpio->irq_falling[bank] |= bit;
    }
    else
    {
        gpio->irq_falling[bank] &= ~bit;
    }

    if (!gpio->relay)
    {
        k3_gpio_wr(gpio, bank, rising ? K3_GPIO_GSRER : K3_GPIO_GCRER, bit);
        k3_gpio_wr(gpio, bank, falling ? K3_GPIO_GSFER : K3_GPIO_GCFER, bit);
    }

    rt_spin_unlock_irqrestore(&gpio->lock, level);

    return RT_EOK;
}

/*
 * Whether any line of the controller has its delivery enabled. The aggregation
 * interrupt is shared by the four banks, so its transition between "none
 * enabled" and "some enabled" enables and disables it. Reading the mirror
 * instead of counting the calls keeps that transition idempotent when a line is
 * enabled or disabled more than once. Called with gpio->lock held.
 */
static rt_bool_t k3_gpio_irq_any_enabled(struct k3_gpio *gpio)
{
    rt_uint32_t bank;

    for (bank = 0; bank < K3_GPIO_NR_BANKS; bank++)
    {
        if (gpio->irq_enabled[bank] != 0u)
        {
            return RT_TRUE;
        }
    }

    return RT_FALSE;
}

static rt_err_t k3_gpio_pin_irq_enable(struct rt_device *device, rt_base_t line,
                                       rt_uint8_t enabled)
{
    struct k3_gpio *gpio = to_k3_gpio(device);
    rt_uint32_t bank, bit, rising, falling;
    rt_bool_t enabled_before;
    rt_base_t level;

    if (!k3_gpio_line_valid(line))
    {
        LOG_E("line %d out of range 0..%u", (int)line, K3_GPIO_NR_PINS - 1u);
        return -RT_EINVAL;
    }

    bank = k3_gpio_line_bank(line);
    bit  = k3_gpio_line_bit(line);

    if (gpio->relay)
    {
        return k3_gpio_relay_enable(gpio, (rt_uint32_t)line, bank, bit,
                                    enabled != 0u);
    }

    /*
     * The mirror and the bank registers of a line change together under
     * gpio->lock, so a repeated enable or disable of the same line is
     * idempotent and a concurrent pair cannot interleave between the mirror and
     * the hardware.
     */
    level = rt_spin_lock_irqsave(&gpio->lock);

    rising  = gpio->irq_rising[bank] & bit;
    falling = gpio->irq_falling[bank] & bit;

    enabled_before = k3_gpio_irq_any_enabled(gpio);

    /*
     * Each branch only changes the state of one line, so a repeated enable
     * drops the status of the line again and re-arms the edge mode it
     * recorded, and a repeated disable repeats the mask and the status drop.
     */

    if (!enabled)
    {
        /*
         * Disable: mask the line, then stop its edge detection and drop its
         * pending status. Masking first means delivery stops with the mask, so
         * the line cannot latch an edge after its status is dropped and a later
         * enable does not deliver it. The GAPMASK update cannot fail and the
         * mirror is cleared with it in the same critical section, so hardware
         * and the recorded state always agree.
         */
        k3_gpio_gapmask_update(gpio, bank, bit, RT_FALSE);

        k3_gpio_wr(gpio, bank, K3_GPIO_GCRER, bit);
        k3_gpio_wr(gpio, bank, K3_GPIO_GCFER, bit);
        k3_gpio_wr(gpio, bank, K3_GPIO_GEDR, bit);

        gpio->irq_enabled[bank] &= ~bit;
    }
    else
    {
        /*
         * Enable: drop the status of the line, unmask it, then re-arm the edge
         * detection recorded by pin_irq_mode(). A line without a recorded edge
         * mode delivers nothing and is refused.
         */
        if (!rising && !falling)
        {
            rt_spin_unlock_irqrestore(&gpio->lock, level);

            LOG_E("line %d: no edge mode, not enabled", (int)line);
            return -RT_EINVAL;
        }

        k3_gpio_wr(gpio, bank, K3_GPIO_GEDR, bit);

        k3_gpio_gapmask_update(gpio, bank, bit, RT_TRUE);
        gpio->irq_enabled[bank] |= bit;

        k3_gpio_wr(gpio, bank, rising ? K3_GPIO_GSRER : K3_GPIO_GCRER, bit);
        k3_gpio_wr(gpio, bank, falling ? K3_GPIO_GSFER : K3_GPIO_GCFER, bit);
    }

    /*
     * Enable the aggregation interrupt with the first enabled line and disable
     * it with the last one, so the source is active only while a line of this
     * controller needs it. The source is driven through the interrupt
     * controller it is declared on rather than by writing APLIC registers here;
     * the transition is part of the same critical section as the mirror, so the
     * source state and the mirror cannot diverge.
     */
    if (!enabled_before && k3_gpio_irq_any_enabled(gpio))
    {
        rt_pic_irq_enable(gpio->irq);
    }
    else if (enabled_before && !k3_gpio_irq_any_enabled(gpio))
    {
        rt_pic_irq_disable(gpio->irq);
    }

    rt_spin_unlock_irqrestore(&gpio->lock, level);

    return RT_EOK;
}

/*
 * Detach one line: clear the recorded callback and, on the relay path, drop
 * the route so the line stops delivering. The framework passes the global pin
 * number here.
 */
static rt_err_t k3_gpio_pin_detach_irq(struct rt_device *device, rt_base_t pin)
{
    struct k3_gpio *gpio = to_k3_gpio(device);
    struct k3_gpio_relay_line *relay;
    rt_uint32_t line;
    rt_base_t level;
    long sbi_err;

    if (pin < gpio->pin.pin_start ||
        pin - gpio->pin.pin_start >= (rt_base_t)K3_GPIO_NR_PINS)
    {
        LOG_E("pin %d out of range of this controller", (int)pin);
        return -RT_EINVAL;
    }

    line = (rt_uint32_t)(pin - gpio->pin.pin_start);

    if (!gpio->relay)
    {
        rt_memset(&gpio->pin.legacy_isr[line], 0,
                  sizeof(gpio->pin.legacy_isr[line]));
        return RT_EOK;
    }

    relay = &gpio->relay_lines[line];

    level = rt_spin_lock_irqsave(&gpio->lock);

    if (relay->registered)
    {
        sbi_err = k3_gpio_sbi_unregister(gpio, line);
        if (sbi_err != SBI_SUCCESS)
        {
            rt_spin_unlock_irqrestore(&gpio->lock, level);
            LOG_E("line %u: UNREGISTER_ROUTE failed (%ld)", line, sbi_err);
            return k3_gpio_sbi_err(sbi_err);
        }

        imsic_set_id_pirq((int)relay->hart, (int)relay->eiid, RT_NULL);
        imsic_free_id((int)relay->hart, (int)relay->eiid);
        relay->eiid = 0;
        relay->hart = 0;
        relay->registered = RT_FALSE;
    }

    rt_memset(&gpio->pin.legacy_isr[line], 0,
              sizeof(gpio->pin.legacy_isr[line]));
    rt_spin_unlock_irqrestore(&gpio->lock, level);

    return RT_EOK;
}

static const struct rt_pin_ops k3_gpio_pin_ops =
{
    .pin_mode       = k3_gpio_pin_mode,
    .pin_write      = k3_gpio_pin_write,
    .pin_read       = k3_gpio_pin_read,
    .pin_irq_mode   = k3_gpio_pin_irq_mode,
    .pin_irq_enable = k3_gpio_pin_irq_enable,
    .pin_detach_irq = k3_gpio_pin_detach_irq,
};

/* ------------------------------------------------------------------ */
/* Aggregation interrupt handler                                       */
/* ------------------------------------------------------------------ */

/*
 * One GPIO aggregation interrupt covers all four banks. The handler clears the
 * edge detect status of every pending line separately (GEDR is write 1 to
 * clear per line) and dispatches each line to the pin framework.
 */
static void k3_gpio_isr(int irqno, void *param)
{
    struct k3_gpio *gpio = param;
    rt_uint32_t bank, bit;

    for (bank = 0; bank < K3_GPIO_NR_BANKS; bank++)
    {
        rt_uint32_t pending = k3_gpio_rd(gpio, bank, K3_GPIO_GEDR);

        if (!pending)
        {
            continue;
        }

        for (bit = 0; bit < K3_GPIO_PINS_PER_BANK; bit++)
        {
            rt_uint32_t line_bit = 1u << bit;

            if (!(pending & line_bit))
            {
                continue;
            }

            k3_gpio_wr(gpio, bank, K3_GPIO_GEDR, line_bit);
            pin_pic_handle_isr(&gpio->pin,
                               (rt_base_t)(bank * K3_GPIO_PINS_PER_BANK + bit));
        }
    }
}

/* ------------------------------------------------------------------ */
/* DM platform driver                                                  */
/* ------------------------------------------------------------------ */

static rt_err_t k3_gpio_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct rt_ofw_node *np = dev->ofw_node;
    struct k3_gpio *gpio;
    rt_err_t err;
    int irq;

    gpio = rt_calloc(1, sizeof(*gpio));
    if (!gpio)
    {
        return -RT_ENOMEM;
    }

    gpio->base = rt_dm_dev_iomap(dev, 0);
    if (!gpio->base)
    {
        err = -RT_EIO;
        goto _free;
    }

    rt_spin_lock_init(&gpio->lock);

    gpio->relay = rt_ofw_prop_read_bool(np, "spacemit,m-mode-gpio-dispatcher");

    if (gpio->relay)
    {
        /*
         * Relay path: probe the SBI extension and prepare the per-line pirqs
         * the IMSIC dispatch delivers the route EIIDs to. Route registration
         * happens in pin_irq_enable().
         */
        rt_uint32_t line;
        char name[RT_NAME_MAX];

        gpio->sbi_ext = k3_gpio_sbi_ext_id();
        if (sbi_probe_extension(gpio->sbi_ext) <= 0)
        {
            LOG_E("relay marker set but SBI extension 0x%lx is absent",
                  gpio->sbi_ext);
            err = -RT_ENOSYS;
            goto _unmap;
        }

        rt_pic_default_name(&gpio->relay_pic);
        gpio->relay_pic.ops = &k3_gpio_relay_pic_ops;

        err = rt_pic_linear_irq(&gpio->relay_pic, K3_GPIO_NR_PINS);
        if (err)
        {
            goto _unmap;
        }

        for (line = 0; line < K3_GPIO_NR_PINS; line++)
        {
            int relay_irq = rt_pic_config_irq(&gpio->relay_pic,
                                              (int)line, (int)line);
            if (relay_irq < 0)
            {
                err = relay_irq;
                goto _relay;
            }

            gpio->relay_lines[line].owner = gpio;
            gpio->relay_lines[line].line  = line;

            rt_snprintf(name, sizeof(name), "k3-gpio-%d", (int)line);

            err = rt_pic_attach_irq(relay_irq, k3_gpio_relay_isr,
                                    &gpio->relay_lines[line],
                                    name, RT_IRQ_F_NONE);
            if (err)
            {
                goto _relay;
            }
        }

        gpio->irq = -1;
    }
    else
    {
        /*
         * Aggregation path: the controller interrupt of the four banks. It is
         * attached here in the disabled state; pin_irq_enable() enables it
         * with the first enabled line and disables it with the last one.
         */
        irq = rt_ofw_get_irq(np, 0);
        if (irq < 0)
        {
            err = irq;
            goto _unmap;
        }

        gpio->irq = irq;
    }

    gpio->pin.ops = &k3_gpio_pin_ops;
    rt_dm_dev_bind_fwdata(&gpio->pin.parent, np, &gpio->pin);

    /* pin_pic_init() needs the line count and pin_api_init() sets it from its
     * own argument, so set it here for the call below. */
    gpio->pin.pin_nr = K3_GPIO_NR_PINS;

    err = pin_pic_init(&gpio->pin, gpio->irq);
    if (err)
    {
        goto _relay;
    }

    if (!gpio->relay)
    {
        err = rt_pic_attach_irq(gpio->irq, k3_gpio_isr, gpio, "k3-gpio",
                                RT_IRQ_F_NONE);
        if (err)
        {
            goto _pic;
        }
    }

    /*
     * pin_api_init() links the instance into the pin device list and takes its
     * lines from the pin numbering; the framework has no counterpart that
     * would unlink it again. It is therefore the last step of the probe: every
     * step that can fail is done before the instance becomes unreclaimable.
     */
    err = pin_api_init(&gpio->pin, K3_GPIO_NR_PINS);
    if (err)
    {
        goto _detach;
    }

    dev->user_data = gpio;

    if (gpio->relay)
    {
        LOG_I("K3 GPIO 0..%u on the M-mode relay, SBI ext 0x%lx",
              K3_GPIO_NR_PINS - 1u, gpio->sbi_ext);
    }
    else
    {
        LOG_I("K3 GPIO 0..%u on interrupt %d", K3_GPIO_NR_PINS - 1u, irq);
    }

    return RT_EOK;

_detach:
    rt_pic_detach_irq(gpio->irq, gpio);
_pic:
    rt_pic_cancel_irq(&gpio->pin.irqchip.parent);
    rt_free(gpio->pin.legacy_isr);
    gpio->pin.legacy_isr = RT_NULL;
_relay:
    rt_pic_cancel_irq(&gpio->relay_pic);
_unbind:
    rt_dm_dev_unbind_fwdata(&gpio->pin.parent, RT_NULL);
_unmap:
    rt_iounmap(gpio->base);
_free:
    rt_free(gpio);

    return err;
}

static rt_err_t k3_gpio_remove(struct rt_platform_device *pdev)
{
    /*
     * The instance is not removable. pin_api_init() links it into the pin
     * device list of the framework and pin_api_init() is the only operation the
     * framework provides on that list: there is no counterpart that would
     * unlink the instance, and pin_device_find() walks the list for every
     * rt_pin_*() and rt_pin_get() call (components/drivers/pin/dev_pin_dm.c).
     * Freeing the instance here would leave the list holding a freed node, so
     * the pin API would dereference it, its ops and its line range on the next
     * call. The pic range taken by pin_pic_init() cannot be given back either:
     * rt_pic_cancel_irq() only unlinks the pic, the slice of the static
     * _pirq_hash array and _pirq_hash_idx stay consumed
     * (components/drivers/pic/pic.c).
     *
     * The instance and everything it holds is therefore kept alive and the
     * removal is refused. platform_remove() ignores the return value, so the
     * refusal is reported here.
     */
    RT_UNUSED(pdev);

    LOG_W("gpio-k3 cannot be removed, the pin instance stays registered");

    return -RT_ENOSYS;
}

static const struct rt_ofw_node_id k3_gpio_ids[] =
{
    { .compatible = "spacemit,k3-gpio" },
    { /* sentinel */ }
};

static struct rt_platform_driver k3_gpio_driver =
{
    .name   = "gpio-k3",
    .ids    = k3_gpio_ids,
    .probe  = k3_gpio_probe,
    .remove = k3_gpio_remove,
};

static int k3_gpio_driver_register(void)
{
    rt_platform_driver_register(&k3_gpio_driver);

    return 0;
}

INIT_SUBSYS_EXPORT(k3_gpio_driver_register);

/* ------------------------------------------------------------------ */
/* Relay route dump (finsh/MSH command)                                */
/* ------------------------------------------------------------------ */
#if defined(RT_USING_FINSH) && defined(FINSH_USING_MSH)

/*
 * "gpio_relay" prints the route state of every registered line. The output
 * comes from the cached route table.
 */
static int gpio_relay(int argc, char **argv)
{
    struct rt_ofw_node *np;
    struct rt_device_pin *pin;
    struct k3_gpio *gpio;
    rt_uint32_t line;

    (void)argc;
    (void)argv;

    np = rt_ofw_find_node_by_compatible(RT_NULL, "spacemit,k3-gpio");
    if (!np)
    {
        rt_kprintf("gpio_relay: no 'spacemit,k3-gpio' node\n");
        return -RT_ENOENT;
    }

    pin = rt_ofw_data(np);
    rt_ofw_node_put(np);

    if (!pin)
    {
        rt_kprintf("gpio_relay: 'spacemit,k3-gpio' is not probed\n");
        return -RT_ENOSYS;
    }

    gpio = to_k3_gpio(&pin->parent);

    if (!gpio->relay)
    {
        rt_kprintf("gpio_relay: aggregation path, no relay state\n");
        return -RT_ENOSYS;
    }

    rt_kprintf("K3 GPIO relay ext 0x%lx\n", gpio->sbi_ext);

    for (line = 0; line < K3_GPIO_NR_PINS; line++)
    {
        const struct k3_gpio_relay_line *relay = &gpio->relay_lines[line];
        rt_uint32_t bank = line / K3_GPIO_PINS_PER_BANK;
        rt_uint32_t bit = 1u << (line % K3_GPIO_PINS_PER_BANK);
        rt_bool_t rising = (gpio->irq_rising[bank] & bit) != 0u;
        rt_bool_t falling = (gpio->irq_falling[bank] & bit) != 0u;

        if (!relay->registered)
        {
            continue;
        }

        rt_kprintf("  pin %3u: eiid %u type %s\n", line, relay->eiid,
                   (rising && falling) ? "BOTH" :
                   (rising ? "RISING" : "FALLING"));
    }

    return 0;
}

MSH_CMD_EXPORT(gpio_relay, dump the K3 GPIO relay routes (read only));

#endif /* RT_USING_FINSH && FINSH_USING_MSH */
