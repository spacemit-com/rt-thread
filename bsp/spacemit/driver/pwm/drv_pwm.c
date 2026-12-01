/* SPDX-License-Identifier: Apache-2.0 */
/* SpacemiT K3 PWM: one DT controller per output, RT-Thread channel 1.
 * Register layout and timing follow K3's Linux pwm-pxa implementation.
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <rtservice.h>
#include <ioremap.h>
#include <drivers/platform.h>
#include <drivers/core/dm.h>
#include <drivers/clk.h>
#include <drivers/reset.h>
#include "spacemit_cru_proxy_protocol.h"
#include "spacemit_cru_proxy_transport.h"

#define DBG_TAG "pwm.k3"
#define DBG_LVL DBG_WARNING
#include <rtdbg.h>

#define K3_PWM_CR       0x00
#define K3_PWM_DC       0x04
#define K3_PWM_PC       0x08
#define K3_PWM_SD       (1U << 6)
#define K3_PWM_FD       (1U << 10)
#define K3_PWM_NS       1000000000ULL

struct k3_pwm
{
    struct rt_device_pwm pwm;
    struct rt_mutex lock;
    void *base;
    struct rt_clk *func;
    struct rt_clk *bus;
    struct rt_reset_control *reset;
    rt_uint32_t clock_rate;
    rt_uint32_t period;
    rt_uint32_t pulse;
    rt_uint32_t actual_period;
    rt_uint32_t actual_pulse;
    rt_bool_t enabled;
    rt_bool_t initialized;
    rt_bool_t fd_disabled;
};

static void k3_pwm_write(struct k3_pwm *pwm, rt_uint32_t reg, rt_uint32_t value)
{
    HWREG32((rt_uint8_t *)pwm->base + reg) = value;
    __asm__ volatile ("fence iorw, iorw" ::: "memory");
}

static rt_err_t k3_pwm_clocks_on(struct k3_pwm *pwm)
{
    rt_err_t err;

    if (!spacemit_proxy_transport_service_ready(SPACEMIT_CLK_PROXY_SERVICE) ||
        !spacemit_proxy_transport_service_ready(SPACEMIT_RESET_PROXY_SERVICE))
    {
        LOG_W("clock/reset service not ready; retry after Linux boots");
        return -RT_EBUSY;
    }
    err = rt_clk_prepare_enable(pwm->bus);
    if (err)
        return err;
    /* Apply the board's requested input rate before ungating the output.
     * This runs in thread context, once Linux's RPMsg service is available.
     */
    if (pwm->clock_rate)
    {
        err = rt_clk_set_rate(pwm->func, pwm->clock_rate);
        if (err)
        {
            rt_clk_disable_unprepare(pwm->bus);
            return err;
        }
    }
    err = rt_clk_prepare_enable(pwm->func);
    if (err)
    {
        rt_clk_disable_unprepare(pwm->bus);
        return err;
    }
    if (!pwm->initialized)
    {
        err = rt_reset_control_deassert(pwm->reset);
        if (err)
        {
            rt_clk_disable_unprepare(pwm->func);
            rt_clk_disable_unprepare(pwm->bus);
            return err;
        }
        k3_pwm_write(pwm, K3_PWM_DC, 0);
        pwm->initialized = RT_TRUE;
    }
    return RT_EOK;
}

static void k3_pwm_clocks_off(struct k3_pwm *pwm)
{
    rt_clk_disable_unprepare(pwm->func);
    rt_clk_disable_unprepare(pwm->bus);
}

/* Called with the per-device mutex held. The clock reference is retained only
 * while output is enabled. SET on a stopped device does not start a waveform.
 */
static rt_err_t k3_pwm_apply(struct k3_pwm *pwm, rt_uint32_t period,
                           rt_uint32_t pulse, rt_bool_t enable)
{
    rt_uint64_t rate, cycles;
    rt_uint32_t divider, ticks, duty;
    rt_err_t err;
    rt_bool_t was_enabled = pwm->enabled;

    if (!period || pulse > period)
        return -RT_EINVAL;
    if (!was_enabled)
    {
        err = k3_pwm_clocks_on(pwm);
        if (err)
            return err;
    }
    rate = rt_clk_get_rate(pwm->func);
    /* This also bounds rate * period to a 64-bit intermediate. */
    if (!rate || rate > 0xffffffffULL)
    {
        err = -RT_EIO;
        goto out;
    }
    cycles = rate * period / K3_PWM_NS;
    if (!cycles || cycles > 64U * 1024U)
    {
        err = -RT_EINVAL;
        goto out;
    }
    divider = (cycles - 1) / 1024 + 1;
    ticks = cycles / divider;
    if (pulse == period)
    {
        /* K3 disables the force-duty bit. A 1024-tick full duty value
         * would hit that bit, so use 1023 ticks for this boundary case.
         */
        if (pwm->fd_disabled)
        {
            if (ticks == 1024)
                --ticks;
            duty = ticks;
        }
        else
            duty = K3_PWM_FD;
    }
    else
        duty = (rt_uint64_t)ticks * pulse / period;

    /* Updates are not glitch-free: suppress duty while replacing counters. */
    k3_pwm_write(pwm, K3_PWM_DC, 0);
    k3_pwm_write(pwm, K3_PWM_CR, K3_PWM_SD | (divider - 1));
    k3_pwm_write(pwm, K3_PWM_PC, ticks - 1);
    k3_pwm_write(pwm, K3_PWM_DC, enable ? duty : 0);
    pwm->period = period;
    pwm->pulse = pulse;
    pwm->actual_period = (rt_uint64_t)divider * ticks * K3_PWM_NS / rate;
    pwm->actual_pulse = pulse == period ? pwm->actual_period :
        (rt_uint64_t)divider * duty * K3_PWM_NS / rate;
    pwm->enabled = enable;
    if (!enable)
        k3_pwm_clocks_off(pwm);
    return RT_EOK;

out:
    if (!was_enabled)
        k3_pwm_clocks_off(pwm);
    return err;
}

static rt_err_t k3_pwm_control(struct rt_device_pwm *device, int cmd, void *arg)
{
    struct k3_pwm *pwm = rt_container_of(device, struct k3_pwm, pwm);
    struct rt_pwm_configuration *cfg = arg;
    rt_err_t err;

    if (!cfg || cfg->channel != 1)
        return -RT_EINVAL;
    err = rt_mutex_take(&pwm->lock, RT_WAITING_FOREVER);
    if (err)
        return err;
    switch (cmd)
    {
    case PWM_CMD_SET:
        err = k3_pwm_apply(pwm, cfg->period, cfg->pulse, pwm->enabled);
        break;
    case PWM_CMD_SET_PERIOD:
        err = k3_pwm_apply(pwm, cfg->period, pwm->pulse, pwm->enabled);
        break;
    case PWM_CMD_SET_PULSE:
        err = k3_pwm_apply(pwm, pwm->period, cfg->pulse, pwm->enabled);
        break;
    case PWM_CMD_ENABLE:
        err = pwm->enabled ? RT_EOK :
            k3_pwm_apply(pwm, pwm->period, pwm->pulse, RT_TRUE);
        break;
    case PWM_CMD_DISABLE:
        if (pwm->enabled)
        {
            k3_pwm_write(pwm, K3_PWM_DC, 0);
            k3_pwm_clocks_off(pwm);
            pwm->enabled = RT_FALSE;
        }
        err = RT_EOK;
        break;
    case PWM_CMD_GET:
        if (!pwm->period)
            err = -RT_EINVAL;
        else
        {
            cfg->period = pwm->actual_period;
            cfg->pulse = pwm->actual_pulse;
            cfg->complementary = RT_FALSE;
            cfg->phase = cfg->dead_time = 0;
            err = RT_EOK;
        }
        break;
    case PWMN_CMD_DISABLE:
        /* rt_pwm_enable(channel > 0) first disables complementary output. */
        err = RT_EOK;
        break;
    default:
        err = -RT_ENOSYS;
        break;
    }
    rt_mutex_release(&pwm->lock);
    return err;
}

static const struct rt_pwm_ops k3_pwm_ops = { .control = k3_pwm_control };

static rt_err_t k3_pwm_probe(struct rt_platform_device *pdev)
{
    struct rt_device *dev = &pdev->parent;
    struct k3_pwm *pwm;
    rt_uint64_t size;
    rt_err_t err;
    int id;
    char name[RT_NAME_MAX];

    id = rt_ofw_get_alias_id(dev->ofw_node, "pwm");
    if (id < 0)
        return -RT_EINVAL;
    err = rt_dm_dev_get_address(dev, 0, RT_NULL, &size);
    if (err || size < 0x0c)
        return -RT_EINVAL;
    pwm = rt_calloc(1, sizeof(*pwm));
    if (!pwm)
        return -RT_ENOMEM;
    pwm->base = rt_dm_dev_iomap(dev, 0);
    pwm->func = rt_clk_get_by_name(dev, "func");
    pwm->bus = rt_clk_get_by_name(dev, "bus");
    pwm->reset = rt_reset_control_get_by_index(dev, 0);
    if (!pwm->base || rt_is_err_or_null(pwm->func) ||
        rt_is_err_or_null(pwm->bus) || rt_is_err_or_null(pwm->reset))
    {
        err = -RT_EIO;
        goto free_resources;
    }
    err = rt_pin_ctrl_confs_apply_by_name(dev, "default");
    if (err)
        goto free_resources;
    rt_ofw_prop_read_u32(dev->ofw_node, "spacemit,pwm-clock-rate", &pwm->clock_rate);
    pwm->fd_disabled = rt_ofw_prop_read_bool(dev->ofw_node, "k3,pwm-disable-fd");
    rt_snprintf(name, sizeof(name), "pwm%d", id);
    err = rt_mutex_init(&pwm->lock, name, RT_IPC_FLAG_PRIO);
    if (err)
        goto free_resources;
    err = rt_device_pwm_register(&pwm->pwm, name, &k3_pwm_ops, pwm);
    if (err)
    {
        rt_mutex_detach(&pwm->lock);
        goto free_resources;
    }
    dev->user_data = pwm;
    LOG_I("%s registered, channel 1; configure before enable", name);
    return RT_EOK;

free_resources:
    LOG_E("PWM probe failed: %d", (int)err);
    if (!rt_is_err_or_null(pwm->reset))
        rt_reset_control_put(pwm->reset);
    if (!rt_is_err_or_null(pwm->bus))
        rt_clk_put(pwm->bus);
    if (!rt_is_err_or_null(pwm->func))
        rt_clk_put(pwm->func);
    if (pwm->base)
        rt_iounmap(pwm->base);
    rt_free(pwm);
    return err;
}

static rt_err_t k3_pwm_remove(struct rt_platform_device *pdev)
{
    /* Consumers may retain the registered PWM pointer. No hot unplug. */
    RT_UNUSED(pdev);
    return -RT_ENOSYS;
}

static const struct rt_ofw_node_id k3_pwm_ids[] =
{
    { .compatible = "spacemit,k3-pwm" },
    { }
};

static struct rt_platform_driver k3_pwm_driver =
{
    .name = "k3-pwm",
    .ids = k3_pwm_ids,
    .probe = k3_pwm_probe,
    .remove = k3_pwm_remove,
};

static int k3_pwm_init(void)
{
    return rt_platform_driver_register(&k3_pwm_driver);
}
INIT_DEVICE_EXPORT(k3_pwm_init);
