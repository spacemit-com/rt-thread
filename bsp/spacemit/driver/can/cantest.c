/*
 * Copyright (c) 2026, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * MSH test command for the K3 FlexCAN driver (cantest).  Kept in its own file
 * so the test scaffolding does not clutter can-k3.c.
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/dev_can.h>

#include "can-k3.h"

#ifdef RT_USING_FINSH
#include <finsh.h>

static struct rt_semaphore _can_lb_rx_sem;

/* ------------------------------------------------------------------ */
/* Status dump for the cantest command (see cantest.c)                */
/* ------------------------------------------------------------------ */
static void k3_can_dump_status(rt_device_t dev)
{
    struct rt_can_device *can_dev = (struct rt_can_device *)dev;
    struct k3_can *can = to_k3_can(can_dev);
    volatile struct k3_flexcan_regs *regs = can->regs;
    rt_uint32_t esr = reg_rd(&regs->esr);
    rt_uint32_t ecr = reg_rd(&regs->ecr);
    rt_uint32_t mcr = reg_rd(&regs->mcr);
    rt_uint32_t ctrl = reg_rd(&regs->ctrl);
    rt_uint32_t flt = (esr & FLEXCAN_ESR_FLT_CONF_MASK) >> FLEXCAN_ESR_FLT_CONF_SHIFT;
    const char *flt_s = flt == 0 ? "ACTIVE" : flt == 1 ? "PASSIVE" : "BUS-OFF";

    rt_kprintf("STATUS: esr=0x%08x ecr=0x%08x mcr=0x%08x ctrl=0x%08x\n",
               esr, ecr, mcr, ctrl);
    rt_kprintf("  flt_conf=%s  tx_err_cnt=%u rx_err_cnt=%u\n",
               flt_s, (ecr >> 8) & 0xff, ecr & 0xff);
    rt_kprintf("  ack_err=%u crc_err=%u frm_err=%u stf_err=%u bit1_err=%u bit0_err=%u\n",
               !!(esr & FLEXCAN_ESR_ACK_ERR), !!(esr & FLEXCAN_ESR_CRC_ERR),
               !!(esr & FLEXCAN_ESR_FRM_ERR), !!(esr & FLEXCAN_ESR_STF_ERR),
               !!(esr & FLEXCAN_ESR_BIT1_ERR), !!(esr & FLEXCAN_ESR_BIT0_ERR));
    rt_kprintf("  twrn=%u rwrn=%u boff_int=%u idle=%u\n",
               !!(esr & FLEXCAN_ESR_TX_WRN), !!(esr & FLEXCAN_ESR_RX_WRN),
               !!(esr & FLEXCAN_ESR_BOFF_INT), !!(esr & FLEXCAN_ESR_IDLE));
}

static rt_err_t _can_lb_rx_ind(rt_device_t dev, rt_size_t size)
{
    rt_sem_release(&_can_lb_rx_sem);
    return RT_EOK;
}

static rt_uint32_t _can_parse_u32(const char *s)
{
    rt_uint32_t v = 0;
    int base = 10;

    if (!s)
        return 0;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
    {
        base = 16;
        s += 2;
    }
    while (*s)
    {
        int d;
        if (*s >= '0' && *s <= '9')
            d = *s - '0';
        else if (*s >= 'a' && *s <= 'f')
            d = *s - 'a' + 10;
        else if (*s >= 'A' && *s <= 'F')
            d = *s - 'A' + 10;
        else
            break;
        v = v * (rt_uint32_t)base + (rt_uint32_t)d;
        s++;
    }
    return v;
}

static void _can_dump_msg(const char *tag, const struct rt_can_msg *m)
{
    rt_uint32_t i;

#ifdef RT_CAN_USING_CANFD
    rt_kprintf("%s id=0x%x %s len=%u%s data:", tag, m->id,
               m->ide == RT_CAN_EXTID ? "ext" : "std", m->len,
               m->fd_frame ? " fd" : "");
#else
    rt_kprintf("%s id=0x%x %s len=%u data:", tag, m->id,
               m->ide == RT_CAN_EXTID ? "ext" : "std", m->len);
#endif
    for (i = 0; i < m->len; i++)
        rt_kprintf(" %02x", m->data[i]);
    rt_kprintf("\n");
}

/* loopback self-test: send one frame and read it back, comparing byte by byte.
 * Returns 0 on pass. */
static int _can_loopback(rt_device_t dev, int fd)
{
    struct rt_can_msg tx, rx;
    rt_err_t err;
    rt_ssize_t n;
    rt_uint32_t i;
    int ret = -1;

    if (fd)
    {
#ifdef RT_CAN_USING_CANFD
        err = rt_device_control(dev, RT_CAN_CMD_SET_CANFD, (void *)(rt_ubase_t)1);
        if (err != RT_EOK)
        {
            rt_kprintf("enable CAN-FD failed %d\n", err);
            return -1;
        }
#else
        rt_kprintf("CAN-FD not enabled\n");
        return -1;
#endif
    }

    err = rt_device_control(dev, RT_CAN_CMD_SET_MODE,
                            (void *)(rt_ubase_t)RT_CAN_MODE_LOOPBACK);
    if (err != RT_EOK)
    {
        rt_kprintf("set loopback mode failed %d\n", err);
        return -1;
    }

    rt_sem_init(&_can_lb_rx_sem, "canlb", 0, RT_IPC_FLAG_FIFO);
    rt_device_set_rx_indicate(dev, _can_lb_rx_ind);

    rt_memset(&tx, 0, sizeof(tx));
    tx.id = 0x123;
    tx.ide = RT_CAN_STDID;
    tx.rtr = RT_CAN_DTR;
#ifdef RT_CAN_USING_CANFD
    if (fd)
    {
        tx.fd_frame = 1;
        tx.len = 64;
    }
    else
#endif
        tx.len = 8;
    for (i = 0; i < tx.len; i++)
        tx.data[i] = (rt_uint8_t)i;

    n = rt_device_write(dev, 0, &tx, sizeof(tx));
    if (n != sizeof(tx))
    {
        rt_kprintf("send failed %d\n", (int)n);
        goto out;
    }

    if (rt_sem_take(&_can_lb_rx_sem, rt_tick_from_millisecond(1000)) != RT_EOK)
    {
        rt_kprintf("rx timeout\n");
        goto out;
    }

    rt_memset(&rx, 0, sizeof(rx));
    n = rt_device_read(dev, 0, &rx, sizeof(rx));
    if (n != sizeof(rx))
    {
        rt_kprintf("read failed %d\n", (int)n);
        goto out;
    }

    if (rx.id != tx.id || rx.ide != tx.ide || rx.rtr != tx.rtr ||
        rx.len != tx.len
#ifdef RT_CAN_USING_CANFD
        || rx.fd_frame != tx.fd_frame
#endif
       )
    {
        _can_dump_msg("loopback FAIL tx:", &tx);
        _can_dump_msg("loopback FAIL rx:", &rx);
        goto out;
    }
    for (i = 0; i < tx.len; i++)
    {
        if (rx.data[i] != tx.data[i])
        {
            rt_kprintf("loopback FAIL data[%u] tx=0x%02x rx=0x%02x\n",
                       i, tx.data[i], rx.data[i]);
            goto out;
        }
    }

    _can_dump_msg("loopback PASS", &rx);
    ret = 0;

out:
    rt_device_set_rx_indicate(dev, RT_NULL);
    rt_sem_detach(&_can_lb_rx_sem);
    return ret;
}

/* Send one frame in normal mode (classic or FD), data auto-filled 0,1,2...
 * baud/dbitrate == 0 leave the current setting unchanged. */
static int _can_send(rt_device_t dev, rt_uint32_t id, int fd, rt_uint32_t len,
                     rt_uint32_t baud, rt_uint32_t dbitrate, int brs)
{
    struct rt_can_msg tx;
    rt_err_t err;
    rt_ssize_t n;
    rt_uint32_t i;

    if (baud)
    {
        err = rt_device_control(dev, RT_CAN_CMD_SET_BAUD, (void *)(rt_ubase_t)baud);
        if (err != RT_EOK)
        {
            rt_kprintf("set baud %u failed %d\n", baud, err);
            return -1;
        }
    }

    /* Ensure normal mode (a leftover loopback would loop our own frame back into
     * RX and crash when only TX is opened). */
    err = rt_device_control(dev, RT_CAN_CMD_SET_MODE,
                            (void *)(rt_ubase_t)RT_CAN_MODE_NORMAL);
    if (err != RT_EOK)
    {
        rt_kprintf("set normal mode failed %d\n", err);
        return -1;
    }

    if (fd)
    {
#ifdef RT_CAN_USING_CANFD
        err = rt_device_control(dev, RT_CAN_CMD_SET_CANFD, (void *)(rt_ubase_t)1);
        if (err != RT_EOK)
        {
            rt_kprintf("enable CAN-FD failed %d\n", err);
            return -1;
        }
        if (dbitrate)
        {
            err = rt_device_control(dev, RT_CAN_CMD_SET_BAUD_FD, (void *)(rt_ubase_t)dbitrate);
            if (err != RT_EOK)
            {
                rt_kprintf("set fd dbitrate %u failed %d\n", dbitrate, err);
                return -1;
            }
        }
        if (len > 64)
            len = 64;
#else
        rt_kprintf("CAN-FD not enabled\n");
        return -1;
#endif
    }
    else if (len > 8)
        len = 8;

    rt_memset(&tx, 0, sizeof(tx));
    tx.id = id;
    tx.ide = RT_CAN_STDID;
    tx.rtr = RT_CAN_DTR;
    tx.len = (rt_uint8_t)len;
#ifdef RT_CAN_USING_CANFD
    if (fd)
    {
        tx.fd_frame = 1;
        tx.brs = brs ? 1 : 0;
    }
#endif
    for (i = 0; i < len; i++)
        tx.data[i] = (rt_uint8_t)i;

    n = rt_device_write(dev, 0, &tx, sizeof(tx));
    if (n != sizeof(tx))
    {
        rt_kprintf("send failed %d\n", (int)n);
        k3_can_dump_status(dev);
        return -1;
    }

    _can_dump_msg("sent", &tx);
    return 0;
}

static int _can_recv(rt_device_t dev, rt_int32_t timeout_ms)
{
    struct rt_can_msg rx;
    rt_ssize_t n;
    rt_tick_t timeout;

    timeout = (timeout_ms > 0) ? rt_tick_from_millisecond(timeout_ms) : RT_WAITING_FOREVER;

    rt_sem_init(&_can_lb_rx_sem, "canlb", 0, RT_IPC_FLAG_FIFO);
    rt_device_set_rx_indicate(dev, _can_lb_rx_ind);

    rt_kprintf("listening...\n");
    for (;;)
    {
        if (rt_sem_take(&_can_lb_rx_sem, timeout) != RT_EOK)
        {
            rt_kprintf("recv timeout\n");
            break;
        }
        /* drain all pending frames */
        for (;;)
        {
            rt_memset(&rx, 0, sizeof(rx));
            n = rt_device_read(dev, 0, &rx, sizeof(rx));
            if (n != sizeof(rx))
                break;
            _can_dump_msg("recv", &rx);
        }
    }

    rt_device_set_rx_indicate(dev, RT_NULL);
    rt_sem_detach(&_can_lb_rx_sem);
    return 0;
}

static void cantest(int argc, char **argv)
{
    const char *devname = "d4034000.fdcan";
    const char *sub = (argc >= 2) ? argv[1] : "lb";
    rt_device_t dev;
    rt_err_t err;

    dev = rt_device_find(devname);
    if (!dev)
    {
        rt_kprintf("cantest: device '%s' not found\n", devname);
        return;
    }

    if (rt_strcmp(sub, "lb") == 0)
    {
        int fd = (argc >= 3 && rt_strcmp(argv[2], "fd") == 0);
        err = rt_device_open(dev, RT_DEVICE_FLAG_INT_RX | RT_DEVICE_FLAG_INT_TX);
        if (err != RT_EOK)
        {
            rt_kprintf("cantest: open failed %d\n", err);
            return;
        }
        _can_loopback(dev, fd);
        rt_device_set_rx_indicate(dev, RT_NULL);
        rt_device_close(dev);
    }
    else if (rt_strcmp(sub, "send") == 0)
    {
        rt_uint32_t id = (argc >= 3) ? _can_parse_u32(argv[2]) : 0x123;
        rt_uint32_t len = (argc >= 4) ? _can_parse_u32(argv[3]) : 8;
        rt_uint32_t baud = (argc >= 5) ? _can_parse_u32(argv[4]) : 0;
        err = rt_device_open(dev, RT_DEVICE_FLAG_INT_TX);
        if (err != RT_EOK)
        {
            rt_kprintf("cantest: open failed %d\n", err);
            return;
        }
        _can_send(dev, id, 0, len, baud, 0, 0);
        rt_device_close(dev);
    }
    else if (rt_strcmp(sub, "sendfd") == 0)
    {
        rt_uint32_t id = (argc >= 3) ? _can_parse_u32(argv[2]) : 0x123;
        rt_uint32_t len = (argc >= 4) ? _can_parse_u32(argv[3]) : 64;
        rt_uint32_t baud = (argc >= 5) ? _can_parse_u32(argv[4]) : 0;
        rt_uint32_t dbitrate = (argc >= 6) ? _can_parse_u32(argv[5]) : 0;
        int brs = (argc >= 7) ? (rt_strcmp(argv[6], "brs") == 0) : 0;
        err = rt_device_open(dev, RT_DEVICE_FLAG_INT_TX);
        if (err != RT_EOK)
        {
            rt_kprintf("cantest: open failed %d\n", err);
            return;
        }
        _can_send(dev, id, 1, len, baud, dbitrate, brs);
        rt_device_close(dev);
    }
    else if (rt_strcmp(sub, "recv") == 0)
    {
        rt_int32_t timeout_ms = (argc >= 3) ? (rt_int32_t)_can_parse_u32(argv[2]) : 5000;
        rt_uint32_t baud = (argc >= 4) ? _can_parse_u32(argv[3]) : 0;
        rt_uint32_t dbitrate = (argc >= 5) ? _can_parse_u32(argv[4]) : 0;
        err = rt_device_open(dev, RT_DEVICE_FLAG_INT_RX);
        if (err != RT_EOK)
        {
            rt_kprintf("cantest: open failed %d\n", err);
            return;
        }
        if (baud)
            rt_device_control(dev, RT_CAN_CMD_SET_BAUD, (void *)(rt_ubase_t)baud);

        rt_device_control(dev, RT_CAN_CMD_SET_MODE, (void *)(rt_ubase_t)RT_CAN_MODE_NORMAL);

#ifdef RT_CAN_USING_CANFD
        /* dbitrate > 0 means FD RX is wanted: enable CANFD + set data-phase rate */
        if (dbitrate)
        {
            err = rt_device_control(dev, RT_CAN_CMD_SET_CANFD, (void *)(rt_ubase_t)1);
            if (err != RT_EOK)
            {
                rt_kprintf("enable CAN-FD failed %d\n", err);
                rt_device_close(dev);
                return;
            }
            err = rt_device_control(dev, RT_CAN_CMD_SET_BAUD_FD, (void *)(rt_ubase_t)dbitrate);
            if (err != RT_EOK)
            {
                rt_kprintf("set fd dbitrate %u failed %d\n", dbitrate, err);
                rt_device_close(dev);
                return;
            }
        }
#endif
        _can_recv(dev, timeout_ms);
        rt_device_close(dev);
    }
    else if (rt_strcmp(sub, "status") == 0)
    {
        err = rt_device_open(dev, RT_DEVICE_FLAG_INT_TX);
        if (err != RT_EOK)
        {
            rt_kprintf("cantest: open failed %d\n", err);
            return;
        }
        k3_can_dump_status(dev);
        rt_device_close(dev);
    }
    else
    {
        rt_kprintf("usage:\n"
                   "  cantest lb [fd]                 loopback self-test (fd=CAN-FD)\n"
                   "  cantest send <id> [len] [baud]  send classic frame (len<=8)\n"
                   "  cantest sendfd <id> [len] [baud] [dbitrate] [brs]  send CAN-FD frame\n"
                   "      dbitrate: FD data-phase bitrate in Hz (e.g. 2000000=2M, 5000000=5M)\n"
                   "      brs:      literal 'brs' enables bit-rate switching (BRS=1)\n"
                   "  cantest recv [timeout_ms] [baud] [dbitrate]  receive (default 5s, 0=forever)\n"
                   "      dbitrate: FD data-phase bitrate in Hz, enables CAN-FD RX (e.g. 2000000)\n"
                   "  cantest status                  dump ESR/ECR/MCR/CTRL\n"
                   "  baud in Hz, e.g. 1000000=1M, 500000, 250000, 125000. 0=keep default(1M)\n");
    }
}
MSH_CMD_EXPORT(cantest, CAN loopback/send/recv test);
#endif /* RT_USING_FINSH */
