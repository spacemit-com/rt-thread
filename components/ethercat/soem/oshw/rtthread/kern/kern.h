/*
 * Compatibility shim for SOEM's generic RTK nicdrv implementation.
 * It maps the tiny RTK mutex/assert surface used by nicdrv.c to RT-Thread.
 */
#ifndef SOEM_RTTHREAD_KERN_COMPAT_H
#define SOEM_RTTHREAD_KERN_COMPAT_H

#include <rtthread.h>
#include <stdint.h>

/* SOEM RTK nicdrv.h stores mtx_t pointers in ecx_portt. */
typedef struct rt_mutex mtx_t;

static inline mtx_t *mtx_create(void)
{
    return (mtx_t *)rt_mutex_create("soem_nic", RT_IPC_FLAG_PRIO);
}

static inline void mtx_destroy(mtx_t *mutex)
{
    if (mutex != RT_NULL)
    {
        rt_mutex_delete((rt_mutex_t)mutex);
    }
}

static inline void mtx_lock(mtx_t *mutex)
{
    if (mutex != RT_NULL)
    {
        (void)rt_mutex_take((rt_mutex_t)mutex, RT_WAITING_FOREVER);
    }
}

static inline void mtx_unlock(mtx_t *mutex)
{
    if (mutex != RT_NULL)
    {
        (void)rt_mutex_release((rt_mutex_t)mutex);
    }
}

#ifndef ASSERT
#define ASSERT(expr) RT_ASSERT(expr)
#endif

/* nicdrv.c uses ntohs() only for the Ethernet source-address bookkeeping. */
static inline uint16_t soem_compat_ntohs(uint16_t value)
{
#ifdef EC_BIG_ENDIAN
    return value;
#else
    return (uint16_t)((value << 8) | (value >> 8));
#endif
}
#ifndef ntohs
#define ntohs(value) soem_compat_ntohs((uint16_t)(value))
#endif

/*
 * The RTK nicdrv implementation calls close(socket) although RT-Thread's raw
 * backend does not use sockets.  Route it to the board NIC close hook.
 * oshw_mac_close() is declared by oshw.h before any call site is compiled.
 */
#ifndef close
#define close(fd) ((void)(fd), oshw_mac_close())
#endif

#endif /* SOEM_RTTHREAD_KERN_COMPAT_H */
