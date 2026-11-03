/*
 * SOEM OSAL definitions for RT-Thread / RT-Smart.
 */
#ifndef _osal_defs_
#define _osal_defs_

#ifdef __cplusplus
extern "C" {
#endif

#include <rtthread.h>
#include <time.h>

#ifdef EC_DEBUG
#define EC_PRINT(...) rt_kprintf(__VA_ARGS__)
#else
#define EC_PRINT(...) do { } while (0)
#endif

#ifndef OSAL_PACKED
#define OSAL_PACKED_BEGIN
#define OSAL_PACKED __attribute__((__packed__))
#define OSAL_PACKED_END
#endif

#define ec_timet            struct timespec
#define OSAL_THREAD_HANDLE  rt_thread_t
#define OSAL_THREAD_FUNC    void
#define OSAL_THREAD_FUNC_RT void
#define osal_mutext         struct rt_mutex

#ifdef __cplusplus
}
#endif

#endif /* _osal_defs_ */
