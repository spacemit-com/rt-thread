/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_RTTHREAD_ERRNO__H__
#define __METAL_RTTHREAD_ERRNO__H__

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Define POSIX errno constants directly as numbers, matching RT-Thread's
 * non-LIBC errno values. This avoids circular dependency with kerrno.h.
 */
#define EINVAL      10  /* Invalid argument */
#define ENOMEM      5   /* No memory */
#define ENOENT      11  /* No entry */
#define ENODEV      19  /* No such device */
#define EEXIST      17  /* File exists */
#define ERANGE      34  /* Result too large */
#define ENXIO       6   /* No such device or address */
#define EBUSY       7   /* Busy */
#define EAGAIN      11  /* Try again (map to ENOENT as RT-Thread lacks EAGAIN) */
#define EACCES      13  /* Permission denied */
#define EFAULT      15  /* Bad address */
#define EIO         8   /* IO error */
#define ETIMEDOUT   2   /* Timed out */
#define ENOSPC      12  /* No space left */
#define EPERM       13  /* Operation not permitted */
#define ENOBUFS     16  /* No buffer space available */
#define EINTR       9   /* Interrupted system call */
#define ENOSYS      6   /* Function not implemented */

#ifdef __cplusplus
}
#endif

#endif /* __METAL_RTTHREAD_ERRNO__H__ */
