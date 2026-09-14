/*
 * Copyright (c) 2025, SpacemiT
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SpacemiT K3 hardware spinlock provider API.
 *
 * The block implements a fixed number of locks; one lock is taken and released
 * as a unit. A caller that holds a lock must release it.
 */
#ifndef __HWSPINLOCK_K3_H__
#define __HWSPINLOCK_K3_H__

#include <rtthread.h>

/*
 * Number of locks implemented by the registered block, 0 when no block is
 * registered.
 */
rt_uint32_t k3_hwspinlock_count(void);

/*
 * Take the lock @id. Returns RT_EOK when the lock was taken, -RT_EBUSY when it
 * is held, -RT_EINVAL when @id is not a lock of the registered block.
 */
rt_err_t k3_hwspinlock_trylock(rt_uint32_t id);

/*
 * Release the lock @id. Returns RT_EOK when it was released, -RT_EINVAL when
 * @id is not a lock of the registered block.
 */
rt_err_t k3_hwspinlock_unlock(rt_uint32_t id);

#endif /* __HWSPINLOCK_K3_H__ */
