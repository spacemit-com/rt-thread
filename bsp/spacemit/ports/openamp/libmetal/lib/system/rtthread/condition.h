/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __METAL_CONDITION__H__
#error "Include metal/condition.h instead of metal/rtthread/condition.h"
#endif

#ifndef __METAL_RTTHREAD_CONDITION__H__
#define __METAL_RTTHREAD_CONDITION__H__

#include <metal/mutex.h>
#include <metal/atomic.h>
#include <metal/assert.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct metal_condition {
	atomic_uintptr_t mptr; /**< mutex pointer */
	atomic_int v;          /**< condition variable value */
};

/** Static metal condition variable initialization. */
#define METAL_CONDITION_INIT	{ ATOMIC_VAR_INIT(0), ATOMIC_VAR_INIT(0) }

static inline void metal_condition_init(struct metal_condition *cv)
{
	atomic_init(&cv->mptr, 0);
	atomic_init(&cv->v, 0);
}

static inline int metal_condition_signal(struct metal_condition *cv)
{
	if (!cv)
		return -EINVAL;
	atomic_fetch_add(&cv->v, 1);
	return 0;
}

static inline int metal_condition_broadcast(struct metal_condition *cv)
{
	return metal_condition_signal(cv);
}

int metal_condition_wait(struct metal_condition *cv, metal_mutex_t *m);

#ifdef __cplusplus
}
#endif

#endif /* __METAL_RTTHREAD_CONDITION__H__ */
