/*
 * Copyright (c) 2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OpenAMP configuration for RT-Thread on SpacemiT K3
 */

#ifndef __OPENAMP_CONF_H__
#define __OPENAMP_CONF_H__

/*
 * Virtqueue RX empty notification feature.
 * When enabled, remote side notifies host when RX buffers are returned.
 * For basic remoteproc/rpmsg operation, this can be disabled.
 */
#define VQ_RX_EMPTY_NOTIFY 0

#endif /* __OPENAMP_CONF_H__ */
