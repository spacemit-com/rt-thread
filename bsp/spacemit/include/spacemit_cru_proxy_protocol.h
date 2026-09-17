/* SPDX-License-Identifier: Apache-2.0 */
#ifndef __SPACEMIT_CRU_PROXY_PROTOCOL_H__
#define __SPACEMIT_CRU_PROXY_PROTOCOL_H__

#include <rtthread.h>

#define SPACEMIT_CLK_PROXY_VERSION       1
#define SPACEMIT_CLK_PROXY_SERVICE       "spacemit-clock"
#define SPACEMIT_RESET_PROXY_VERSION     1
#define SPACEMIT_RESET_PROXY_SERVICE     "spacemit-reset"

#define SPACEMIT_PROXY_ID_INVALID        0xffffffffU

/*
 * Linux UAPI errno values used by the proxy wire protocol.  K3 is RISC-V and
 * its Linux asm/errno.h uses these asm-generic values:
 *
 *   include/uapi/asm-generic/errno-base.h: EIO=5, ENOMEM=12, EBUSY=16,
 *                                         ENODEV=19, EINVAL=22
 *   include/uapi/asm-generic/errno.h:      EOPNOTSUPP=95, ETIMEDOUT=110
 *
 * Linux service code should use its normal errno macros (for example,
 * -EINVAL) and write that negative result to status.  The status field is a
 * 32-bit unsigned wire field, so RT-Thread keeps the numeric values here
 * instead of including Linux errno headers.  These values are part of the
 * protocol ABI and must remain fixed if the server is ported to another arch.
 */
#define SPACEMIT_PROXY_ERRNO_EIO         5U
#define SPACEMIT_PROXY_ERRNO_ENOMEM      12U
#define SPACEMIT_PROXY_ERRNO_EBUSY       16U
#define SPACEMIT_PROXY_ERRNO_ENODEV      19U
#define SPACEMIT_PROXY_ERRNO_EINVAL      22U
#define SPACEMIT_PROXY_ERRNO_EOPNOTSUPP  95U
#define SPACEMIT_PROXY_ERRNO_ETIMEDOUT   110U

enum spacemit_clk_proxy_opcode
{
    SPACEMIT_CLK_OP_HELLO = 0,
    SPACEMIT_CLK_OP_GET_STATE,
    SPACEMIT_CLK_OP_PREPARE,
    SPACEMIT_CLK_OP_UNPREPARE,
    SPACEMIT_CLK_OP_ENABLE,
    SPACEMIT_CLK_OP_DISABLE,
    SPACEMIT_CLK_OP_SET_RATE,
    SPACEMIT_CLK_OP_SET_PARENT,
    SPACEMIT_CLK_OP_ON,
    SPACEMIT_CLK_OP_OFF,
};

#define SPACEMIT_CLK_PROXY_FLAG_PARENT_UNKNOWN (1U << 0)

struct spacemit_clk_proxy_msg
{
    rt_uint16_t version;
    rt_uint16_t opcode;
    rt_uint32_t seq;
    rt_uint32_t client_id;
    rt_uint32_t provider;
    rt_uint32_t local_id;
    rt_uint64_t rate;
    rt_uint32_t parent_provider;
    rt_uint32_t parent_local_id;
} __attribute__((packed));

struct spacemit_clk_proxy_rsp
{
    rt_uint16_t version;
    rt_uint16_t opcode;
    rt_uint32_t seq;
    rt_uint32_t status;
    rt_uint64_t rate;
    rt_uint32_t parent_provider;
    rt_uint32_t parent_local_id;
    rt_uint32_t prepare_count;
    rt_uint32_t enable_count;
    rt_uint32_t flags;
} __attribute__((packed));

enum spacemit_reset_proxy_opcode
{
    SPACEMIT_RESET_OP_HELLO = 0,
    SPACEMIT_RESET_OP_GET_STATE,
    SPACEMIT_RESET_OP_ASSERT,
    SPACEMIT_RESET_OP_DEASSERT,
    SPACEMIT_RESET_OP_RESET,
};

enum spacemit_reset_proxy_state
{
    SPACEMIT_RESET_STATE_UNKNOWN = 0,
    SPACEMIT_RESET_STATE_ASSERTED,
    SPACEMIT_RESET_STATE_DEASSERTED,
};

#define SPACEMIT_RESET_PROXY_FLAG_STATE_UNAVAILABLE (1U << 0)

struct spacemit_reset_proxy_msg
{
    rt_uint16_t version;
    rt_uint16_t opcode;
    rt_uint32_t seq;
    rt_uint32_t client_id;
    rt_uint32_t provider;
    rt_uint32_t local_id;
} __attribute__((packed));

struct spacemit_reset_proxy_rsp
{
    rt_uint16_t version;
    rt_uint16_t opcode;
    rt_uint32_t seq;
    rt_uint32_t status;
    rt_uint32_t state;
    rt_uint32_t flags;
} __attribute__((packed));

RT_STATIC_ASSERT(spacemit_clk_proxy_msg_size,
        sizeof(struct spacemit_clk_proxy_msg) == 36);
RT_STATIC_ASSERT(spacemit_clk_proxy_rsp_size,
        sizeof(struct spacemit_clk_proxy_rsp) == 40);
RT_STATIC_ASSERT(spacemit_reset_proxy_msg_size,
        sizeof(struct spacemit_reset_proxy_msg) == 20);
RT_STATIC_ASSERT(spacemit_reset_proxy_rsp_size,
        sizeof(struct spacemit_reset_proxy_rsp) == 20);

#endif
