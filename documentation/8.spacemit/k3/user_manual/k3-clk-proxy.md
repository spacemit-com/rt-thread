# RT-Smart / RT-Thread K3 时钟（CLK）使用文档

本文档说明 SpacemiT K3 平台上 RT-Thread / RT-Smart 侧的时钟子系统的使用方式。

K3 的时钟控制器（CRU/CCU）由 Linux 侧独占管理，RT-Thread 作为 AMP 中的 remote 核**不直接读写 CRU 寄存器**，
而是通过 RPMsg 把 `prepare` / `enable` / `set_rate` 等请求转发给 Linux 的 clock 服务执行。
因此本 BSP 的时钟是「代理（proxy）型 provider」：对上层暴露标准的 RT-Thread CLK 框架接口，
对下层通过 OpenAMP 走 RPC。

- 框架核心：`components/drivers/clk/clk.c`、`components/drivers/include/drivers/clk.h`
- BSP 实现：`bsp/spacemit/driver/cru_proxy/`
- 协议定义：`bsp/spacemit/include/spacemit_cru_proxy_protocol.h`
- 时钟 ID：`bsp/spacemit/board/k3/spacemit,k3-syscon.h`
- 传输层（RPMsg）：`bsp/spacemit/ports/drv_clk_service.c`、`bsp/spacemit/ports/drv_reset_service.c`

---

## 1. 总体架构

```
  消费方驱动（UART / I2C / SPI / …）
        │  clocks = <&proxy_apbc CLK_APBC_UART0>
        ▼
  RT-Thread CLK 框架        components/drivers/clk/clk.c
        │  rt_clk_prepare_enable() / set_rate() / get_rate()
        ▼
  spacemit_proxy_clk_ops    driver/cru_proxy/spacemit_clock_proxy.c
        │  打包 spacemit_clk_proxy_msg（小端）
        ▼
  proxy 传输层              driver/cru_proxy/spacemit_proxy_transport.c
        │  按 service 名分发 + 串行化
        ▼
  RPMsg endpoint "spacemit-clock"   ports/drv_clk_service.c
        │  rpmsg_send + 等待回包信号量
        ▼
  Linux 主机侧 clock 服务
```

关键设计点：

| 设计 | 说明 |
| --- | --- |
| **寄存器不共享** | RT-Thread 不访问 CRU 寄存器，全部经 Linux 侧执行，避免两侧竞争同一控制器 |
| **统一超时** | 单次 RPC 默认 1000 ms，可用 DTS `spacemit,rpc-timeout-ms` 覆盖 |
| **全局串行** | `proxy->rpc_lock` 保证同一时刻只有一个在途 RPC，回包按 `seq` 匹配 |
| **HELLO 握手** | 首次非 HELLO 请求前自动发一次 `SPACEMIT_CLK_OP_HELLO`；服务端重启后自动重新握手 |
| **错误映射** | Linux errno 数值经 `spacemit_proxy_map_status()` 转成 RT-Thread 负错误码 |

---

## 2. Kconfig 与依赖

`bsp/spacemit/driver/Kconfig`：

```kconfig
config BSP_USING_SPACEMIT_CRU_PROXY
    bool "Enable SpacemiT clock/reset proxy client"
    depends on RT_USING_OFW && RT_USING_CLK && RT_USING_RESET
    select RT_USING_MUTEX
    default y
```

`bsp/spacemit/ports/openamp/Kconfig`：

```kconfig
menuconfig BSP_USING_OPENAMP
    bool "Enable OpenAMP (remoteproc/rpmsg with Linux host)"
    select BSP_USING_MAILBOX
    default n
```

需要的配置项（`k3_defconfig` 中默认已打开）：

```
CONFIG_RT_USING_CLK=y
CONFIG_RT_USING_RESET=y
CONFIG_BSP_USING_SPACEMIT_CRU_PROXY=y
CONFIG_BSP_USING_OPENAMP=y      # 走 Linux 服务时必须打开，否则没有传输层
```

> **注意**：只打开 `BSP_USING_SPACEMIT_CRU_PROXY` 而不打开 `BSP_USING_OPENAMP`，provider 仍会注册，
> 但底层没有可用的 RPMsg 传输，任何时钟操作都会返回 `-RT_EIO`。可用 `cru_proxy service` 先确认。

---

## 3. 设备树

### 3.1 provider 节点

`bsp/spacemit/board/k3/k3-rtthread.dts` 中，`cru-proxy` 下每个子节点对应 Linux 侧一个 clock provider
（PLL / MPMU / APBC / APMU / DCIU / RCPU 各域）：

```dts
cru_proxy: cru-proxy {
    compatible = "spacemit,cru-proxy";
    spacemit,client-id = <1>;
    spacemit,rpc-timeout-ms = <1000>;
    status = "okay";

    proxy_pll: pll {
        #clock-cells = <1>;
        spacemit,clock-provider-id = <0>;
        spacemit,clock-count = <K3_PLL_NR_CLKS>;
    };

    proxy_apbc: apbc {
        #clock-cells = <1>;
        #reset-cells = <1>;
        spacemit,clock-provider-id = <2>;
        spacemit,reset-provider-id = <1>;
        spacemit,clock-count = <K3_APBC_NR_CLKS>;
        spacemit,reset-count = <K3_APBC_NR_RESETS>;
    };
    /* … 其余域同理 … */
};
```

属性含义：

| 属性 | 位置 | 含义 |
| --- | --- | --- |
| `spacemit,client-id` | 根节点 | 客户端标识，随每个报文发送；Linux 侧据此区分调用者。默认 `1` |
| `spacemit,rpc-timeout-ms` | 根节点 | 单次 RPC 超时，单位 ms，默认 `1000`，`0` 视为默认值 |
| `#clock-cells` | 子节点 | 存在即表示该域导出时钟，cell 数为 1（本地 ID） |
| `#reset-cells` | 子节点 | 存在即表示该域导出复位 |
| `spacemit,clock-provider-id` | 子节点 | 该域在 Linux 侧的 provider 编号，随请求发送 |
| `spacemit,clock-count` | 子节点 | 该域时钟个数，用于在本地一次性建满所有 cell |
| `spacemit,reset-provider-id` / `spacemit,reset-count` | 子节点 | 复位侧的对应编号与数量 |

探测时驱动会遍历 `cru-proxy` 的**可用**子节点，凡带 `#clock-cells` 或 `#reset-cells` 的都会注册。
缺 `spacemit,clock-provider-id` 或 `spacemit,clock-count` 会直接 `-RT_EINVAL`，导致整个 probe 失败并回滚。

### 3.2 K3 各域 provider 编号

| 域（DTS 标签） | clock-provider-id | reset-provider-id | 时钟数 |
| --- | --- | --- | --- |
| `proxy_pll` | 0 | — | 85（`K3_PLL_NR_CLKS`） |
| `proxy_mpmu` | 1 | 0 | 54 |
| `proxy_apbc` | 2 | 1 | 142 |
| `proxy_apmu` | 3 | 2 | 98 |
| `proxy_dciu` | 4 | 3 | 4 |
| `proxy_rcpu_sysctrl` | 5 | 4 | 24 |
| `proxy_rcpu_uartctrl` | 6 | 5 | 12 |
| `proxy_rcpu_i2sctrl` | 7 | 6 | 10 |
| `proxy_rcpu_spictrl` | 8 | 7 | 6 |
| `proxy_rcpu_i2cctrl` | 9 | 8 | 6 |
| `proxy_rpmu` | 10 | 9 | 18 |
| `proxy_rcpu_pwmctrl` | 11 | 10 | 10 |
| `proxy_apbc2` | 12 | 11 | 13 |

时钟/复位 ID 宏定义在 `bsp/spacemit/board/k3/spacemit,k3-syscon.h`，命名与 Linux dt-bindings 一致
（如 `CLK_APBC_RTC = 71`、`RESET_APBC_RTC = 34`）。

> `proxy_pll` 不导出复位（无 `#reset-cells`），所以它是唯一 `has_reset = false` 的域。

### 3.3 消费方节点

消费方按标准 CLK 框架写法引用，无需任何 proxy 专有属性：

```dts
uart0: serial@d4017000 {
    compatible = "spacemit,k3-uart";
    reg = <0x0 0xd4017000 0x0 0x100>;
    clocks = <&proxy_apbc CLK_APBC_UART0>, <&proxy_apbc CLK_APBC_UART0_BUS>;
    clock-names = "baudclk", "apb_pclk";
    resets = <&proxy_apbc RESET_APBC_UART0>;
    reset-names = "uart";
    status = "okay";
};
```

`assigned-clocks` / `assigned-clock-rates` / `assigned-clock-parents` 同样支持，
由 `rt_ofw_clk_set_defaults()` 在 provider 注册时应用。

---

## 4. 驱动侧使用（C API）

### 4.1 最常见流程

```c
struct rt_clk *clk, *pclk;

clk  = rt_ofw_get_clk_by_name(np, "baudclk");
pclk = rt_ofw_get_clk_by_name(np, "apb_pclk");
if (rt_is_err(clk) || rt_is_err(pclk))
    return -RT_ENOENT;              /* 返回的是 ERR_PTR，要用 rt_is_err 判断 */

if (rt_clk_prepare_enable(pclk))    /* prepare + enable，refcount 累加 */
    goto err;
if (rt_clk_prepare_enable(clk))
    goto err_disable_pclk;

rt_uint32_t rate = rt_clk_get_rate(clk);   /* 向 Linux 查询实际频率 */

/* remove / 错误路径，反序关闭 */
rt_clk_disable_unprepare(clk);
rt_clk_disable_unprepare(pclk);
rt_clk_put(clk);
rt_clk_put(pclk);
```

也可以对设备句柄使用 `rt_clk_get_by_name(dev, name)` / `rt_clk_get_array(dev)`，语义相同。

### 4.2 本代理实现的 ops

`spacemit_proxy_clk_ops` 只实现了：

| op | 行为 |
| --- | --- |
| `prepare` / `unprepare` | 发 `PREPARE` / `UNPREPARE` |
| `enable` / `disable` | 发 `ENABLE` / `DISABLE` |
| `recalc_rate` | 发 `GET_STATE`，把返回值写入 `cell->rate` 并返回 |
| `set_rate` | 发 `SET_RATE`，成功后更新 `cell->rate` |

**未实现**：`round_rate`、`is_enabled`、`is_prepared`、`set_parent`、`get_parent`、`set_phase`、`get_phase`。

由此带来几个实际限制：

1. **不支持换父**。proxy cell 没有 `parent_names`，`rt_clk_get_parent()` 返回 `RT_NULL`；
   `rt_clk_set_parent()` 会被核心判为 `cell->parents_nr <= 1` 而直接返回 `-RT_EINVAL`。
   频率只能整体设定（`set_rate`），不能指定走哪个 PLL。
2. **相位接口空转**。`rt_clk_set_phase()` 返回 `-RT_ENOSYS`，`rt_clk_get_phase()` 返回 `0`。
3. **rate 是缓存值**。框架优先读 `cell->rate`；只有缓存为 0 或带 `RT_CLK_F_GET_RATE_NOCACHE`
   才会再次触发 `GET_STATE` RPC。若 Linux 侧异步改了频率，RT-Thread 侧需要显式
   `rt_clk_set_rate()` 或把 `RT_CLK_F_GET_RATE_NOCACHE` 加到 cell flags 上才会重新查询。
4. **`list_clk` 里没有 consumer 信息**。proxy cell 不设置 `dev_id` / `con_id`，
   所以输出固定显示 `deviceless` / `no_connection_id`；cell 名称形如 `proxy-clk-<provider>-<id>`。
   想确认某个 ID 对应哪个时钟，要看 DTS 引用和 `spacemit,k3-syscon.h` 里的宏名。

### 4.3 错误码

`spacemit_proxy_map_status()` 把服务端返回的（负）errno 映射为：

| Linux errno | RT-Thread |
| --- | --- |
| `EINVAL` (22) | `-RT_EINVAL` |
| `ENODEV` (19) / `EIO` (5) | `-RT_EIO` |
| `ETIMEDOUT` (110) | `-RT_ETIMEOUT` |
| `EOPNOTSUPP` (95) | `-RT_ENOSYS` |
| `EBUSY` (16) | `-RT_EBUSY` |
| `ENOMEM` (12) | `-RT_ENOMEM` |
| 其他 | `-RT_ERROR` |

本地失败：传输层未注册 / 服务未就绪 → `-RT_EIO`；回包长度、版本、opcode 或 `seq` 不匹配 → `-RT_EIO`；
超时 → `-RT_ETIMEOUT`。RPC 超时后该 `seq` 的回包会被丢弃（不会误当作后续请求的结果）。

---

## 5. MSH 调试命令

### 5.1 框架命令

```text
msh />list_clk
```

打印所有已注册 cell：名称、enable/prepare 计数、频率、consumer 的 `dev_id`/`con_id`、父时钟。
这是确认 provider 是否注册成功、引用计数是否配平的第一手段。

### 5.2 proxy 命令

```text
msh />cru_proxy service
msh />cru_proxy clk <op> <provider> <id> [rate]
msh />cru_proxy reset <op> <provider> <id>
msh />cru_proxy api status|release
msh />cru_proxy api clk <op> [rate]
msh />cru_proxy api reset <op>
```

**`cru_proxy service`** — 显示两个 RPMsg 服务端是否就绪：

```text
msh />cru_proxy service
clock=1 reset=1
```

**`cru_proxy clk/reset`** — 绕过 CLK 框架，直接按 (provider, local_id) 发原始 RPC，
用于区分「框架问题」还是「服务端问题」：

```text
msh />cru_proxy clk state 2 71
clock err=0 rate=32768 prepare=0 enable=0 flags=0x0

msh />cru_proxy clk enable 2 71
clock err=0 rate=32768 prepare=0 enable=1 flags=0x0

msh />cru_proxy clk rate 2 71 24000000
clock err=0 rate=24000000 prepare=0 enable=0 flags=0x0
```

`<op>` 取值：`state`、`prepare`、`unprepare`、`enable`、`disable`、`rate`（复位侧：`state`、`assert`、`deassert`、`reset`）。
数字参数用 `strtoul(..., 0)` 解析，**支持 `0x` 前缀**。

**`cru_proxy api`** — 走完整 CLK / reset 框架 API，需要一个测试用的 DTS 节点：

```dts
proxy_test: proxy-test {
    compatible = "spacemit,cru-proxy-test";
    clocks = <&proxy_apbc CLK_APBC_RTC>;
    clock-names = "test";
    resets = <&proxy_apbc RESET_APBC_RTC>;
    reset-names = "test";
    status = "okay";
};
```

```text
msh />cru_proxy api clk prepare_enable
api clk op=prepare_enable err=0 prepare=1 enable=1 rate=32768
msh />cru_proxy api clk rate 24000000
api clk op=rate err=0 prepare=1 enable=1 rate=24000000
msh />cru_proxy api status
api clk prepare=1 enable=1 rate=24000000
api reset status=0 id=34
msh />cru_proxy api release
api handles released
```

`cru_proxy api` 会把取到的 `rt_clk` / reset 句柄缓存在 `proxy_api_test` 里，
跨命令保持状态；换测试目标前建议先 `cru_proxy api release`。

---

## 6. 传输层与协议

### 6.1 RPMsg 服务

| 服务名 | 宏 | 对端 |
| --- | --- | --- |
| `spacemit-clock` | `SPACEMIT_CLK_PROXY_SERVICE` | Linux clock 服务 |
| `spacemit-reset` | `SPACEMIT_RESET_PROXY_SERVICE` | Linux reset 服务 |

两个 endpoint 在 `ports/drv_openamp.c` 的 `rtt-amp` 探测成功、`rpmsg_init_vdev()` 之后创建：

```c
ret = spacemit_clock_rpmsg_service_init(&dev->rvdev.rdev);
ret = spacemit_reset_rpmsg_service_init(&dev->rvdev.rdev);
```

`spacemit_proxy_transport` 是一个小型注册表（最多 4 个 service），按名字查找传输实现。
注册/注销与在途请求有引用计数（`users` / `removing` / `idle` 信号量），
保证注销时不会打断正在进行的事务。

### 6.2 报文字段

请求 `struct spacemit_clk_proxy_msg`（36 字节，`packed`，全部小端）：

| 字段 | 说明 |
| --- | --- |
| `version` | 协议版本，当前 `1` |
| `opcode` | 操作码 |
| `seq` | 单调递增序号，按 service 独立计数 |
| `client_id` | 来自 DTS `spacemit,client-id` |
| `provider` | 域编号 |
| `local_id` | 域内时钟/复位 ID |
| `rate` | 目标频率（`SET_RATE` 用） |
| `parent_provider` / `parent_local_id` | 预留（父时钟），当前固定 `SPACEMIT_PROXY_ID_INVALID` = `0xffffffff` |

响应 `struct spacemit_clk_proxy_rsp`（40 字节）：

| 字段 | 说明 |
| --- | --- |
| `status` | 0 成功，否则为负 errno 的数值形式 |
| `rate` | 当前频率 |
| `parent_provider` / `parent_local_id` | 当前父时钟 |
| `prepare_count` / `enable_count` | Linux 侧引用计数 |
| `flags` | 见 `SPACEMIT_CLK_PROXY_FLAG_*` |

`opcode`：

```text
HELLO=0  GET_STATE  PREPARE  UNPREPARE  ENABLE  DISABLE  SET_RATE  SET_PARENT  ON  OFF
```

当前 RT-Thread 侧只发出 `HELLO`、`GET_STATE`、`PREPARE`、`UNPREPARE`、`ENABLE`、`DISABLE`、`SET_RATE`；
`SET_PARENT` / `ON` / `OFF` 在协议里保留，`cru_proxy` 命令也没有对应入口。

`opcode`、`seq`、`version` 三者都必须与请求一致，否则回包被丢弃并返回 `-RT_EIO`；
`seq` 校验可防止**超时后迟到的回包**完成一个更晚的请求。

---

## 7. 常见问题排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| `cru_proxy service` 显示 `clock=0` | Linux 服务未启动 / 未加载 rpmsg 驱动 / OpenAMP 未起来 | 先在 Linux 侧确认 clock 服务；检查 `BSP_USING_OPENAMP` 与 mailbox 配置 |
| 所有时钟操作返回 `-RT_EIO` | 传输层未注册或服务掉线（`clk_ready` 被清零后重新握手也失败） | `cru_proxy service` 确认；必要时重启 Linux 侧服务 |
| 返回 `-RT_ETIMEOUT` | 单次 RPC 超过 1000 ms（对端被调度延迟、共享内存争用） | 在 DTS 上调大 `spacemit,rpc-timeout-ms` |
| 返回 `-RT_ENOSYS` | 请求了未实现的能力（如换父、读相位）或服务端不支持该操作 | 改由 Linux 侧配置，或换用 `ON`/`OFF` 类操作 |
| `cru_proxy` 里正常、`cru_proxy api` 失败 | DTS 缺 `spacemit,cru-proxy-test` 节点或 `clock-names` 不叫 `test` | 按 5.2 补测试节点 |
| `list_clk` 看不到任何 cell | `cru-proxy` probe 失败（`cru_proxy` 未注册） | 查启动日志是否有 provider 注册失败 / 回滚信息 |
| `prepare`/`enable` 计数不归零 | 驱动 remove 路径漏了 `rt_clk_disable_unprepare()` | 检查驱动退出路径；`list_clk` 对照计数 |
| 报错 `CRU proxy rollback incomplete` | 某个 provider 注销失败，已注册对象仍指向 proxy 内存 | 属于严重状态，需查看具体卸载失败原因后再重启 |

**调参建议**：先在 Linux 侧用 `clk_summary` 确认目标时钟存在且命名对得上，
再用 `cru_proxy clk state <provider> <id>` 从 RT-Thread 侧验证同一 ID 是否可达。
两侧都对上了，再接消费方驱动。

---

## 8. 注意事项

- **不要在中断里调用** `rt_clk_prepare()` / `rt_clk_prepare_enable()`：底层会取互斥量并阻塞等回包。
  `enable` / `disable` 虽然框架上更快，但在本代理实现里同样是同步 RPC，也应避免在 ISR 中调用。
- **`rt_clk_put()` 不会关闭时钟**，只释放消费方句柄。顺序应是先 `rt_clk_disable_unprepare()`，再 `rt_clk_put()`。
- **引用计数是 Linux 侧的真实状态**，RT-Thread 侧 `cell->prepare_count` / `enable_count` 由框架维护，
  两者在正常情况下同步；若不一致，通常是本侧有泄漏，或 Linux 侧有别的消费者（此时计数偏高属正常）。
- **不要绕过 proxy 直接写 CRU 寄存器**，会与 Linux 侧状态失配。
- `provider` / `local_id` 是**协议 ABI 的一部分**，改动协议结构体（`version`）或 ID 编号需要两侧同步升级；
  文件里的 `RT_STATIC_ASSERT` 会对报文长度做编译期校验。
