# RT-Thread K3 I2C 使用文档

本文档说明 SpacemiT K3 平台上 RT-Thread / RT-Smart 侧 AP 域 TWSI（I2C）控制器的驱动实现与使用方式。

K3 采用 AMP 架构：TWSI 控制器寄存器由 RT-Thread 侧**直接本地访问**，而时钟与复位控制器（CRU/CCU）由 Linux 侧独占，RT-Thread 通过 CLK/Reset 框架 → CRU proxy → RPMsg 把 `prepare`/`enable`/`deassert` 请求转发给 Linux 执行。因此 I2C 驱动兼具两条完全独立的路径：数据通路闭环在 RT-Thread 本地，时钟/复位通路经过跨核代理。

主要特性：

- 支持 AP 域 I2C0 ~ I2C8（不含 I2C7），共 8 个控制器。
- 支持标准模式（≤ 100 kHz）与快速模式（≤ 400 kHz）；不支持高速（Hs）模式。
- 中断驱动逐字节状态机，支持多消息（repeated start）组合传输。
- 支持 SMBus Block Read（`RT_I2C_M_RECV_LEN`）。
- 具备总线忙检测、控制器软复位与总线时钟恢复（最多 9 个 SCL 脉冲）能力。
- 时钟与复位经 CRU proxy 走 RPMsg 由 Linux 侧执行，RT-Thread 不直接触碰 CRU 寄存器。

驱动文件：

| 文件 | 说明 |
| --- | --- |
| `bsp/spacemit/driver/i2c/i2c-k3.c` | I2C 控制器驱动主体 |
| `bsp/spacemit/driver/i2c/i2c-k3.h` | 寄存器定义与驱动私有数据结构 |
| `bsp/spacemit/driver/i2c/i2c-test.c` | MSH 测试命令（可选，`BSP_I2C_TEST`） |
| `bsp/spacemit/driver/i2c/SConscript` | 构建脚本 |

---

## 1. 总体架构

```
  ① 数据通路（RT-Thread 本地闭环，不经过 Linux）

  应用 / 传感器驱动 / i2c-test
        │  rt_device_find("i2cN") + rt_i2c_transfer()
        ▼
  RT-Thread I2C 框架          components/drivers/i2c/
        │  rt_i2c_bus_device_ops::master_xfer
        ▼
  K3 I2C 驱动                 driver/i2c/i2c-k3.c
        │  ioremap + 直接读写 TWSI 寄存器
        │  中断逐字节状态机（IDLE → SLAVE_ADDR → BODY）
        ▼
  TWSI 控制器 I2C0~I2C8       0xd4010800 … 0xd401d800


  ② 时钟 / 复位通路（经 CRU proxy 跨核）

  K3 I2C 驱动（probe 阶段）
        │  clocks = <&proxy_apbc CLK_APBC_TWSI4>
        ▼
  RT-Thread CLK / Reset 框架  components/drivers/clk/clk.c
        │  rt_clk_prepare_enable() / rt_clk_get_rate()
        │  rt_reset_control_deassert()
        ▼
  spacemit_proxy_clk_ops      driver/cru_proxy/spacemit_clock_proxy.c
        │  打包 spacemit_clk_proxy_msg（小端）
        ▼
  proxy 传输层                driver/cru_proxy/spacemit_proxy_transport.c
        │  按 service 名分发 + 串行化
        ▼
  RPMsg endpoint              ports/drv_clk_service.c / drv_reset_service.c
        │  rpmsg_send + 等待回包信号量
        ▼
  Linux 主机侧 clock / reset 服务
```

关键设计点：

| 设计 | 说明 |
| --- | --- |
| **寄存器本地直连** | TWSI 控制器由 RT-Thread 独占，`ioremap` 后直接读写，数据通路不依赖 Linux |
| **时钟/复位跨核代理** | CRU 由 Linux 独占管理，RT-Thread 只通过 proxy 发请求，不碰 CRU 寄存器，避免两侧竞争 |
| **probe 时产生跨核 RPC** | reset deassert + 2 路时钟 prepare/enable + 1 次 get_rate，共约 5 次 RPC，均阻塞等回包 |
| **中断逐字节** | 当前仅使用中断模式（`SPACEMIT_I2C_MODE_INTERRUPT`），FIFO/DMA 路径保留未启用 |
| **超时动态计算** | 按消息总字节数 × 9 bit/字节 × 位时间估算，中断模式额外加每消息 220 µs 调度余量 |
| **总线恢复** | 等待 `SR_UB`/`SR_IBB` 最长 100 ms；传输后 `SR_EBB` 未清则补发最多 9 个 SCL 脉冲 |

---

## 2. Kconfig 与依赖

`bsp/spacemit/driver/Kconfig`：

```kconfig
config BSP_USING_I2C
    bool "Enable K3 I2C controller"
    depends on BSP_USING_SPACEMIT_CRU_PROXY
    select RT_USING_I2C
    default y

config BSP_I2C_TEST
    bool "Enable I2C shell test commands"
    depends on BSP_USING_I2C && RT_USING_FINSH
    default y
```

通过 menuconfig 开启：

```text
RT-Thread Configuration
  → Hardware Drivers Config
    → On-chip Peripheral Drivers
      → [*] Enable K3 I2C controller
      → [*] Enable I2C shell test commands
```

`BSP_USING_I2C` 依赖的配置项（`k3_defconfig` 中默认已打开）：

```
CONFIG_RT_USING_CLK=y
CONFIG_RT_USING_RESET=y
CONFIG_BSP_USING_SPACEMIT_CRU_PROXY=y
CONFIG_BSP_USING_OPENAMP=y      # 必须打开，否则没有 RPMsg 传输层
```

> **注意**：只打开 `BSP_USING_SPACEMIT_CRU_PROXY` 而不打开 `BSP_USING_OPENAMP`，
> proxy provider 仍会注册，但没有可用的 RPMsg 传输，probe 在使能时钟步骤就会返回 `-RT_EIO`，
> 总线上不会出现 `i2cN` 设备。可用 `cru_proxy service` 先确认 `clock=1 reset=1`。

---

## 3. 设备树

### 3.1 控制器节点绑定

`bsp/spacemit/board/k3/k3-rtthread.dts` 中每个 TWSI 控制器对应一个节点，
匹配串 `compatible = "spacemit,k3-i2c"`，probe 时驱动按 `pdev->dev_id` 生成设备名 `i2cN`。

| 属性 | 必需 | 说明 |
| --- | --- | --- |
| `compatible` | 是 | 固定 `"spacemit,k3-i2c"` |
| `reg` | 是 | 控制器寄存器基地址与长度（`0x38`） |
| `interrupts` | 是 | 中断号与触发类型（`4` = `IRQ_TYPE_LEVEL_HIGH`） |
| `clocks` | 是 | 依次为功能时钟（`func`）与总线时钟（`bus`），指向 CRU proxy 子节点 |
| `clock-names` | 是 | 固定 `"func"`, `"bus"` |
| `resets` | 是 | 控制器复位，probe 时 deassert |
| `clock-frequency` | 是 | SCL 频率（Hz），默认 400000；≤100000 为标准模式，≤400000 为快速模式，超出则回退快速模式并告警 |
| `spacemit,sda-glitch-nofix` | 否 | 布尔属性，置位则旁路 SDA 毛刺滤除逻辑（`RCR_SDA_GLITCH_NOFIX`） |
| `status` | 是 | `"okay"` 启用，`"disabled"` 禁用（默认） |

节点示例：

```dts
i2c4: i2c@d4012800 {
    compatible = "spacemit,k3-i2c";
    reg = <0x0 0xd4012800 0x0 0x38>;
    #address-cells = <1>;
    #size-cells = <0>;
    interrupt-parent = <&saplic>;
    interrupts = <40 4>;            /* IRQ_TYPE_LEVEL_HIGH */
    clocks = <&proxy_apbc CLK_APBC_TWSI4>,
             <&proxy_apbc CLK_APBC_TWSI4_BUS>;
    clock-names = "func", "bus";
    resets = <&proxy_apbc RESET_APBC_TWSI4>;
    clock-frequency = <400000>;
    status = "okay";
};
```

### 3.2 K3 各控制器实例

参考 `k3-rtthread.dts`，8 个控制器节点初始均为 `status = "disabled"`，
使用时按需改为 `"okay"` 并补充 `pinctrl-0`：

| 实例 | 基地址 | 中断号 | 时钟域 |
| --- | --- | --- | --- |
| i2c0 | `0xd4010800` | 36 | `proxy_apbc` |
| i2c1 | `0xd4011000` | 37 | `proxy_apbc` |
| i2c2 | `0xd4012000` | 38 | `proxy_apbc` |
| i2c3 | `0xf0614000` | 39 | `proxy_apbc2`（安全域） |
| i2c4 | `0xd4012800` | 40 | `proxy_apbc` |
| i2c5 | `0xd4013800` | 41 | `proxy_apbc` |
| i2c6 | `0xd4018800` | 70 | `proxy_apbc` |
| i2c8 | `0xd401d800` | 19 | `proxy_apbc` |

> I2C7 在 K3 AP 域不存在，请勿添加 i2c7 节点。

### 3.3 时钟与复位引用

`clocks` / `resets` 指向 CRU proxy 节点下对应的时钟域，而非 CRU 寄存器直连 provider：

| I2C 实例 | 时钟域（DTS 标签） | provider-id | func 时钟 | bus 时钟 | 复位 |
| --- | --- | --- | --- | --- | --- |
| i2c0~i2c2, i2c4~i2c6, i2c8 | `proxy_apbc` | 2 | `CLK_APBC_TWSIx` | `CLK_APBC_TWSIx_BUS` | `RESET_APBC_TWSIx` |
| i2c3 | `proxy_apbc2` | 12 | `CLK_APBC2_SEC_TWSI3` | `CLK_APBC2_SEC_TWSI3_BUS` | `RESET_APBC2_SEC_TWSI3` |

宏定义在 `bsp/spacemit/board/k3/spacemit,k3-syscon.h`，与 Linux dt-bindings 一致。

由此，驱动在 probe 时取到的 `rt_clk` 均为 proxy 型对象：

- `rt_clk_prepare_enable()` → `PREPARE` + `ENABLE` RPC（发往 Linux clock 服务）
- `rt_clk_get_rate()` → `GET_STATE` RPC（返回 Linux 侧实际功能时钟频率，用于计算 SCL 分频）
- `rt_reset_control_deassert()` → reset 服务的 `DEASSERT` RPC

单次 RPC 超时由 `cru-proxy` 根节点 `spacemit,rpc-timeout-ms` 控制（默认 1000 ms）。
若 Linux 调度延迟导致 probe 偶发 `-RT_ETIMEOUT`，应调大该值而非修改 I2C 节点。

---

## 4. 驱动侧使用（C API）

驱动注册为 RT-Thread I2C 总线设备，名称 `i2cN`，完全兼容 RT-Thread I2C 通用接口。

### 4.1 最常见流程

```c
#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/dev_i2c.h>

#define EEPROM_ADDR  0x50

static struct rt_i2c_bus_device *bus;

/* 初始化：查找总线 */
bus = (struct rt_i2c_bus_device *)rt_device_find("i2c4");
if (bus == RT_NULL)
    return -RT_ENOENT;

/* 写 1 字节寄存器地址 + 读 N 字节（repeated start） */
rt_uint8_t reg = 0x00;
rt_uint8_t buf[16];
struct rt_i2c_msg msgs[2];

msgs[0].addr  = EEPROM_ADDR;
msgs[0].flags = RT_I2C_WR;     /* 写从机地址 */
msgs[0].buf   = &reg;
msgs[0].len   = 1;

msgs[1].addr  = EEPROM_ADDR;
msgs[1].flags = RT_I2C_RD;     /* repeated start + 读 */
msgs[1].buf   = buf;
msgs[1].len   = sizeof(buf);

if (rt_i2c_transfer(bus, msgs, 2) != 2)
    return -RT_EIO;             /* 返回值 = 成功发送的消息条数 */

/* 写操作：[地址(1B), 数据(1B)] 合并为单条消息 */
rt_uint8_t wr[2] = { 0x10, 0xAB };
struct rt_i2c_msg wmsg = {
    .addr  = EEPROM_ADDR,
    .flags = RT_I2C_WR,
    .buf   = wr,
    .len   = 2,
};
rt_i2c_transfer(bus, &wmsg, 1);
```

### 4.2 `rt_i2c_msg` 字段

| 字段 | 说明 |
| --- | --- |
| `addr` | 从机地址（7 bit，不含读写位），驱动内部左移一位后拼 R/W 标志 |
| `flags` | `RT_I2C_WR`（写）或 `RT_I2C_RD`（读），可叠加 `RT_I2C_M_RECV_LEN`（SMBus Block Read） |
| `buf` | 数据缓冲区指针 |
| `len` | 数据字节数；`RT_I2C_M_RECV_LEN` 时填接收缓冲区大小，驱动从首字节读出实际长度 |

> `rt_i2c_transfer()` 内部获取总线互斥量并等待 completion，**不能在中断服务程序中调用**。

### 4.3 错误码

| 错误码 | 触发条件 |
| --- | --- |
| `-RT_EIO` | 从机 NACK（地址阶段或写数据阶段）；总线错误 `SR_BED` |
| `-RT_EINVAL` | RX FIFO 溢出 `SR_RXOV`；仲裁丢失 `SR_ALD`；`msgs` 为空 |
| `-RT_ETIMEOUT` | 等待 completion 超时（总线或从机拉死） |
| `-RT_ERROR` | 总线忙等待超过 100 ms 后控制器复位仍未恢复 |
| `-RT_ENOENT` | `rt_device_find()` 未找到设备（设备树 `status` 非 `"okay"` 或 probe 失败） |

---

## 5. MSH 调试命令

使能 `BSP_I2C_TEST` 后，`i2c-test.c` 导出以下命令。`i2c_list` 和 `i2c_stop` 在 shell 线程执行；其余命令均将工作交给后台线程 `i2ct`（8 KB 栈，优先级略低于 shell），命令立即返回，控制台不阻塞。

| 命令 | 说明 |
| --- | --- |
| `i2c_list` | 列出系统中所有已注册的 I2C 总线设备 |
| `i2c_test [bus] [addr]` | 对 `0x00~0xFF` 全地址范围做写入+回读校验，结束后恢复原内容 |
| `i2c_read <bus> <addr> <len>` | 从寄存器 `0x00` 开始读取 `len` 字节并十六进制打印 |
| `i2c_aging [bus] [addr] [options]` | 老化/烧机测试：多轮次写入+回读+数据校验，支持只读模式 |
| `i2c_width [bus] [addr] [options]` | 8/16/32/64 bit 访问周期测试 + SMBus `RECV_LEN` 验证 |
| `i2c_dbg <bus> [poll]` | 打印控制器寄存器、时钟频率（经 proxy 向 Linux 查询）、引脚复用状态 |
| `i2c_stop` | 请求停止正在运行的后台测试线程 |

默认总线 `i2c4`，默认从机地址 `0x50`。

### 5.1 `i2c_list`

```text
msh /> i2c_list
```

列出所有以 `rt_i2c_bus_device_register()` 注册的总线。
若某个 `i2cN` 不在列表中，说明对应节点 `status` 不是 `"okay"` 或 probe 失败。

### 5.2 `i2c_dbg`

```text
msh /> i2c_dbg i2c4
==== I2C Debug (i2c4) ====
mapbase 0xffffffc001a40000 irq 40 clk_rate 400000 fast 1
CR  0x00000000  SR 0x00000000  BMR 0x00000003
LCR 0x00000a26  WCR 0x0000142a
func clk 26000000 Hz, bus clk 26000000 Hz
pad 76 mfpr[0x130] = 0x00000002 (mux 2)
pad 77 mfpr[0x134] = 0x00000002 (mux 2)
```

输出含义：

| 字段 | 说明 |
| --- | --- |
| `CR` / `SR` / `BMR` | 控制、状态、总线监控寄存器当前值 |
| `LCR` / `WCR` | SCL 分频与等待计数寄存器 |
| `func clk` / `bus clk` | 经 CRU proxy `GET_STATE` RPC 从 Linux 查询的实际频率，可用于两侧交叉验证 |
| `BMR` bit0 (`SDA`) / bit1 (`SCL`) | 总线线路当前电平；两者均为 1 表示总线空闲 |
| `pad` | pinctrl-0 对应引脚的 MFPR 寄存器值与复用号 |

加 `poll` 参数时，`i2c_dbg` 会额外向从机 `0x50` 发出一个原始地址字节（不走中断，纯轮询），打印 10 ms 内的 `SR` 变化，用于排查控制器自身是否能发出 SCL：

```text
msh /> i2c_dbg i2c4 poll
…
poll: after 50 us, SR 0x00280000 (UB 0 IBB 0 ITE 1 BED 0 MSD 0)
```

### 5.3 `i2c_aging` 选项

```text
usage: i2c_aging [bus] [addr] [options]
  -n count   轮次数，0 = 不限（受 -t 限制），默认 100
  -t secs    运行时间上限（秒），默认 0（不限）
  -a start   起始字地址，默认 0
  -l len     每轮字节数，默认 256
  -w 1|2     字地址宽度（字节），默认 1
  -p page    EEPROM 页写大小，默认 8（1 = 逐字节）
  -d ms      每次页写后延迟（ms），默认 5
  -b bytes   读取块大小，默认 32
  -x addr    每 128 轮探测此地址，期望失败（负向测试）
  -R         只读模式：连续两次读取对比
  -e         首次出错即停止
  -q         静默：仅输出错误和汇总
```

### 5.4 `i2c_width` 选项

```text
usage: i2c_width [bus] [addr] [options]
  -n count   轮次数，默认 10
  -a start   字地址（向下对齐到 8），默认 0
  -w 1|2     字地址宽度，默认 1
  -d ms      每次写后延迟，默认 5
  -S         仅运行 SMBus RECV_LEN 检查
```

### 5.5 使用示例

```text
msh /> i2c_list
msh /> i2c_dbg i2c4
msh /> i2c_test i2c4 0x50
msh /> i2c_read i2c4 0x50 64
msh /> i2c_aging i2c4 0x50 -n 1000 -l 256
msh /> i2c_aging i2c4 0x50 -w 2 -p 32 -l 32768    # 24C256 EEPROM
msh /> i2c_aging i2c4 0x50 -R -n 1000             # 只读烧机
msh /> i2c_width i2c4 0x50 -n 100
msh /> i2c_stop
```

> **警告**：`i2c_test` 会写满目标设备 `0x00~0xFF` 全部地址后再恢复；
> `i2c_aging`（未加 `-R`）也会写入目标。请仅对可擦写测试器件执行。

---

## 6. 中断传输机制

### 6.1 传输状态机

驱动中断处理函数 `spacemit_i2c_int_handler()` 以 `SR`（状态寄存器）为输入，驱动三阶段状态机：

```
  master_xfer() 调用
        │  写 CR：使能总线错误、仲裁中断、接收满中断
        │  写 DBR = slave_addr_rw，写 CR：START + TB + DTEIE
        ▼
  SPACEMIT_I2C_XFER_IDLE
  → 发送从机地址（含 R/W 位）
        │  中断：SR_ITE 或 SR_IRF
        ▼
  SPACEMIT_I2C_XFER_SLAVE_ADDR
  → 地址阶段结束，切换到数据阶段
        │  中断：SR_ITE（发送缓冲空）或 SR_IRF（接收缓冲满）
        ▼
  SPACEMIT_I2C_XFER_BODY
  → 逐字节收发，最后一消息最后一字节写 CR_STOP
        │  中断：SR_MSD（主控 STOP 检测到）
        ▼
  rt_completion_done() 唤醒 master_xfer
```

多消息传输（如"写寄存器地址 + repeated start + 读数据"）由框架一次性传入消息数组，
驱动在消息边界调用 `spacemit_i2c_byte_xfer_next_msg()`，直接进入下条消息的 `IDLE` 阶段，无需额外 START。

### 6.2 关键寄存器位

| 寄存器 | 位 | 符号 | 说明 |
| --- | --- | --- | --- |
| CR | 0 | `CR_START` | 生成 START 条件 |
| CR | 1 | `CR_STOP` | 生成 STOP 条件 |
| CR | 2 | `CR_ACKNAK` | 发送 NAK（接收最后一字节时置位） |
| CR | 3 | `CR_TB` | 触发一次字节传输 |
| CR | 8 | `CR_MODE_FAST` | 快速模式（>100 kHz） |
| CR | 10 | `CR_UR` | 控制器软复位（写 1，10 µs 后清零） |
| CR | 14 | `CR_IUE` | 使能控制器 |
| SR | 15 | `SR_UB` | 控制器忙 |
| SR | 16 | `SR_IBB` | I2C 总线忙 |
| SR | 17 | `SR_EBB` | 总线早忙（传输完成后未释放） |
| SR | 18 | `SR_ALD` | 仲裁丢失 |
| SR | 19 | `SR_ITE` | 发送缓冲空（可写下一字节） |
| SR | 20 | `SR_IRF` | 接收缓冲满（可读字节） |
| SR | 22 | `SR_BED` | 总线错误（无 ACK/NAK） |
| SR | 26 | `SR_MSD` | 主控 STOP 检测 |
| SR | 27 | `SR_TXDONE` | 事务完成 |
| SR | 31 | `SR_RXOV` | RX FIFO 溢出 |
| BMR | 0 | `BMR_SDA` | SDA 线当前电平 |
| BMR | 1 | `BMR_SCL` | SCL 线当前电平 |

### 6.3 SCL 频率计算

设功能时钟 `FCLK`（由 `rt_clk_get_rate()` 向 Linux 查询），目标 SCL 频率为 `SCL`：

```
标准模式：SCL = FCLK / (2 × SLV + 8)
快速模式：SCL = FCLK / (2 × (FLV + 1) + 8)
```

驱动计算 `denom = ceil(FCLK / SCL)`，反推 `SLV` 或 `FLV` 写入 `LCR`[8:0] 或 [17:9]（各 9 bit）。
超出 9 bit 范围时 probe 失败并打印 `set scl clock failed`。

---

## 7. 常见问题排查

| 现象 | 可能原因 | 处理 |
| --- | --- | --- |
| `i2c_list` 看不到 `i2cN` | 设备树 `status` 非 `"okay"`；`BSP_USING_I2C` 未开；probe 失败 | 检查 DTS；查启动日志是否有时钟/复位/中断错误 |
| probe 报 `failed to enable bus/func clock` | CRU proxy 未就绪或无 RPMsg 传输层 | `cru_proxy service` 确认 `clock=1`；检查 `BSP_USING_OPENAMP` |
| probe 报 `failed to deassert reset` | reset 服务未就绪，或 `resets` 引用了错误的 provider/ID | `cru_proxy service` 确认 `reset=1`；核对 DTS 的 `resets` 引用 |
| probe 报 `failed to set scl rate` | `rt_clk_get_rate()` 返回 0，或 `clock-frequency` 对应分频超出 9 bit | 检查 Linux 侧 `clk_summary` 确认该时钟存在；`clock-frequency` 不要设得过高 |
| 传输返回 `-RT_EIO` | 从机地址错误；从机未上电；上拉电阻缺失或阻值不当；NACK | 检查连线与上拉；`i2c_dbg` 查 `BMR`（SDA/SCL 均应为 1）；日志会有 NACK 提示 |
| 传输返回 `-RT_ETIMEOUT` | 总线被拉死；从机 clock-stretching 过长；`clock-frequency` 与从机不匹配 | `i2c_dbg poll` 确认控制器能发出 SCL；检查 `SR_UB`/`SR_IBB` |
| 传输返回 `-RT_EINVAL` | RX FIFO 溢出（`SR_RXOV`）或仲裁丢失（`SR_ALD`） | 检查总线上是否有其他主控；确认单主架构 |
| `cru_proxy service` 显示 `clock=0` | Linux clock 服务未启动；OpenAMP 未初始化 | 先在 Linux 侧确认 rpmsg 驱动与 clock 服务；检查 mailbox 配置 |
| 总线恢复失败（日志 `bus reset clk reaches the max`） | 从机持续拉低 SDA，9 个 SCL 脉冲后仍无法释放 | 检查从机硬件；尝试给从机断电重启 |
| `i2c_dbg` 中时钟频率为 0 | proxy `GET_STATE` RPC 失败（服务掉线或超时） | 先 `cru_proxy service` 确认；检查 Linux 侧服务 |

**排查建议**：先在 Linux 侧用 `clk_summary` 确认功能时钟存在且已使能，
再用 `cru_proxy clk state 2 <id>` 从 RT-Thread 侧验证同一 ID 可达，
两侧对上后再接 I2C 从机测试。

---

## 8. 注意事项

- **仅支持 7 bit 从机地址**。驱动内部发送 `(addr & 0x7f) << 1 | R/W`，不支持 10 bit 地址模式。
- **仅支持标准模式与快速模式**，最高 400 kHz；高速（Hs）模式不支持。
- **当前仅使用中断逐字节传输**，FIFO 与 DMA 路径保留但未启用。
- **`rt_i2c_transfer()` 只能在线程上下文调用**，内部会获取互斥量并等待 completion，不能在 ISR 里调用。
- **数据通路不依赖 Linux**。I2C 寄存器直接本地访问，即使 Linux 侧掉线，已 probe 成功的总线仍可传输。但 probe/remove 阶段的时钟/复位操作依赖 proxy；Linux 服务重启期间执行 probe 会失败。
- **不要直接写 CRU 寄存器**。绕过 proxy 直接改 CRU 会与 Linux 侧状态失配；需要改频请走 `rt_clk_set_rate()` 代理请求，或在 Linux 侧调整。
- **时钟句柄在设备生命周期内保持使能**。只有 remove 时才 `disable_unprepare`；异常路径漏配对会导致 Linux 侧引用计数偏高，用 `list_clk` 可对照计数。
- **`clock-frequency` 修改后需重新编译 DTB**。驱动在 probe 时按该值计算并写入 `LCR`，运行时不会动态重算。
- **`spacemit,sda-glitch-nofix`** 属性会旁路 SDA 毛刺滤除逻辑（`REG_RST_CYC` bit7），高速信号环境下可尝试；默认不加，保留滤除。
- **同一总线的并发访问**由 RT-Thread I2C 框架加锁保护；MSH 测试命令之间通过 `i2c_test_busy` 标志确保同一时刻只有一个测试线程运行。
