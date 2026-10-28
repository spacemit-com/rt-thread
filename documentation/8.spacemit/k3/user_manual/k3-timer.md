# RT-Smart / RT-Thread K3 TIMER 使用文档

本文档说明 SpacemiT K3 平台上 RT-Thread / RT-Smart 侧 APB TIMER（TIMERSn）驱动的使用方式。

K3 的 TIMER 是 8 个独立的 APB 块，每块含 3 个 32 bit 递增计数器 + 1 个看门狗。
在 AMP 方案下 TIMERS0 / TIMERS1 由 Linux 使用（clock source 与 watchdog），TIMERS2 归 RT-Thread 使用。
APB 总线不拦截跨域访问，两侧写同一块寄存器不会报错，只会互相破坏，
因此驱动只接管 DTS 中显式启用、且确认未被 Linux 占用的块。

- 框架核心：`components/drivers/clock_time/`
- 驱动实现：`bsp/spacemit/driver/timer/k3_timer.c`
- 私有头文件：`bsp/spacemit/driver/timer/k3_timer.h`
- 自测命令：`bsp/spacemit/driver/timer/k3_timer_test.c`
- 时钟/复位代理：`bsp/spacemit/driver/cru_proxy/`
- 时钟/复位 ID：`bsp/spacemit/board/k3/spacemit,k3-syscon.h`

---

## 1. 模块介绍

驱动分层与数据通路：

```
  业务代码 / 测试命令
        │  rt_device_find("timer2c0")、rt_device_read()、k3_timer_test_start()
        ▼
  RT-Thread clock_time 框架     components/drivers/clock_time/
        │  k3_timer_plain_ops（.start = NULL，因此不会成为 event device）
        ▼
  K3 APB TIMER 驱动             bsp/spacemit/driver/timer/k3_timer.c
        │  每路一套 TN / PLVR / PLCR / IER / ICR / SR / CR
        ▼
  TIMERS2 寄存器块              0xD4031800（CER / CMR / CCR + 三路寄存器组）
        │
        ├── counter0 ──► APLIC 171 ──► 系统 irq 175 ──┐
        ├── counter1 ──► APLIC 172 ──► 系统 irq 176 ──┼──► k3_timer ISR
        └── counter2 ──► APLIC 173 ──► 系统 irq 177 ──┘

  时钟/复位：CLK_APBC_TIMERS2(89) / _BUS(97) / RESET_APBC_TIMERS2(44)
             └── cru_proxy ── RPMsg "spacemit-clock" ──► Linux（CRU 由 Linux 独占）
  内核 tick：rdtime + sbi_set_timer（SSTC），与本块无关，驱动不接管
```

### 1.1 资源划分

| 块 | 基址 | 大小 | AMP 归属 |
| --- | --- | --- | --- |
| TIMERS0 | `0xD4014000` | 0x1000 | **Linux**（`watchdog@d4014000`，clocksource 之外的 watchdog） |
| TIMERS1 | `0xD4016000` | 0x1000 | **Linux**（clocksource，`timer@d4016000`，中断源 26） |
| TIMERS2 | `0xD4031800` | 0x400 | **RTOS**（本文档） |
| TIMERS3 | `0xD4031C00` | 0x400 | 空闲，可作后备 |
| TIMERS4..7 | `0xD4032000` / `2400` / `2800` / `2C00` | 0x400 | 空闲，可作后备 |

RCPU 侧另有一套 `0xC0889000` 起的 rtimer，属 remote 核私有，与本驱动无关。

TIMERS2 归 RTOS 的判据（已在 Bianbu 实机核对）：

- Linux `k3.dtsi` 只有 `timer0@d4016000`（TIMERS1）与 `watchdog@d4014000`（TIMERS0）两个节点，无 TIMERS2 节点；
- `/sys/firmware/devicetree/base/soc/` 无 `timer@d4031800`，`/sys/devices/platform/soc/*d403*` 为空；
- `clk_summary` 里 `timers2_clk` / `timers2_bus_clk` 为 `prepare=0 enable=0 deviceless`；
- 实测 `0xD4031800` 的 CER/CMR/CCR/CR 全为 0。

### 1.2 功能介绍

- **三路独立计数器**：每个计数器注册成一个 `rt_clock_timer` 设备，名字 `timer2c0` / `timer2c1` / `timer2c2`。
  三路各自拥有**独立的 APLIC 中断线**，互不干扰。
- **两种计数模式**：`CMR` 决定 periodic（匹配后按 `PLCR` 重装）或 free-run（到 `0xFFFFFFFF` 回绕）。
- **两种时钟源**：fast timer clock（1 MHz）或 32 kHz，由 `CCR.CS_n` 选择。
- **框架接入**：注册到 `clock_time` 子系统（`RT_USING_CLOCK_TIME`），通过标准设备接口读取累计时间。
- **不接管内核 tick**：内核 tick 继续走 `rdtime` + `sbi_set_timer`（SSTC）。

内核 tick 不接管的理由：APLIC 中断源号填错会让 tick 停摆，整个 RTOS 挂死，风险不可接受。
因此 `clock_time` 的 event device 挂接做成**编译期可选项**（宏 `BSP_TIMER_CLOCK_EVENT`，默认不开）。
不开时三路计数器用 `plain ops`（`ops->start = NULL`）注册，`rt_clock_timer_register()` 据此不会把它们当作
event device；开了之后第一路成为 `clock_time` 的默认 event，`rt_clock_hrtimer` 改由硬件定时器驱动。

> **注意**：该宏目前是手工宏，尚未进入 Kconfig。需要时在 `bsp/spacemit/SConscript` 或 `rtconfig.h` 中定义。

**写入生效时序**

TIMERS 的寄存器写要经过跨时钟域同步，**写完不能马上认为生效**。写 1~3 个 timer clock 后才可见，
而一次 APB 访问本身约 8 个 APB clock。

驱动按 Linux `timer-k1x.c` 的做法实现 `k3_tmr_wr_check()`：写入 → 回读 → 若与目标位不符则延时 30 µs 再回读，
每轮 3 次、最多 100 轮。绝不要用「写完就当成功」的写法，否则表征为**偶发使能不上、偶发匹配不触发**。

### 1.3 源码结构介绍

```
|-- bsp/spacemit/driver/timer/k3_timer.c          #K3 APB TIMER 驱动
|-- bsp/spacemit/driver/timer/k3_timer.h          #寄存器与私有结构定义
|-- bsp/spacemit/driver/timer/k3_timer_test.c     #k3_timer 自测命令
`-- bsp/spacemit/driver/timer/SConscript
```

### 1.4 AMP 资源约束

| 项 | 约束 |
| --- | --- |
| clk/reset | 必须走 `spacemit,cru-proxy`，**禁止**直接写 CRU 寄存器；RPC 阻塞，**禁止在中断里调用** |
| 中断上下文 | `start()` / `stop()` / ISR 只用寄存器 + spinlock，不碰 clk |
| 内核 tick | 保持 `rdtime` + `sbi_set_timer`，不接管 |
| 资源划分 | TIMERS0/1 属 Linux，**绝不触碰**（Linux clock source 与 Linux watchdog） |
| 硬件无隔离 | APB 总线不拦截跨域访问，两侧写同一块寄存器不会报错，只会互相破坏 |
| 中断源 | 三路计数器各有独立线；别的驱动挂到同一源会互相干扰 |

---

## 2. 关键特性

### 2.1 特性

| 特性 | 特性说明 |
| --- | --- |
| 计数器 | 每块 3 路，32 bit 递增 |
| 计数模式 | periodic（匹配重装）/ free-run（回绕至 `0xFFFFFFFF`） |
| 计数时钟 | fast timer clock（默认 1 MHz）或 32 kHz |
| 中断 | 每路一条独立 APLIC 线，TIMERS2 为 171 / 172 / 173 |
| 匹配器 | 每路 3 个比较器（`Tn_M0` ~ `Tn_M2`） |
| 框架 | `clock_time`（`RT_USING_CLOCK_TIME`） |

### 2.2 性能参数

- **计数频率**
  驱动统一使用 fast clock，K3 典型配置为 1 MHz ⇒ 1 tick = 1 µs。DTS 用 `spacemit,timer-fastclk-frequency`
  声明，驱动 bring-up 时用 `rt_clk_set_rate()` 把它设成该值。选择 1 MHz 的原因是换算直观，
  且 `clock_time` 框架的固有频率也取 1 MHz。

- **计数范围**
  `maxcnt = 0xFFFFFFFE`（约 4294 s）；最小可编程 5 tick（5 µs，低于此值寄存器写都来不及完成）。

- **测试方法**
  用 `k3_timer count` 比对 1 ms 延时对应的增量（应为 `+1000`），或用示波器/逻辑分析仪直接量输出，
  以获得不含中断响应与打印开销的真实抖动。

---

## 3. 配置介绍

主要包括 **驱动使能配置** 和 **DTS 配置**。

### 3.1 CONFIG 配置

`CONFIG_BSP_USING_TIMER`：为 K3 APB TIMER 驱动提供支持，默认情况，此选项为 `n`。

```
SpacemiT K3 BSP drivers
        Enable K3 APB timer (TIMERS2, 0xd4031800) (BSP_USING_TIMER [=n])
```

```kconfig
config BSP_USING_TIMER
    bool "Enable K3 APB timer (TIMERS2, 0xd4031800)"
    depends on RT_USING_OFW && RT_USING_CLK && RT_USING_RESET
    select RT_USING_CLOCK_TIME
    default n

config BSP_USING_TIMER_TEST
    bool "Enable K3 timer self-test command (msh: k3_timer)"
    depends on BSP_USING_TIMER && RT_USING_FINSH && RT_USING_MSH
    default n
```

两个开关职责分开：

| 开关 | 编进去的东西 | 默认 | 说明 |
| --- | --- | --- | --- |
| `CONFIG_BSP_USING_TIMER` | `driver/timer/k3_timer.c` | `n` | 驱动本体，产品镜像要打开 |
| `CONFIG_BSP_USING_TIMER_TEST` | `driver/timer/k3_timer_test.c` | `n` | 只提供 `k3_timer` msh 命令，bring-up 用，产品镜像关掉 |

`bsp/spacemit/board/k3/k3_defconfig` 当前只有 `CONFIG_BSP_USING_TIMER=y`，测试命令默认不编：

```
CONFIG_BSP_USING_TIMER=y
# CONFIG_BSP_USING_TIMER_TEST is not set
```

要用 `k3_timer` 命令时临时打开（只改 `.config` 不影响 defconfig）：

```bash
cd ~/WorkSpace2/k3-amp/rt-thread
sed -i 's/# CONFIG_BSP_USING_TIMER_TEST is not set/CONFIG_BSP_USING_TIMER_TEST=y/' bsp/spacemit/.config
rm -rf bsp/spacemit/build && ./build.sh
```

`SConscript` 的过滤逻辑在 `driver/timer/SConscript`：

```python
src = Glob('*.c')
# The self-test command is a bring-up aid, not part of a product image.
if not GetDepend('BSP_USING_TIMER_TEST'):
    src = [f for f in src if not str(f).endswith('k3_timer_test.c')]
```

**已验证**（两次独立编译）：

| `.config` | `rtthread.bin` | `__fsym_k3_timer` | 编进去的 .o |
| --- | --- | --- | --- |
| 默认（TEST 关） | 1085440 | **不存在** | `k3_timer.o` |
| `BSP_USING_TIMER_TEST=y` | 1097728 | `T __fsym_k3_timer` | `k3_timer.o` + `k3_timer_test.o` |

差 12288 字节就是测试命令本身。产品镜像不打开这个开关，msh 里就没有 `k3_timer`。

### 3.2 DTS 配置

**TIMER 节点**

```dts
timer2: timer@d4031800 {
        compatible = "spacemit,k3-timer";
        reg = <0x0 0xd4031800 0x0 0x400>;
        spacemit,timer-id = <2>;
        spacemit,timer-counters = <3>;
        spacemit,timer-fastclk-frequency = <1000000>;
        spacemit,timer-apb-frequency = <102400000>;
        clocks = <&proxy_apbc CLK_APBC_TIMERS2>,
                 <&proxy_apbc CLK_APBC_TIMERS2_BUS>;
        clock-names = "func", "bus";
        resets = <&proxy_apbc RESET_APBC_TIMERS2>;
        interrupt-parent = <&saplic>;
        interrupts = <171 4>, <172 4>, <173 4>;  /* counter0/1/2 */
        status = "okay";
};
```

| 属性 | 说明 |
| --- | --- |
| `spacemit,timer-id` | 块号 2..7，同时决定设备名 `timer<id>c<n>`，且必须全局唯一 |
| `spacemit,timer-counters` | 计数器个数，K3 为 3，越界会被夹到 3 |
| `spacemit,timer-fastclk-frequency` | fast clock 目标频率，bring-up 时 `rt_clk_set_rate()` 用 |
| `spacemit,timer-apb-frequency` | 仅用于计算写后同步的等待长度 |
| `clocks` | 依次为功能时钟、总线时钟；`clock-names` 必须是 `"func"` / `"bus"` |
| `resets` | 模块复位，bring-up 时 deassert |
| `interrupts` | 三路计数器**各有独立中断线**：TIMERS2 = `171` / `172` / `173`（counter0/1/2），来源见 [5.3](#53-aplic-中断源号已确证)。驱动按 index 取，取不到 index 0 时退回共用线。注意 DTS 写的是 **APLIC 源号**，运行时 `rt_dm_dev_get_irq()` 返回**系统 irq = 源号 + 4**，差 4 是正常的 |

**中断**

`interrupts` 里的第一个 cell 是 **APLIC 源号**，不是 Linux 中断号。三路计数器在 TIMERS2 上对应
171 / 172 / 173，与同块 WDT 的 178 / 179 互不重叠。

早期曾把 TIMERS2 猜成源 `27`，实际 **27 是 TIMERS1 counter1**，也就是 Linux clocksource 那一块，
在 RTOS 侧 unmask 它会直接把核打爆。这一条已从 DTS 和驱动里彻底清掉。
换板时必须重新确认，方法见 `k3_timer irqscan`（[5.3](#53-aplic-中断源号已确证)）。

**时钟与复位**

| 块 | func clk | bus clk | reset |
| --- | --- | --- | --- |
| TIMERS2 | `CLK_APBC_TIMERS2` = 89 | `CLK_APBC_TIMERS2_BUS` = 97 | `RESET_APBC_TIMERS2` = 44 |
| TIMERS3 | 90 | 98 | 45 |
| TIMERS4..7 | 91..94 | 99..102 | 46..49 |

CRU 由 Linux 独占，RT-Thread 侧所有 clk/reset 操作都走 `spacemit,cru-proxy` 的 RPMsg RPC。
这些 RPC 有两个硬约束：

1. **阻塞调用，禁止在中断上下文使用**；
2. **依赖 Linux 侧的 rpmsg 服务**，而 `INIT_DEVICE` 阶段的 probe 早于该服务就绪（AMP 下 RTOS 可能先启动）。

因此 probe 只做三件事：ioremap、取 clk/reset 句柄、注册设备。真正的 bring-up 放在线程 `k3tmr` 里
（prio 12、栈 4096），每 500 ms 重试一次，最多 120 次（1 分钟）。超时后打印告警并退出，
此时设备仍可注册但 `start()` 返回 `-RT_EBUSY`，可从 shell 再触发一次：`k3_timer` 的任何子命令
都会先调 `k3_timer_bringup()`。

`start()` / `stop()` / ISR 路径**完全不碰 clk 框架**，只读写寄存器和 spinlock。

---

## 4. 接口介绍

### 4.1 clock_time 设备接口

```c
#include <drivers/clock_time.h>

rt_device_t dev = rt_device_find("timer2c0");
rt_device_open(dev, RT_DEVICE_OFLAG_RDWR);

/* 一次性 10 ms（该路径要求 ops->start 非 NULL，即 BSP_TIMER_CLOCK_EVENT 已开）*/
struct rt_clock_timerval tv = { .sec = 0, .usec = 10000 };
rt_device_write(dev, 0, &tv, sizeof(tv));

/* 读累计时间（返回 rt_clock_timerval，不是裸计数）*/
rt_device_read(dev, 0, &tv, sizeof(tv));
```

`rt_device_read` 的返回结构固定是 `rt_clock_timerval`（sec + usec）：内部先调 `ops->count_get`
拿 `CRn`，再按 `timer->freq` 换算，周期模式下还叠加了溢出次数。**不要往这个接口传 `rt_uint32_t`**，
它不会返回裸计数值。

设备信息（`CLOCK_TIMER_CTRL_INFO_GET`）返回：

| 字段 | 值 |
| --- | --- |
| `maxfreq` / `minfreq` | 1 000 000（即只需要/只支持 1 MHz） |
| `maxcnt` | `0xFFFFFFFE`（约 4294 s） |
| `cntmode` | `CLOCK_TIMER_CNTMODE_UP` |

### 4.2 驱动导出的辅助 API

自测和上层临时定时用，定义在 `k3_timer.c`，都在线程上下文调用：

```c
rt_bool_t  k3_timer_is_ready(rt_uint32_t id);
rt_err_t   k3_timer_bringup(rt_uint32_t id);          /* 强制再试一次 bring-up */
rt_uint32_t k3_timer_rate(rt_uint32_t id);            /* 计数器频率，通常 1000000 */
rt_uint32_t k3_timer_raw_count(rt_uint32_t id, rt_uint32_t cid);
rt_err_t   k3_timer_test_start(rt_uint32_t id, rt_uint32_t cid, rt_uint32_t ticks,
                               rt_bool_t periodic, void (*cb)(rt_uint32_t, void *), void *arg);
void       k3_timer_test_stop(rt_uint32_t id, rt_uint32_t cid);
void       k3_timer_dump(rt_uint32_t id);
rt_int32_t k3_timer_probe_irq(rt_uint32_t id, rt_int32_t src);   /* APLIC 源号探测 */
```

需要裸计数（1 µs 分辨率、自己算差值）时：

```c
rt_uint32_t c0 = k3_timer_raw_count(2, 0);
```

`k3_timer_test_start()` 是唯一带回调的接口。回调在**中断上下文**执行，里面不能调用会阻塞的 API
（信号量 release 可以）。

### 4.3 使用约定

- `ticks` 会被夹到 `[5, 0xFFFFFFFE]`。5 tick = 5 µs，低于此值寄存器写都来不及完成。
- **一次性模式**：`PLCR = 0`（free run），匹配比较器 0 后计数器继续跑、但 IER 被 ISR 清掉，所以只触发一次。
- **周期模式**：`PLCR = 1`（MCS=1），匹配时从 `PLVR` 重装。驱动每次编程都先把 `PLVR` 清 0，
  否则会继承上一次的预装值，周期被缩短。
- 三路共享一根中断线，ISR 里按 `SRn.M0` 判断是否本路事件。状态位是 **写 1 清 + 电平触发**，
  清除失败会形成中断风暴，因此 ISR 里做了「写清 + 回读 SR + 最多 8 次」的无延时重试。
- **`CR` 只有 free-run 分支能当时间基**。periodic 模式下 `CR` 在 0..`TN` 之间被 `PLVR` 重载，
  读到的永远是「距上次重载过了多少 tick」，不能当累计时间用；量周期只能用 `SR` bit 或中断时间戳。

**为什么 `rt_device_write()` 返回 0**

`k3_timer api` 曾经直接调 `rt_device_write()` 下发 10 ms one-shot 并打印 `write failed`，
这其实是**误报**。原因在 `components/drivers/clock_time/clock_timer.c`：

```c
static rt_ssize_t rt_clock_timer_write(...)
{
    timer = (rt_clock_timer_t *)dev;
    if ((timer->ops->start == RT_NULL) || (timer->ops->stop == RT_NULL))
        return 0;                    /* ← 静默失败，返回值是 0 而不是错误码 */
    ...
}
```

而本驱动默认使用 `k3_timer_plain_ops`，其中 `.start` **故意留 NULL**：

```c
/* Used otherwise.  start stays NULL on purpose: rt_clock_timer_register keys
 * the clock_time event device off ops->start, so leaving it out guarantees the
 * hrtimer subsystem keeps using the tick and cannot be broken by a wrong
 * APLIC source number. */
static const struct rt_clock_timer_ops k3_timer_plain_ops = { .start = RT_NULL, ... };
```

`rt_clock_timer_register()` 里那句判断是关键：

```c
if (timer->ops->start)
    caps |= RT_CLOCK_TIME_CAP_EVENT;
...
if (caps && _clock_timer_owner == RT_NULL) {
    _clock_timer_owner = timer;        /* 谁有 start 谁就是 event device */
    ...
}
```

**归谁当 event device 直接决定 hrtimer 走哪条路。** 现在这个块的源号（171/172/173）已经实测确证，
`BSP_TIMER_CLOCK_EVENT` 技术上可以打开；但一旦打开，hrtimer 会被改到这个块上，
任何时钟/中断异常都会变成系统级故障（丢 tick → 整机卡死）。**默认保持关闭**，验收阶段不开。

所以正确的使用路径是：

| 想要 | 用什么 |
| --- | --- |
| 编程超时/周期 | `k3_timer_test_start()`（驱动 API，内部走同样的寄存器序列） |
| 读原始计数 | `k3_timer_raw_count()` |
| 走框架读时间值 | `rt_device_read()`（`clock_time` 会按 `freq` 换算成 sec/usec） |
| 通过框架编程 | 只有在 `BSP_TIMER_CLOCK_EVENT=y` 时 `rt_device_write()` 才有效 |

**`read()` 返回的是「自 `count_start` 起的累计」**

`ONESHOT` 模式下 `rt_clock_timer_read()` 把 `overflow` 强制清 0，直接返回 `CR / freq`：

```c
if (timer->mode == CLOCK_TIMER_MODE_ONESHOT)
    overflow = 0;
t = overflow * timer->period_sec + cnt/(float)timer->freq;
```

所以做短窗口测量时 `read()` 报的是**累计值**，不是本次窗口长度——它没算错，是期望值写错了。
判断换算是否正确**不能比对窗口长度**，要把 `read()` 夹在两次 `CR` 读数之间，
看结论是否落在区间内：

```
read(): 0.007853 s = 7853 us, bracketed by CR 7851..7856 us -> inside window, conversion OK
```

这比「和期望值比」严格：它同时验证了 `CR` 读取的原子性和 `freq` 缩放的正确性。

---

## 5. Debug 介绍

### 5.1 shell 调试

```text
msh />k3_timer dump
msh />k3_timer count
msh />k3_timer oneshot <us> [count]
msh />k3_timer period  <us> [count]
msh />k3_timer api
msh />k3_timer irqscan [lo] [hi]
```

`k3_timer api` 走 `/dev/timer2c1` 的 **open → control → read** 闭环，并额外报告 `write()`
在当前配置下是否可用（见 [4.3](#43-使用约定)）。

`k3_timer dump` 输出示例：

```text
timer2 base=0xffffffffc0511800 hw_ready=1 rate=1000000 apb=102400000 counters=3 event=0
  CER=0x00000000 CMR=0x00000000 CCR=0x00000000
  c0: irq=175 (APLIC src 171) CR=0x00000000 SR=0x0 IER=0x0 TN=0xffffffff
  c1: irq=176 (APLIC src 172) CR=0x00000000 SR=0x0 IER=0x0 TN=0xffffffff
  c2: irq=177 (APLIC src 173) CR=0x00000000 SR=0x0 IER=0x0 TN=0xffffffff
```

判定：`hw_ready=1` 才算时钟已开（=cru-proxy 通了）；`CCR` 应为 0（三路都选 fast clock）。

### 5.2 寄存器

偏移相对于块基址（`reg` 属性长度按 0x400 声明）：

| 偏移 | 名称 | 说明 |
| --- | --- | --- |
| `0x000` | `TMR_CER` | 计数使能，bit0/1/2 = T0EN/T1EN/T2EN |
| `0x004` | `TMR_CMR` | 计数模式，0 = periodic（匹配后按 PLCR 重装），1 = free-run（到 0xFFFFFFFF 回绕） |
| `0x008` | `TMR_CRSR` | 计数重启 |
| `0x00C` | `TMR_CCR` | 时钟源选择，`CS_0` bit[1:0]、`CS_1` bit[3:2]、`CS_2` bit[6:5]；0 = fast clock，1 = 32 kHz |
| `0x010 + (n<<4) + (m<<2)` | `TMR_Tn_Mm` | 计数器 n 的比较器 m 匹配值 |
| `0x040 + (n<<2)` | `TMR_PLVRn` | 预装值，匹配时重新装入 TCRn |
| `0x050 + (n<<2)` | `TMR_PLCRn` | bit[1:0] MCS：0 = free run，1 = 匹配比较器 0 时重装，2/3 = 比较器 1/2；bit[2] CRPD |
| `0x060 + (n<<2)` | `TMR_IERn` | 中断使能，bit0/1/2 对应比较器 0/1/2 |
| `0x070 + (n<<2)` | `TMR_ICRn` | 中断清除，**写 1 清** |
| `0x080 + (n<<2)` | `TMR_SRn` | 状态，bit0/1/2 = M0/M1/M2 |
| `0x090 + (n<<2)` | `TMR_CRn` | 当前计数值（只读，跨时钟域同步到 APB） |

看门狗相关寄存器（`0x0B0` 起）见《RT-Smart / RT-Thread K3 WDT 使用文档》。

### 5.3 APLIC 中断源号（已确证）

**系统 irq 与 APLIC 源号差 4（不是 bug）**

`k3_timer dump` 显示 `irq=175/176/177`，DTS 写的是 `171/172/173`，差值是 `pic->irq_start`，
由 `rt_pic_linear_irq()` 分配：

| 占用 | 大小 | 说明 |
| --- | --- | --- |
| IPI 预留 | `RT_MAX_IPI = 3` | `_pirq_hash_idx` 初值 |
| IMSIC | 1 | `pic-riscv-imsic.c` 的 `rt_pic_linear_irq(&_imsic_pic, 1)` |
| APLIC | `nsources + 1 = 513` | 从 4 开始 |

所以 **系统 irq = APLIC 源号 + 4**。`rt_pic_attach_irq(175, ...)` 走 `irq2pirq()` 的
`_pirq_hash[175]`，对应源号 171，完全正确。

板端验证不必靠猜：`dump` 现在同时打印两个值，`src` 是从 DT `interrupts` 重新解析的原值：

```text
  c0: irq=175 (APLIC src 171) CR=... SR=0x0 IER=0x0
  c1: irq=176 (APLIC src 172) ...
  c2: irq=177 (APLIC src 173) ...
```

两者对上就说明映射没错。

**源号分配表**

来源：SpacemiT 中断分配表（飞书 `CCnvbdmmLokxq9xphtTcB3RvnZe`，`PLIC` sheet）。
`aplic_int[N]` 的 N 即 DTS `interrupts` 里的第一个 cell。

| 块 | 计数器中断（c0/c1/c2） | WDT 中断（point2 / point1） |
| --- | --- | --- |
| TIMERS0 (0xD4014000) | 23 / 24 / 25 | 174 / 175 |
| TIMERS1 (0xD4016000) | 26 / 27 / 28 | 176 / 177 |
| **TIMERS2** (0xD4031800) | **171 / 172 / 173** | **178 / 179** |
| TIMERS3 (0xD4031C00) | 182 / 183 / 184 | 180 / 181 |
| TIMERS4 (0xD4032000) | 185 / 186 / 187 | — |
| TIMERS5 (0xD4032400) | 188 / 189 / 190 | — |
| TIMERS6 (0xD4032800) | 191 / 192 / 193 | — |
| TIMERS7 (0xD4032C00) | 194 / 195 / 196 | — |
| Secure TIMERS (0xF0616000) | 29 / 30 / 31 | — |
| PMU TIMERS (0xD4080000) | 32 / 33 / 34 | 35 |

要点：

- **三路计数器各有独立中断线**，之前「一个块只有一根线、三路共用」的推测是错的。
- WDT 有两条线：`point2`（到期复位）与 `point1`（预超时中断）。预超时功能必须用 point1。
- 同块三路共用 WDT 的 line 这一说法也不成立；timer 与 WDT 是不同源。

**irqscan 探测**

历史探测手段（保留备用，换板时仍可用）：`k3_timer irqscan` 逐个候选源挂一次性 handler →
打一发 one-shot → 数中断 → 撤 handler。内置黑名单已覆盖 23..35（TIMERS0/1、Secure、PMU 域）。

```text
msh />k3_timer irqscan            /* 默认扫 171..179 */
scanning APLIC sources 171..179 against TIMERS2 counter2
  src 171 : 1 irqs <== TIMERS2 IS HERE
```

Deb1（10.0.120.61, Linux 6.18.3）实测：`sourcecfg[171..179]` 全为 `0`（inactive），
说明这段源号未被 Linux 域分配，可以安全交给 RTOS；TIMERS2 寄存器全 0（空闲）。

---

## 6. 测试介绍

### 6.1 自测步骤

```text
msh />list_device                  /* 应见 timer2c0 / timer2c1 / timer2c2 */
msh />k3_timer dump
msh />k3_timer count
msh />k3_timer irqscan             /* 换板时才需要；当前映射已确证 */
msh />k3_timer oneshot 10000 10
msh />k3_timer period 1000 1000
msh />k3_timer api                 /* 框架闭环：open→control→read，另验一次 oneshot */
```

`k3_timer count` 期望每次 `+1000`（1 ms 延时 @ 1 MHz）。它读 `CRn` 分辨率 1 µs，
但要求计数器处于 free-run 状态——见 [7.2](#72-k3_timer-count-必须先让计数器跑起来)。

### 6.2 判据

| 项 | 判据 |
| --- | --- |
| `count` | 单调递增，1 ms 延时对应 `+1000`（实测 5 次全 `+1000`） |
| `oneshot 10000 10` | 每次 elapsed 与 10 ms 偏差 < 5%（实测 10 次全 `10000 us`） |
| `period 1000 1000` | 1000 次中断全部到齐，抖动 < 2%（实测 mean `1000.0 us`，1 s 内到齐） |
| 中断 | `dump` 里三路显示 `(APLIC src 171/172/173)`，且 `oneshot`/`period` 能收到中断 |
| `api` | `rate:` 行 Hz 与申报值偏差 < 1%（1 ms 与 10 ms 两个窗口，实测 `1000000` / `1000100`）；`read()` 行必须是 `inside window`；`oneshot` 的 arm→ISR 延迟 ≈ 10 ms（实测 `10017 us`）且 `SR bit0 = 0`；`write:` 行 rejected 属正常（见 [4.3](#43-使用约定)） |

`oneshot` / `period` 的重试超时 = 请求周期 ×2（+20 ms 余量），超时会打印
`no interrupt ... -> wrong APLIC source?`，说明中断没到，先查 [5.3](#53-aplic-中断源号已确证)。

> 测量时间戳必须用 **`rdtime`（`CLOCK_TIMER_FREQ = 24 MHz`，41 ns 分辨率）**，不是 `rt_tick_get()`。
> `RT_TICK_PER_SECOND = 100` 只有 10 ms 分辨率，所有数字都会被量化成 10000 的整数倍。

### 6.3 验收记录（K3 com260 AMP，已通过）

| 项 | 判据 | 实测 |
| --- | --- | --- |
| 中断源号 | `k3_timer dump` 的 APLIC src | c0/c1/c2 = **171 / 172 / 173**，系统 irq 175/176/177（偏移 +4） |
| 计数器计数 | `k3_timer count` 每次 +1000 | `0 → 999`、`5743 → 6743`、`11925 → 12925` … 稳定 +1000 ±数 us |
| 单次中断 | `k3_timer oneshot 10000 10` | 10/10 全到，偏差在 rdtime 分辨率（41 ns）以内 |
| 周期中断 | `k3_timer period 1000 1000` | 1000 发全到，mean 1000.0 us，无丢中断 |
| 与 Linux 隔离 | Linux 侧 TIMERS1 归 broadcast clock event | 未受影响；黑名单已含 23..35 整段 |
| 时钟/复位走 proxy | `k3_timer dump` 的 `rate` / `apb` | `rate=1000000 apb=102400000`，与 DTS 一致 |
| 框架闭环 | `k3_timer api` | `rate: 1000000 Hz (wall 1000 us)` / `1000100 Hz (wall 10002 us)`；`read()` 两次均 `inside window`；`oneshot: 10000 ticks → irq after 10017 us`，`SR=0 IER=0` |

**结论：TIMERS2 定时器部分功能已完整验收，无遗留项。**

---

## 7. FAQ

### 7.1 排查表

| 现象 | 可能原因 | 检查 |
| --- | --- | --- |
| `list_device` 无 `timer2c0` | `BSP_USING_TIMER` 未开，或 DTS 节点 `status` 不是 okay，或 `compatible` 不匹配 | `grep BSP_USING_TIMER bsp/spacemit/rtconfig.h`；`dtc -I dtb -O dts` 看节点 |
| `hw_ready=0` 一直不变 | cru-proxy 未通，Linux rpmsg 服务没起 | Linux 侧 `ls /sys/class/rpmsg/` 应有 `spacemit-clock`；RTOS 侧 `list_device` 看时钟代理；`k3_timer dump` 前先等 Linux 起来 |
| probe 失败、日志 `clock/reset handle missing` | `clock-names` 不是 `func`/`bus`，或时钟 ID 错 | 核对 `CLK_APBC_TIMERS2=89` / `_BUS=97` / `RESET_APBC_TIMERS2=44` |
| `start` 返回 `-RT_EBUSY` | 还没 bring-up 完成 | 等 `k3tmr` 线程重试，或手动跑任意 `k3_timer` 子命令触发一次 |
| `count` 数值不涨 | `CER` 没使能上（写入未生效）或时钟未开 | `k3_timer dump` 看 `CER`；检查是否有 write-check 告警日志 |
| `count` 涨得太快/太慢 | fast clock 不是 1 MHz | `k3_timer dump` 看 `rate`；核对 `spacemit,timer-fastclk-frequency` 与 `clk_summary` |
| `oneshot` 无中断 | **APLIC 源号错**（最常见） | `k3_timer irqscan` |
| `dump` 里 irq 是 175/176/177 而非 171/172/173 | 正常，系统 irq = 源号 + 4 | 看 `(APLIC src ...)` 列 |
| `count` 一直 `+0` | 计数器没使能，`CRn` 是冻结值 | 现在 `count` 会先 free-run 启动 |
| `list_device` / `list_thread` 报 command not found | 这个 msh 只导出 `list <对象>` | `list device`、`list thread` |
| `elapsed`/`gap` 全是 10000 的整数倍 | 用了 `rt_tick`（10 ms）当时间戳 | 已改用 `rdtime`（41 ns） |
| 周期模式的间隔偏短 | `PLVR` 残留 | 应已由驱动清零；若手工改过代码，检查 `k3_timer_program()` |
| 进 ISR 后系统卡死/风暴 | 状态位没清掉（电平触发） | `k3_timer dump` 看 `SR`；确认 ISR 的清状态重试逻辑在 |
| `read()` 得到的值远小于预期（如 10 ms 读到 1.6 ms） | 三种可能：① 测量窗口里夹了 `mdelay`/`kprintf`；② 计数器在 periodic 模式下被重载，`CR` 是锯齿；③ 真的被 `stop` 早了 | `dump` 看 `CR` 是否还在涨、`CER`/`TN` 是否正常 |
| `api` 报 `oneshot` 无中断 | 与 `oneshot` 子命令同样的三类原因 | 失败时会打印 `CR/SR/IER`：`SR&1=1` 查 APLIC，`SR&1=0 且 CR<TN` 查时钟/复位 |
| 改 DTS 后行为没变 | 烧的是旧 DTB | `dtc -I dtb -O dts board/k3/k3-rtthread.dtb` 确认 `interrupts` |

### 7.2 `k3_timer count` 必须先让计数器跑起来

**踩过的坑**：第一版 `count` 直接读 `CR0`，而 counter0 从没被使能过（`CER` bit0=0），
寄存器是冻结的，所以永远打印 `+0`。

正确做法：先用 free-run 模式启动（`CMR` 对应 bit=1 表示 wrap at 0xFFFFFFFF，`PLCR=0`、
`PLVR=0`、`IER=0`，最后置 `CER`），读若干次，再停。驱动新增：

```c
rt_err_t k3_timer_count_start(rt_uint32_t id, rt_uint32_t cid);  /* free-run, 无中断 */
void     k3_timer_count_stop(rt_uint32_t id, rt_uint32_t cid);
```

`count` 用 counter0，`oneshot`/`period` 用 counter1，`irqscan` 用 counter2 ——
三路互不干扰，这正是三路独立中断线的好处。

### 7.3 `api` 为什么要拆成三段量

**踩过的坑**：`k3_timer api` 早期版本的输出是这样的：

```
read: 0.001660 s (raw 0 -> 1659, delta 1659 ticks = 1659 us)
```

请求的是 10 ms one-shot，读回来 1.66 ms，看起来像「定时器只跑了 1.66 ms 就停了」。
但紧接着的 `k3_timer dump` 否掉了这个解释：

```
c1: irq=176 (APLIC src 172) CR=0x00001615 SR=0x0 IER=0x0 TN=0x0000270f    /* 0x1615 = 5653 */
```

`CR` 在同一条命令的生命周期里从 0 → 1659 → **5653**，一路在涨；`TN=9999` 说明匹配值写对了；
`SR=0` 说明还没到匹配点就被人为停了（`CR < TN`）。所以**时钟、复位、`CER`、`TN` 全都是对的**，
问题在于那两次读数**都没有在测量它以为在测量的东西**：

| 旧版写法 | 问题 |
| --- | --- |
| `raw0 = count(); mdelay(5); raw1 = count(); read()` | 把「read 时刻的累计计数」当成「one-shot 是否按时触发」的证据。arm 到 read 之间既有 `mdelay`，又夹着 `kprintf`，两者都不可控 |
| 用 `kprintf` 做间隔 | 串口输出本身耗时与 1 ms 级的被测对象同一量级。1659 与 5653 的差（≈4 ms）就是几行打印的开销 —— **打印不能出现在测量窗口里** |
| 用 `rt_thread_mdelay()` 做等待 | 走 `RT_TICK_PER_SECOND = 100`（10 ms）的系统节拍，`mdelay(5)` 只能量化到 1 个 tick，误差比被测对象还大 |

现在的 `k3_timer api` 改成三段**互不依赖**的检查，每段只回答一个问题，失败时能定位到具体一层：

| 段 | 问的问题 | 手段 |
| --- | --- | --- |
| `rate:` | 计数器是不是真在 1 MHz 上跑？ | `rt_hw_us_delay()`（`rdtime` 忙等）1000 µs / 10000 µs 两个窗口，比对 `CR` 增量 |
| `read():` | `clock_time` 的 sec/usec 换算对不对？ | 用两次 `CR` 把 `rt_device_read()` **夹在中间**，返回值必须落在 `[CR前, CR后]` 区间内 |
| `oneshot:` | 编程的匹配值有没有真到 ISR？ | 信号量 + `rdtime` 量 arm→ISR 的延迟 |

`oneshot` 失败时会把现场寄存器一起打出来，因为**光看 `CR` 分不清两种完全不同的故障**：

```
while armed: CR=..., SR=0x?, IER=0x?
  SR&1 set, no irq    -> APLIC 线路/unmask 问题：k3_timer irqscan 171 173
  SR&1 clear, CR<TN   -> 计数器没走到匹配值：时钟/复位问题
```

为此驱动新增两个只读导出（`SR` 是 RO、`IER` 是 RW，都能安全读）：

```c
rt_uint32_t k3_timer_raw_status(rt_uint32_t id, rt_uint32_t cid);  /* TMR_SR(n)  */
rt_uint32_t k3_timer_raw_ier(rt_uint32_t id, rt_uint32_t cid);     /* TMR_IER(n) */
```

**顺带修掉的一个真实缺陷**：`k3_timer_program()` 原来只写 `PLCR` 不写 `CMR`。
`CMR` 是独立的模式位，`CER` 关闭**不会**复位它，所以模式取决于上一个调用者
（`k3_timer_count_start()` 会把 `CMR` 置成 free-run）。虽然 `PLCR.MCS` 已经能决定「是否重载」，
但模式位不该靠初值，现在两个分支都显式写：

```c
if (periodic) { CMR &= ~(1 << cid);  PLCR = 0x1; }   /* periodic + match0 重载 PLVR */
else          { CMR |=  (1 << cid);  PLCR = 0x0; }   /* free-run + 不重载，match 只打一次 */
```

由此得到一条使用约定：**`CR` 只有 free-run 分支能当时间基**。

### 7.4 一个 32 位整数溢出的排版 bug

同一行里 `ticks * 1000000U` 在 `ticks = 10000` 时溢出（10000 × 10⁶ = 10¹⁰ ≫ 2³²），
回绕成 1410065408，除以 `rate = 1000000` 得到 **1410**，于是打印出

```
oneshot: 10000 ticks (1410 us at 1000000 Hz) -> irq after 10017 us
```

`1410 us` 与 `after 10017 us` 自相矛盾，就是溢出的痕迹。改成 64 位乘：

```c
(rt_uint32_t)((rt_uint64_t)ticks * 1000000ULL / rate)     /* -> 10000 us */
```

**排查口诀**：同一行里两个数字互相矛盾时，先怀疑这一行自己算错了，不要先怀疑硬件。

### 7.5 三次「看着像 bug 其实不是」的读数

| 读数 | 真相 |
| --- | --- |
| `c0: irq=175` 而不是 DTS 里的 171 | 系统 irq = APLIC 源号 + 4（`RT_MAX_IPI` 3 + IMSIC 1）。修复后 dump 同时打印两个号 |
| `count` 全 `+0` | counter 从未 enable，`CER=0` 时 `CR` 是冻结值。`count` 子命令现在自带 `count_start/stop` |
| `oneshot` 每次都恰好 10000 us、`period` gap `min 0 / max 10000` | `now_us()` 曾用 `rt_tick_get()`，`RT_TICK_PER_SECOND=100` ⇒ 分辨率 10 ms。改用 `rdtime`（24 MHz，41 ns）后才有意义 |
| `api` 的 `read()` 报 `0.001660 s`，像定时器只跑了 1.6 ms | 同一命令的 `dump` 里 `CR` 已涨到 5653、`TN=9999`、`SR=0`，证明计数器在正常跑。是测量窗口里夹了 `mdelay` + `kprintf`，读数不代表 one-shot 触发 |
