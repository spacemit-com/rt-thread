# RT-Smart / RT-Thread K3 WDT 使用文档

本文档说明 SpacemiT K3 平台上 RT-Thread / RT-Smart 侧看门狗（WDT）驱动的使用方式。

K3 的看门狗不占独立模块，而是嵌在每个 APB TIMERS 块内（`TMR_WMER` 起的一组寄存器）。
在 AMP 方案下 WDT0（TIMERS0）由 Linux 使用，且参与 Linux 的 restart 握手；RT-Thread 使用 TIMERS2 内的 WDT2。
TIMERS 的看门狗到期会复位**整片 SoC**，Linux 会一起重启，因此在 RT-Thread 侧必须显式 arm，
驱动不会在 probe 时自动武装。

- 框架核心：`components/drivers/watchdog/`
- 驱动实现：`bsp/spacemit/driver/watchdog/k3_wdt.c`
- 私有头文件：`bsp/spacemit/driver/watchdog/k3_wdt.h`
- 自测命令：`bsp/spacemit/driver/watchdog/k3_wdt_test.c`
- 时钟/复位代理：`bsp/spacemit/driver/cru_proxy/`
- 时钟/复位 ID：`bsp/spacemit/board/k3/spacemit,k3-syscon.h`

---

## 1. 模块介绍

驱动分层与数据通路：

```
  业务代码 / 测试命令
        │  rt_device_find("wdt0")、rt_device_control(WDT_START / KEEPALIVE / ...)
        ▼
  RT-Thread WDT 框架            components/drivers/watchdog/dev_watchdog.c
        │  k3_wdt_ops->init / ->control
        ▼
  K3 WDT 驱动                   bsp/spacemit/driver/watchdog/k3_wdt.c
        │  k3_wdt_wr()：WFAR=0xBABA → WSAR=0xEB10 → 目标寄存器
        ▼
  TIMERS2 WDT 寄存器块          0xD4031800 + 0x0B0..0x0D0
        │
        ├── WCR=1 ──────────────► 计数器清零（喂狗）
        ├── WE=1 ───────────────► 256 Hz 计数
        ├── WRIE_P2=1 + WMR ────► match2 到期 ──► SoC 复位（Linux 一起重启）
        └── WRIE_P1=1 + WMR_P1 ─► match1 到期 ──► APLIC 178 ──► irq 182 ──► k3_wdt_isr()

  时钟：CLK_APBC_TIMERS2(89) / _BUS(97) ── cru_proxy ── RPMsg "spacemit-clock" ──► Linux
  复位：模块 reset 由同块 timer 驱动 deassert；MPMU_APRR.WDTR 本驱动完全不碰
```

### 1.1 位置

| 块 | 基址 | AMP 归属 |
| --- | --- | --- |
| WDT0 | `0xD4014000`（TIMERS0） | **Linux**（`watchdog@d4014000`，`spacemit-k1,wdt`） |
| WDT1 | `0xD4016000`（TIMERS1） | Linux 的 clocksource 块，不使用 WDT |
| **WDT2** | `0xD4031800`（TIMERS2） | **RTOS**（本文档） |
| WDT3 | `0xD4031C00` | 空闲 |
| WDT4..7 | `0xD4032000`..`2C00` | 空闲 |

RT-Thread 用 TIMERS2 里的 WDT2，**不碰 WDT0**：两侧都开看门狗会互相踢，且 WDT0 参与 Linux 的 restart 握手。

### 1.2 功能介绍

- **计数节拍**：源为 fast timer clock 经 /256 预分频，即 **256 Hz**（1 tick ≈ 3.906 ms）。
- **匹配寄存器 24 bit**，上限 `0xFFFFFF` ⇒ 最长 **65535 s**（约 18.2 h）。驱动换算：`WMR = seconds << 8`。
- **到期复位**：`WMER.WRIE_P2 = 1` 时匹配 2 触发 **SoC 级复位**，Linux 一起重启，不是 RTOS 单域复位。
- **预超时中断**：`WMER.WRIE_P1 = 1` 时匹配 1 产生中断，可在到期前记录现场或做最后处理。
- **双重访问密钥**：每次写寄存器前必须先写 `0xBABA` / `0xEB10`，否则写被静默丢弃。
- **probe 不 arm**：驱动只在 `RT_DEVICE_CTRL_WDT_START` 时才武装看门狗。

**访问密钥（必须）**

对 `WMER` / `WMR` / `WICR` / `WCR` / `WSR` 的**每一次写**之前，都必须先写 `WFAR = 0xBABA` 再写
`WSAR = 0xEB10`，否则写被硬件丢弃且**不报错**。表现为「设了超时但没生效」或「喂狗没喂上」。

驱动的 `k3_wdt_wr()` 把这三步封装在一起，业务代码不要绕过它直接写寄存器。

> `WICR` 是**只写**寄存器，读回值无意义。不能用它判断「有没有 pending 中断」，
> 只能靠 `WMER.WRIE_P1` 是否使能来判断预超时是否可能发生。

**与 Linux 驱动的差异（设计取舍）**

| 项 | Linux `spacemit-k1-wdt.c` | 本驱动 | 原因 |
| --- | --- | --- | --- |
| 模块 reset | 驱动自己 assert/deassert | **不做**，交给同块的 timer 驱动 | 同一块寄存器，WDT reset 会把 timer 一起打断 |
| `MPMU_APRR.WDTR` | 参与置位/清除 | **完全不碰** | 该 bit 属 Linux restart 握手，RT-Thread 改写会破坏 Linux reboot |
| probe 时是否 arm | 按 DTS 属性决定 | **一律不 arm** | TIMERS 的 WDT 复位是 **SoC 级**，会连带踢掉 Linux；必须显式 `WDT_START` |
| 预超时中断 | 支持 | 支持（可用则用） | 中断线与同块 timer 共享，ISR 先判 `WMER.WRIE_P1` |
| 时钟获取 | 直接 clk API | 走 cru-proxy，首次使用时才开 | probe 阶段 Linux rpmsg 服务还没起 |

**要强调的一点**：WDT2 超时 → **整片 SoC 复位**，Linux 一起重启。这不是 RT-Thread 单域复位。

### 1.3 源码结构介绍

```
|-- bsp/spacemit/driver/watchdog/k3_wdt.c          #K3 WDT 驱动
|-- bsp/spacemit/driver/watchdog/k3_wdt.h          #寄存器与私有结构定义
|-- bsp/spacemit/driver/watchdog/k3_wdt_test.c     #k3_wdt 自测命令
`-- bsp/spacemit/driver/watchdog/SConscript
```

### 1.4 AMP 资源约束

| 项 | 约束 |
| --- | --- |
| 复位范围 | TIMERS 的 WDT 复位是 **SoC 级**，会重启 Linux。不要在生产配置里由 RT-Thread 单方面长期 arm |
| `MPMU_APRR.WDTR` | **禁止触碰**，属 Linux restart 握手 |
| 模块 reset | 不 assert/deassert，交给同块 timer 驱动 |
| 与 WDT0 的关系 | Linux 的 WDT0 独立；两侧同时 arm 会互相踢（先到期的赢） |
| 与 timer 共享中断 | ISR 运行在每一条 timer 中断上，必须先判 `WMER.WRIE_P1` 再处理 |
| 访问密钥 | 每次写都要重新写 `0xBABA` / `0xEB10`，不能只写一次 |
| 时钟 = timer 的时钟 | 时钟关掉后 WDT 停止计数；不要在有看门狗时单独关 TIMERS2 的时钟 |

---

## 2. 关键特性

### 2.1 特性

| 特性 | 特性说明 |
| --- | --- |
| 计数节拍 | fast timer clock / 256 ⇒ 256 Hz（1 tick ≈ 3.906 ms） |
| 匹配位宽 | 24 bit（`0xFFFFFF`） |
| 超时范围 | 1 s ~ 65535 s |
| 到期动作 | SoC 级复位（`WRIE_P2=1`）或中断（`WRIE_P2=0`） |
| 预超时 | 支持，独立匹配点 `WMR_P1` |
| 写保护 | 双重密钥 `0xBABA` / `0xEB10` |
| 框架 | `RT_USING_WDT`（`dev_watchdog`） |

### 2.2 性能参数

- **计数节拍**
  256 Hz ⇒ 1 tick ≈ 3.906 ms，因此超时设定的量化粒度是 1 s，实际到期时刻相对设定值的偏差在一个 tick 以内。

- **超时范围**
  最小 1 s；输入低于 1 s 会被夹到 1 s 并打告警，超过 65535 s 同样被夹住。

- **预超时精度**
  `WMR_P1` 与 `WMR` 是同一时钟域的两个匹配点，`lead` 取秒级即可满足「到期前若干秒告警」的用法。

- **测试方法**
  用 `k3_wdt left` 观察剩余时间是否逐秒递减（喂狗后跳回满值），或用「喂 vs 不喂」对照实验确认到期复位通路；
  精度要求高时用示波器/逻辑分析仪量复位信号。

---

## 3. 配置介绍

主要包括 **驱动使能配置** 和 **DTS 配置**。

### 3.1 CONFIG 配置

`CONFIG_BSP_USING_WDT`：为 K3 看门狗驱动提供支持，默认情况，此选项为 `n`。

```
SpacemiT K3 BSP drivers
        Enable K3 watchdog (WDT inside TIMERS2) (BSP_USING_WDT [=n])
```

```kconfig
config BSP_USING_WDT
    bool "Enable K3 watchdog (WDT inside TIMERS2)"
    depends on RT_USING_OFW && RT_USING_CLK && BSP_USING_TIMER
    select RT_USING_WDT
    default n
```

依赖关系：`BSP_USING_WDT` 依赖 `BSP_USING_TIMER`（同块寄存器，timer 驱动负责 deassert 模块 reset）；
`select RT_USING_WDT` 拉入 `components/drivers/watchdog/`，否则链接时报
`undefined reference to rt_hw_watchdog_register`。

`k3_defconfig` 需要三行：

```
CONFIG_BSP_USING_TIMER=y
CONFIG_BSP_USING_WDT=y
CONFIG_RT_USING_WDT=y
# CONFIG_BSP_USING_WDT_TEST is not set
```

`BSP_USING_WDT_TEST` 单独控制测试命令 `k3_wdt`：

```kconfig
config BSP_USING_WDT_TEST
    bool "Enable K3 watchdog self-test command (msh: k3_wdt)"
    depends on BSP_USING_WDT && RT_USING_FINSH && RT_USING_MSH
    default n
```

| 开关 | 编进去的东西 | 默认 | 说明 |
| --- | --- | --- | --- |
| `CONFIG_BSP_USING_WDT` | `driver/watchdog/k3_wdt.c` | `n` | 驱动本体，产品镜像要打开 |
| `CONFIG_BSP_USING_WDT_TEST` | `driver/watchdog/k3_wdt_test.c` | `n` | 只提供 `k3_wdt` msh 命令；**`reset` 和 unfed 的 `start` 会整机复位**，产品镜像必须关掉 |

要用 `k3_wdt` 命令时临时打开：

```bash
cd ~/WorkSpace2/k3-amp/rt-thread
sed -i 's/# CONFIG_BSP_USING_WDT_TEST is not set/CONFIG_BSP_USING_WDT_TEST=y/' bsp/spacemit/.config
rm -rf bsp/spacemit/build && ./build.sh
```

**已验证**（两次独立编译）：

| `.config` | `rtthread.bin` | `__fsym_k3_wdt` | 编进去的 .o |
| --- | --- | --- | --- |
| 默认（TEST 关） | 1085440 | **不存在** | `k3_wdt.o` |
| `BSP_USING_WDT_TEST=y` | 1097728 | `T __fsym_k3_wdt` | `k3_wdt.o` + `k3_wdt_test.o` |

### 3.2 DTS 配置

**WDT 节点**

```dts
wdt2: watchdog@d4031800 {
        compatible = "spacemit,k3-wdt";
        reg = <0x0 0xd4031800 0x0 0x400>;
        spacemit,timeout-seconds = <60>;
        clocks = <&proxy_apbc CLK_APBC_TIMERS2>,
                 <&proxy_apbc CLK_APBC_TIMERS2_BUS>;
        clock-names = "func", "bus";
        interrupt-parent = <&saplic>;
        interrupts = <178 4>, <179 4>;   /* point2 到期 / point1 预超时 */
        status = "okay";
};
```

| 属性 | 说明 |
| --- | --- |
| `spacemit,timeout-seconds` | 默认超时（秒），默认 60、范围 1..65535；只在首次 `SET_TIMEOUT`/`START` 之前作为初值 |
| `clocks` | 与 timer2 **完全相同**的两个时钟；驱动不复位模块，靠 timer 驱动 |
| `interrupts` | 两条独立线：`178` = point2（到期复位）、`179` = point1（预超时中断）。驱动把同一个 handler 挂到两条线，靠 `WMER.WRIE_P1` 过滤。不填则没有预超时回调，功能不受影响 |

两个节点 `reg` 指向同一块地址是**有意为之**，DTC 会给一条 `duplicate unit-address` 警告，可忽略。

**中断**

`interrupts` 里写的是 **APLIC 源号**，运行时 `rt_dm_dev_get_irq()` 返回**系统 irq = 源号 + 4**
（`RT_MAX_IPI = 3` + IMSIC 1 个），所以 `178/179` 运行时是 **`182/183`**，日志里看到 182/183 是对的。

硬件手册只把两根线叫 `m1_timer2_wdt_irq0` / `_irq1`，**没写哪根对应哪个 match 点**。
已实测结论（K3 com260 AMP，2026-10）：

> **`aplic_int[178]` = WDT point1（match1，预超时中断）**
> **`aplic_int[179]` = WDT point2（match2，到期复位）**
>
> 即 `m1_timer2_wdt_irq0` = point1、`_irq1` = point2，与编号直觉一致，
> 但与「point2 编号更小」的猜测相反，早期 DTS 注释曾写反过。

DTS 里 `interrupts = <178 4>, <179 4>;` 保持这个顺序即可（驱动对两条线挂同一个 handler，
顺序只影响 dts 可读性，不影响功能）。复现探测方法见 [6.2](#62-中断线路归属探测不复位可随时做)。

**时钟**

与 TIMER 共用同一组时钟（`CLK_APBC_TIMERS2` = 89 / `CLK_APBC_TIMERS2_BUS` = 97），
通过 `spacemit,cru-proxy` 的 RPMsg RPC 获取，首次使用时才开（probe 阶段 Linux rpmsg 服务还没起）。
`SET_TIMEOUT` / `START` 会先尝试开时钟（`k3_wdt_clock_on()`），首次调用可能因为 cru-proxy
未就绪返回错误；稍后重试即可。

---

## 4. 接口介绍

### 4.1 标准 watchdog 框架 API

```c
#include <drivers/dev_watchdog.h>

rt_device_t dev = rt_device_find("wdt0");
rt_device_open(dev, RT_DEVICE_OFLAG_RDWR);

rt_uint32_t timeout = 30;
rt_device_control(dev, RT_DEVICE_CTRL_WDT_SET_TIMEOUT, &timeout);
rt_device_control(dev, RT_DEVICE_CTRL_WDT_START, RT_NULL);

/* 周期性喂狗 */
while (1) {
    rt_device_control(dev, RT_DEVICE_CTRL_WDT_KEEPALIVE, RT_NULL);
    rt_thread_mdelay(5000);
}

rt_uint32_t left;
rt_device_control(dev, RT_DEVICE_CTRL_WDT_GET_TIMELEFT, &left);

rt_device_control(dev, RT_DEVICE_CTRL_WDT_STOP, RT_NULL);   /* 解除 */
```

支持的命令：

| 命令 | 参数 | 说明 |
| --- | --- | --- |
| `RT_DEVICE_CTRL_WDT_SET_TIMEOUT` | `rt_uint32_t *` 秒 | 写入 `WMR = sec << 8`，同时更新内部记录 |
| `RT_DEVICE_CTRL_WDT_GET_TIMEOUT` | `rt_uint32_t *` | 读当前设定值 |
| `RT_DEVICE_CTRL_WDT_GET_TIMELEFT` | `rt_uint32_t *` 秒 | 读 `WVR` 双读比对后换算 |
| `RT_DEVICE_CTRL_WDT_KEEPALIVE` | 无 | 写 `WCR = 1` 清计数 |
| `RT_DEVICE_CTRL_WDT_START` | 无 | 清 `WSR`、喂一次、`WMER = WE\|WRIE_P2` |
| `RT_DEVICE_CTRL_WDT_STOP` | 无 | 先喂一次再 `WMER = 0` |

设备名见 [5.3](#53-设备名是-wdt0不是-wdt)。

### 4.2 驱动导出的调试 API

```c
rt_err_t k3_wdt_boot_status(rt_uint32_t *wsr);  /* 读 WSR.WTS：本次启动是否由看门狗引起 */
rt_err_t k3_wdt_dump(void);                     /* 打印全部相关寄存器 */
rt_err_t k3_wdt_probe_window(rt_uint32_t timeout_s, rt_uint32_t lead_s);
                                                /* point1/point2 线路归属探测，不复位 */
```

两个读寄存器的辅助函数**会先开时钟**（`k3_wdt_clock_on()`）：APB 块被门控时读寄存器无效，
所以 `clk_on=0` 时它们返回 `-RT_EBUSY` / `-RT_ENOENT` 并打印 `clk=unavailable`，
而不是把总线浮空值当成真实寄存器值报出来。

---

## 5. Debug 介绍

### 5.1 shell 调试

```text
msh />k3_wdt status
msh />k3_wdt set <sec>
msh />k3_wdt start
msh />k3_wdt stop
msh />k3_wdt left
msh />k3_wdt keepalive <sec> <ms>
msh />k3_wdt reset
msh />k3_wdt pretimeout <lead_sec> [timeout_sec]
```

`k3_wdt status` 输出示例：

```text
WDT base=0xffffffffc0511800 clk_on=1 timeout=60 s irq=183 (point1, src 179) / 182 (point2, src 178)
  WMER=0x00000000 WMR=0x00003c00 WSR=0x00000000 WCR=0x00000000
  WVR=0x00000000 WMR_P1=0x00000000
last boot caused by the SoC watchdog: no
```

如果 cru-proxy 还没就绪（`clk_on=0`），输出会变成：

```text
WDT base=0xffffffffc0512800 clk=unavailable, register read skipped
  the APB block is clock-gated; Linux clock proxy not ready yet
last boot caused by the SoC watchdog: unknown (clocks off, Linux clock proxy not ready)
```

此时所有寄存器值都不可信，也不要去读 —— 等 `cru_proxy service` 报 `clock=1` 后再查。

字段判读：

| 字段 | 含义 |
| --- | --- |
| `WMER=0` | 未 arm（正常待机态） |
| `WMER=0x3` | `WE\|WRIE_P2`，已 arm，超时即复位 |
| `WMR=0x3c00` | 60 s（`0x3c00 >> 8 = 60`） |
| `WSR.WTS=1` | **本次复位来自看门狗**（DDR bring-up 阶段不可靠，见 [7.2](#72-wsrwts-为什么不能当验收判据)） |

### 5.2 寄存器

| 偏移 | 名称 | 说明 |
| --- | --- | --- |
| `0x0B0` | `TMR_WFAR` | 写访问密钥第 1 步，写 `0xBABA` |
| `0x0B4` | `TMR_WSAR` | 写访问密钥第 2 步，写 `0xEB10` |
| `0x0B8` | `TMR_WMER` | bit0 `WE` 计数使能；bit1 `WRIE_P2` 匹配 2 → 复位（或中断）；bit2 `WRIE_P1` 匹配 1 → 中断（预超时） |
| `0x0BC` | `TMR_WMR` | 匹配值（24 bit），`seconds << 8` |
| `0x0C0` | `TMR_WSR` | bit0 `WTS`：上次复位来自看门狗，**写 0 清** |
| `0x0C4` | `TMR_WICR` | 中断清除，**只写（WO）**：bit0 清 match2、bit1 清 match1 |
| `0x0C8` | `TMR_WCR` | 写 1 清计数（喂狗） |
| `0x0CC` | `TMR_WVR` | 当前计数值（只读，跨时钟域，需双读比对；与匹配寄存器同为 24 bit） |
| `0x0D0` | `TMR_WMR_P1` | 预超时（point1）匹配值 |

### 5.3 设备名是 `wdt0`，不是 `wdt`

`rt_dm_dev_set_name_auto(&wdt->parent.parent, "wdt")` 的 uid 从 **0** 开始
（`dm.c` 里 `pt->uid = uid = 0`），所以第一个看门狗注册成 **`wdt0`**。

测试命令第一版按 `rt_device_find("wdt")` 查，于是一路打印
`device wdt not found; is BSP_USING_WDT enabled?` —— 驱动其实 probe 成功了，只是名字对不上。
现在按 `wdt0` → `wdt1` → `wdt` 回退，并打印实际使用的设备名。

排查第一步：

```text
msh />list device          /* 本次 msh 没有 list_device，要带空格 */
```

`wdt0` 在列表里 = probe 成功，剩下才是 clk / rpmsg 的问题。

---

## 6. 测试介绍

### 6.1 不会真复位的部分（先做）

```text
msh />k3_wdt status
msh />k3_wdt set 10
msh />k3_wdt left
msh />k3_wdt keepalive 8 1000
msh />k3_wdt left
msh />k3_wdt start
msh />k3_wdt stop
```

**`keepalive` 本身不 arm 看门狗**，它只发 `KEEPALIVE`（写 `WCR`）。因此在 `start` 之前
`WE=0`、计数器根本没跑，`left` 会一直显示满值 —— 那是**没有意义的读数，不是喂狗成功的证据**。
要验证喂狗，必须先 `start` 再 `keepalive`：

```text
msh />k3_wdt set 10
msh />k3_wdt start          ← WE=1, WRIE_P2=1（超时会复位）
msh />k3_wdt keepalive 20 1000   ← 20 s，每 1 s 喂一次，超时只有 10 s
```

`keepalive` 跑满 20 s 而板子没复位 ⇒ 喂狗生效。中途复位 ⇒ 密钥序列写丢了或 `WCR` 没写进去。

`k3_wdt left` 在 `start` 之后才应逐秒递减、喂狗后跳回满值。

### 6.2 中断线路归属探测（不复位，可随时做）

复现方法：

```text
msh />k3_wdt pretimeout 5 30
```

驱动会把两个 match 都配成中断、且**不复位**：

| 寄存器 | 值 | 含义 |
| --- | --- | --- |
| `WMR` | `30 << 8` | match2 = 30 s（到期点） |
| `WMR_P1` | `25 << 8` | match1 = 25 s（预超时点） |
| `WMER` | `WE \| WRIE_P1` | **`WRIE_P2=0` ⇒ 到期只产生中断，不复位** |

然后看串口：

```text
[W/wdt.k3] window event 1: irq=182 (APLIC src 178) at t=144760 ms
[W/wdt.k3] window event 2: irq=183 (APLIC src 179) at t=149750 ms
[I/wdt.k3] window probe complete, watchdog disarmed (no reset was armed)
```

判读：**先到的那根线是 point1（25 s 点），后到的是 point2（30 s 点）**。

| 观察 | 结论 |
| --- | --- |
| `event 1` = `src 178`，`event 2` = `src 179`，间隔 4990 ms ≈ lead 5 s | 178 = **point1**，179 = **point2** |
| 两个时间戳之差 ≈ `lead` | 确认探测逻辑正确（差值等于 match1 与 match2 的距离） |
| 全程无复位 | 确认 `WRIE_P2=0` 时到期只发中断 |

两个 event 的时间差应当约等于 `lead`，这是判断「探测本身有没有跑对」的最快自检。

探测结束后 `WMER=0`，看门狗已 disarm，`k3_wdt status` 应显示 `WMER=0x00000000`。
两分钟内没看到任何 `window event` ⇒ 两条中断线都没进来，先跑 `k3_timer dump` 确认
`irq` 不是 `-1`，再回 [7.1](#71-排查表) 排查表。

### 6.3 真复位验收（最后做）

用**「喂 vs 不喂」对照实验**，不要指望 `WSR.WTS`。原因见 [7.2](#72-wsrwts-为什么不能当验收判据)：
DDR bring-up 阶段复位后必须人工重新 `fastboot` 下载固件，中间隔了 SPL/U-Boot 整条流程，
`WSR` 读回来已经被 `WDT_START` 清过，或者 WDT 子块还处于 `MPMU_APRR.WDTR` 清零导致的复位态。

**A 组（不喂）**：

```text
msh />k3_wdt set 10
msh />k3_wdt start
          armed, timeout 10 s, WMER readback 0x00000003 (reset on expiry)
msh />k3_wdt left
          ...
```

敲完 `start` 就停手，别敲别的命令。预期 **~10 s 后整机复位**。

**B 组（喂）**：

```text
msh />k3_wdt set 10
msh />k3_wdt start
msh />k3_wdt keepalive 20 1000
          t=1s left=9s
          t=2s left=9s
          ...
          survived 20 s
```

实测输出（本项目已通过）：

```text
t=1s  left=4s      ← start 到敲命令之间隔了 6 s，属正常
t=2s  left=9s
t=3s  left=9s
...
survived 20 s
```

| 组 | 变量 | 预期 | 实测 |
| --- | --- | --- | --- |
| A | `WCR` 不写 | ~10 s 复位 | 整机复位 |
| B | 每 1 s 写 `WCR` | 存活 20 s | `survived 20 s` |

两组唯一的差别是 `WCR` 写不写 ⇒ `WMER.WRIE_P2=1` 的到期复位通路是通的，
`keepalive` 也确实在重置计数（`left` 每次回到 9 s 而不是继续往 0 掉）。

> 执行前确认没有其他长时间任务，且串口能看到完整的重启日志。
> 只做 A 组也能证明「到期会复位」，但没有 B 组就无法排除「10 s 后复位是因为别的
> 原因」——两组必须都做。

---

## 7. FAQ

### 7.1 排查表

| 现象 | 可能原因 | 检查 |
| --- | --- | --- |
| `list_device` 无 `wdt0` | `RT_USING_WDT` 未开（还会导致链接失败），或 DTS 节点没启用 | `grep RT_USING_WDT rtconfig.h`；`dtc` 看 `watchdog@d4031800` |
| `set` 返回错误 | cru-proxy 未就绪 | 等 Linux 起来；`k3_wdt status` 看 `clk_on` |
| 设了超时不复位 | 写被密钥保护丢弃 | 确认走的是驱动 `k3_wdt_wr()`；`k3_wdt status` 看 `WMER` 是否 `0x3` |
| `WMER=0x3` 但不复位 | `WMR` 写失败或计数没在走 | 间隔 1 s 连读两次 `WVR`，应递增；`k3_wdt left` 应递减 |
| 喂狗了还是复位 | 喂间隔 > 超时，或喂了别的块 | 喂间隔留 1/3 余量；确认 `WMR` 已是目标值 |
| `WSR` 读回一直 0 | 时钟没开（门控时读寄存器无效） | 先 `k3_wdt status` 看 `clk_on=1` |
| `status` 打印 `clk=unavailable` 或 `last boot ... unknown` | cru-proxy 未就绪，寄存器读被驱动主动拦掉 | 等 `cru_proxy service` 报 `clock=1` 后重跑 |
| `keepalive` 期间 `left` 一直满值 | **没 `start`，`WE=0`，计数器没跑** | 先 `k3_wdt start` 再 `keepalive` |
| `pretimeout` 收不到任何 `window event` | 两根中断线都没挂上，或源号写错 | `k3_timer dump` 看 irq 是否 `-1`；对照 timer 文档的源号表 |
| `pretimeout` 只来一个 event 就复位了 | `WRIE_P2` 没清 0（仍按复位模式工作） | 确认走的是 `k3_wdt_probe_window()`，`WMER` 应为 `0x5`（`WE\|WRIE_P1`） |
| WDT 真复位后重新进 U-Boot 的 fastboot | 与 WDT 无关：DDR bring-up 阶段固件不落盘，复位后 DDR 内容丢失，BROM 找不到镜像必然进下载模式 | 重新 `fastboot` 烧一遍即可 |
| 用 `WICR` 判断 pending 失败 | `WICR` 只写 | 改用 `WMER.WRIE_P1` |
| 重启后 `WTS=1` 但没设超时 | 上次运行的代码里 arm 了 | 查是否残留 arm 逻辑；`WSR` 只是指示位，需写 0 清 |

### 7.2 `WSR.WTS` 为什么不能当验收判据

当前开发阶段固件是**用 `fastboot` 烧到 DDR 里跑的，没有落到 eMMC/UFS**。
WDT 复位是热复位，DDR 内容随之丢失，BROM 复位后去存储介质里找镜像，找不到就停在
USB 下载模式。

由此得到两条验收上的结论：

| 结论 | 说明 |
| --- | --- |
| **`WSR.WTS` 在 DDR bring-up 阶段不能当验收判据** | ① `WDT_START` 自己会 `wr(WSR, 0)` 清掉它；② 复位后要人工重新下载固件才能跑起来，中间隔了 SPL/U-Boot 整条 fastboot 流程；③ `MPMU_APRR.WDTR` 在 WDT 复位事件中被硬件清零，没人 negate 时 WDT 子块处于复位态，`WSR` 读回也是 0 |
| **改用「喂 vs 不喂」对照实验** | 唯一变量是 `WCR` 写不写，其余完全相同 |

对照实验（本项目实测通过）：

| 组 | 超时 | 喂狗 | 预期 | 实测 |
| --- | --- | --- | --- | --- |
| A | 10 s | 每 1 s 喂一次 | 存活 20 s 以上 | `keepalive 20 1000` → `left` 稳定 9 s，`survived 20 s` |
| B | 10 s | 不喂 | 约 10 s 后复位 | 整机复位 |

A 组存活、B 组复位，两者唯一的差别是 `WCR` 有没有被写 ⇒ `WMER.WRIE_P2 = 1` 的
「到期复位」通路是通的。

`/proc` 之类的启动归因读不到是正常的：

```text
k3_wdt status
  last boot caused by the SoC watchdog: unknown
```

原因同上：`WSR` 在重新下载固件的那一轮里已经被 `WDT_START` 清过，或者 WDT 子块
还处于 `MPMU_APRR.WDTR` 清零导致的复位态。
