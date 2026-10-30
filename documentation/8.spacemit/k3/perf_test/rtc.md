# K3 RTC 使用说明

## 模块介绍

### 功能介绍

RTC（Real-Time Clock，实时时钟）用于读取和设置系统日期、时间，并在指定时刻产生闹钟通知。K3 RTC 驱动接入 RT-Thread RTC 框架，注册的设备名为 `rtc`。

硬件保存 Unix UTC 秒计数；应用可以通过标准 RTC 接口访问，也可以使用 MSH 命令查看和设置时间。



## 关键特性

### 特性

- 支持日期、时间读取和设置。
- 支持一次性绝对时间闹钟，通过 RT-Thread 闹钟框架通知应用。
- 支持秒计数和 `struct timeval` 访问接口。
- 支持 UTC 或本地日历形式的闹钟配置，硬件始终保存 UTC 秒。

### 性能参数

| 参数 | 说明 |
| --- | --- |
| 寄存器基址 | `0xd4010000` |
| 秒计数宽度 | 32 位无符号整数 |
| 时间分辨率 | 1 秒 |
| 时间戳范围 | `0`～`4294967295` |
| UTC 日期范围 | 1970-01-01 00:00:00～2106-02-07 06:28:15 |
| 硬件闹钟 | 1 个绝对秒值比较槽 |
| 微秒字段 | 读取为 `0`，设置时不参与硬件计时 |

硬件计数范围不等同于闹钟框架的日期范围；当前一次性闹钟目标年份最多到 2037 年。

## 配置介绍

### CONFIG 配置

启用 RTC 框架和 K3 RTC 驱动：

```kconfig
CONFIG_RT_USING_RTC=y
CONFIG_BSP_USING_RTC=y
```

`BSP_USING_RTC` 依赖 `RT_USING_OFW` 和 `BSP_USING_SPACEMIT_CRU_PROXY`，相关设备树、CRU proxy 和 OpenAMP 功能沿用 BSP 配置。不要同时启用软件 RTC 或其他名为 `rtc` 的设备。

使用闹钟时启用：

```kconfig
CONFIG_RT_USING_ALARM=y
```

使用本文的 RTC 测试命令时启用：

```kconfig
CONFIG_RT_USING_FINSH=y
CONFIG_FINSH_USING_MSH=y
CONFIG_FINSH_USING_SYMTAB=y
CONFIG_BSP_RTC_TEST=y
```

闹钟测试还需要 `CONFIG_RT_USING_HEAP=y` 和 `CONFIG_RT_USING_SEMAPHORE=y`。`date` 命令由 RTC 框架提供，不依赖 `BSP_RTC_TEST`。

### DTS 配置

RTC 节点位于 k3-rtthread.dts。使用时启用已有节点，不要重复创建同地址节点。

驱动通过 `func`、`bus` 获取时钟，通过 `rtc alarm` 获取闹钟中断，应保留这些名称。时钟和复位依赖 Linux 侧 CRU 代理服务及其 OpenAMP 通道。

#### pinctrl

K3 片上 RTC 使用内部寄存器和中断，当前节点无需额外的 `pinctrl` 配置。

#### 配置示例

将 RT-Thread 中已有 RTC 节点的 `status` 设置为 `okay`，完整配置如下：

```dts
rtc: rtc@d4010000 {
    compatible = "spacemit,k3";
    reg = <0x0 0xd4010000 0x0 0x100>;
    interrupt-parent = <&saplic>;
    interrupts = <21 4>, <22 4>;
    interrupt-names = "rtc 1Hz", "rtc alarm";
    clocks = <&proxy_apbc CLK_APBC_RTC>,
             <&proxy_apbc CLK_APBC_RTC_BUS>;
    clock-names = "func", "bus";
    resets = <&proxy_apbc RESET_APBC_RTC>;
    status = "okay";
};
```

当前驱动不使用 1 Hz 中断；未启用 `RT_USING_ALARM` 时也不使用闹钟中断。

同一硬件 RTC 只能由一个操作系统管理。RT-Thread 使用此 RTC 时，Linux 中指向同一寄存器地址的节点应关闭：

```dts
&rtc {
    status = "disabled";
};
```

## 示例使用

### API 介绍

| API | 说明 |
| --- | --- |
| `get_timestamp(time_t *timestamp)` | 读取 UTC 秒级时间戳 |
| `set_timestamp(time_t timestamp)` | 设置 UTC 秒级时间戳 |
| `set_date(year, month, day)` | 按本地时间设置日期 |
| `set_time(hour, minute, second)` | 按本地时间设置时、分、秒 |
| `rt_alarm_create()` | 创建闹钟对象，设置日历时间和回调 |
| `rt_alarm_start()` | 启动闹钟 |
| `rt_alarm_delete()` | 删除闹钟对象 |

时间读写接口返回 `RT_EOK` 表示成功。直接使用 `rt_device_control()` 时，`RT_DEVICE_CTRL_RTC_GET_TIME` / `SET_TIME` 的参数为 `time_t *`，`GET_TIMEVAL` / `SET_TIMEVAL` 的参数为 `struct timeval *`。

### 应用开发

以下示例先设置 UTC 时间戳，再读取结果。**运行会修改当前时间**，执行前应停止依赖系统时间的任务和闹钟；只需查询时可去掉设置操作。

```c
#include <rtthread.h>
#include <rtdevice.h>
#include <time.h>

int rtc_example(void)
{
    time_t now;
    rt_err_t ret;

    /* 2026-10-20 07:40:00 UTC */
    ret = set_timestamp((time_t)1792482000);
    if (ret != RT_EOK)
    {
        return ret;
    }

    ret = get_timestamp(&now);
    if (ret != RT_EOK)
    {
        return ret;
    }

    rt_kprintf("RTC timestamp: %lld\n", (long long)now);
    return RT_EOK;
}
```

开发闹钟应用时，通过 `rt_alarm_create()`、`rt_alarm_start()` 使用闹钟框架，不要与直接设置硬件闹钟的操作混用。填写目标日历时注意：

- 未启用 `RT_ALARM_USING_LOCAL_TIME`：使用 UTC 日历，可由 `gmtime_r()` 转换。
- 启用 `RT_ALARM_USING_LOCAL_TIME`：使用本地日历，可由 `localtime_r()` 转换。

闹钟回调应保持简短，仅通知工作线程；由工作线程调用 `rt_alarm_delete()` 回收对象，不要在回调中删除或重新配置闹钟。

## Debug 介绍

### MSH 命令行

以下命令均在 RT-Thread MSH 中执行：

| 命令 | 说明 |
| --- | --- |
| `list device` | 检查是否已注册 `rtc` 设备 |
| `date` | 查看当前时间、时间戳和时区 |
| `date 年 月 日 时 分 秒` | 按本地时区设置日期和时间 |
| `rtc_info` | 查看 RTC 时间戳、UTC/本地日历和闹钟状态 |

```text
msh> list device
msh> date
msh> date 2026 10 20 15 40 00
msh> rtc_info
```

`date` 使用本地时间，RTC 内部保存 UTC 秒。例如在 UTC+8 时区，上述设置对应 UTC 时间戳 `1792482000`。

## 测试介绍

### RTC 功能测试

启用测试配置后，可使用以下命令：

| 命令 | 说明 |
| --- | --- |
| `rtc_test` | 读写 RTC 并检查回读结果 |
| `rtc_alarm [seconds]` | 一次性闹钟测试，默认 10 秒，范围 1～86400 秒 |
| `rtc_alarm_aging [loops]` | 连续闹钟测试，默认 1000 轮，范围 1～1000000 轮，每轮延迟 3 秒 |

**读写测试**：

```text
msh> rtc_test
```

该命令将时间设置为 `2025-10-19 00:00:00 UTC`，不会自动恢复原值。执行前应停止依赖系统时间的任务和闹钟，测试后重新设置时间。最终输出 `RTC Test Done: PASS` 表示读写检查通过。

**一次性闹钟测试**：

```text
msh> rtc_alarm 10
```

等待后台输出 `one-shot alarm done: PASS`，表示本轮闹钟测试通过。

**连续闹钟测试**：

```text
msh> rtc_alarm_aging 20
```

检查最终输出包含 `aging done: 20/20 fired`；出现 `stopped`、`aborted` 或清理失败提示时，应检查失败日志。

闹钟测试启动后台线程后立即返回，命令返回不代表测试通过。同一时间只运行一个后台闹钟测试，测试期间不要调整 RTC 时间。

## 附录

### FAQ

**1. 为什么找不到 `rtc` 设备？**

检查 `BSP_USING_RTC` 是否启用、RT-Thread RTC 节点是否为 `okay`，以及 CRU proxy 和 OpenAMP 服务是否正常。确认 Linux 未同时管理同一硬件 RTC。

**2. 为什么找不到 RTC 测试命令？**

检查 `BSP_RTC_TEST`、`RT_USING_FINSH`、`FINSH_USING_MSH` 和 `FINSH_USING_SYMTAB`。闹钟测试还需要开启闹钟、堆和信号量支持。

**3. 为什么显示的时间与 UTC 相差 8 小时？**

`date` 显示本地时间。在 UTC+8 配置下，与 UTC 相差 8 小时是正常现象，不要把本地日历值直接当成 UTC 时间戳。

**4. 为什么闹钟没有触发？**

检查 `RT_USING_ALARM`、设备树中的 `rtc alarm` 中断，以及目标时间是否在将来。确认闹钟日历与 `RT_ALARM_USING_LOCAL_TIME` 配置一致，并避免在等待闹钟期间修改时间。
