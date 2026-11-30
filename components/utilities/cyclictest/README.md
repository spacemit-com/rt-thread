# cyclictest（RT-Thread / RT-Smart）

基于 rt-tests 0.92 的绝对期限睡眠子集，用于测量 RT-Thread/RT-Smart 内核线程的周期唤醒延迟。组件以 msh 命令编入内核，不构建独立用户态 ELF，也不要求部署 rootfs。

本实现针对 K3 RISC-V 的 24 MHz `rdtime` 时基，并通过 RT-Thread `rt_hrtimer` + completion 路径等待事件。它不是 Linux `cyclictest` 的完整移植，Linux 专有的调度策略、信号定时器、NUMA、tracing 和 PM QoS 等选项不在支持范围内。

## 快速上手：CPU + 内存压力下测延迟

适用 **K3 四核 RT-Thread**。在板端 `msh` 控制台逐步执行下面的命令，代码块内每行是一条命令，不要一次粘贴整个流程。固件需已启用 `cyclictest`、`cpustress` 和 `memstress`；出现 `command not found` 时先按各组件的构建说明启用并部署固件。

本流程测量：每个 CPU 上同时有 CPU 计算、内存读写和一个高优先级周期线程时，周期线程的唤醒延迟。

| 项目 | 本流程设置 |
| --- | --- |
| CPU 压力 | 4 个 worker，分别绑定 CPU 0–3，固定 `int64` 方法，默认目标负载 90% |
| 内存压力 | 4 个 worker，分别绑定 CPU 0–3，默认 `bandwidth/rw`，合计 16 MiB |
| 延迟测量 | 4 个线程，分别绑定 CPU 0–3，周期均为 1 ms，测量 60 秒 |
| 优先级 | cyclictest 默认 1，压力 worker 为 22；数值越小优先级越高 |

### 第 1 步：先测空载，保存结果

先执行以下命令，清理此前可能遗留的压力任务：

```sh
cpustress stop
memstress stop
```

如果任务原本在运行，等两个组件各自输出 `finished`；提示 `not running` 则可继续。然后执行：

```sh
cyclictest -n -t4 -a -i1000 -d0 -D60 -q
```

等待约 60 秒，保存最终报告的 4 行 `T:` 数据，标记为“空载”。这里的空载指没有这两个压力组件，系统其他任务仍可能运行。`-d0` 使四个线程周期相同；`-q` 避免周期性打印干扰测量。

### 第 2 步：启动 CPU 和内存压力

下面两条命令需要依次执行，两种压力会同时在后台运行：

```sh
cpustress start --workers=4 --bind --method=int64 --seconds=0
memstress start --bytes=16M --workers=4 --bind --seconds=0
```

`start` 返回提示符后即可输入下一条，不需要加 `&`。`--seconds=0` 表示一直运行到手动停止，保证不会在测量中途因超时结束。内存命令省略了默认的 `--test=bandwidth --method=rw`，以满足 shell 长度限制。

### 第 3 步：确认压力确实在运行

```sh
cpustress status
memstress status
```

隔几秒再执行一次这两条命令。确认两个组件均为 `running`，各 worker 的 `ops` 持续增加，且 `errors=0`。仅看到 `background start requested` 不代表 worker 已成功启动。如果提示内存不足或 `failed`，先停止并处理错误，不要将接下来的结果标记为双重压力测试。

### 第 4 步：保持压力，测量 60 秒

```sh
cyclictest -n -t4 -a -i1000 -d0 -D60 -q
```

这条命令与空载测量完全相同。**cyclictest 在前台运行，结束前控制台不能接受下一条命令；后台压力会继续运行。** 等提示符返回，保存 4 行 `T:` 数据，标记为“CPU + 内存”。当前没有 Ctrl-C 停止接口，因此保留 `-D60`。

### 第 5 步：检查压力结果，再停止

```sh
cpustress status
memstress status
cpustress stop
memstress stop
```

先确认两个压力组件仍在运行、计数增长且无错误，再等待两者各自的最终 `finished` 和结果输出。`stop` 只提交停止请求；若提示 `control busy, retry shortly`，稍后重试对应命令。确认都结束后再开始下一组测试。

### 怎么判断结果

对同一个 CPU，比较空载和加压后的 `Max`、`Avg`、`C`、`Skipped`：

| 字段 | 看什么 |
| --- | --- |
| `Max`（us） | 本次观测到的最大唤醒延迟；是否超过业务允许的延迟 |
| `Avg`（us） | 平均延迟变化；不能单凭平均值低就判定实时性好 |
| `Skipped` | 错过且没有采样的周期数；增加说明有更多截止点未及时处理 |
| `C` | 实际有效样本数；结合 `Skipped` 检查采样情况，不能把少采样误认为低延迟 |

按 CPU 分别记录，不要把不同 CPU 的 `Max` 混成平均值。60 秒结果只是该次运行的观测值，不是系统最坏延迟上界。当前命令不直接输出 P99/P99.9。

需要定位是哪种压力影响更大时，每组都从“两个压力组件已停止”开始，沿用上述状态检查、测量和停止步骤：

| 独立测试组 | 第 2 步启动哪些命令 | 测量命令 |
| --- | --- | --- |
| 空载 | 都不启动 | 第 4 步原命令 |
| 仅 CPU | 只执行 cpustress 启动行 | 第 4 步原命令 |
| 仅内存 | 只执行 memstress 启动行 | 第 4 步原命令 |
| CPU + 内存 | 两条启动行都执行 | 第 4 步原命令 |

### 可选：换成移植自 stress-ng 的内存算法

上面的默认内存读写负载是独立实现。若要使用移植的 stress-ng vm 方法，在上一组完全结束后，将第 2 步的内存启动行**替换为**：

```sh
memstress start --test=upstream --bytes=16M --workers=4 --bind --seconds=0
```

需要固件启用 `MEMSTRESS_UPSTREAM`；默认轮换已移植的 8 种方法。其余步骤不变，结果单独标记为“CPU + upstream 内存”，不要与默认读写负载混为同一组条件。

CPU 和内存 worker 共享各核的执行时间，90% 是 CPU 压力组件的目标参数，不是两种负载并行时实测 CPU 占用率。周期线程优先级更高，用于观察高优先级任务在后台负载下的唤醒情况。绑核只固定这些线程的位置，不隔离中断、内核或其他任务。各类压力算法和参数详见 [cpustress](../stress-ng/cpustress/README.md) 与 [memstress](../stress-ng/memstress/README.md)。

## 用法

```text
cyclictest --help                              # 显示帮助；-h 是直方图选项
cyclictest --version                           # 显示移植版本
cyclictest -n -i1000 -l5000 -q                 # 单线程，1 ms 周期，5000 个样本
cyclictest -n -i1000 -D10 -q                   # 单线程，运行约 10 秒
cyclictest -n -t4 -a -i1000 -d0 -l5000 -q      # 4 个线程，轮询绑定到各 CPU
cyclictest -n -t4 -a1 -i1000 -d0 -l5000 -q     # 4 个线程全部绑定到 CPU 1
cyclictest -n -h1000 -i1000 -l10000 -q         # 1000 个 1 us 直方图桶
```

`-l` 和 `-D` 都可以使用；同时指定时，任一条件满足，工作线程就会结束。`-l` 限制每个线程记录的有效样本数，`-D` 为每个线程设置从其启动时间轴计算的时长上限。

默认 `-l` 为 0、`-D` 未启用，因此不带上限的命令会一直运行。msh 命令在前台等待所有工作线程完成，当前实现没有为运行中的命令提供 Ctrl-C 停止或后台停止接口；实际测试时应至少指定一个正数的 `-l` 或 `-D`，否则只能通过复位等方式结束。

采样开始前，命令会创建所有工作线程并等待它们到达启动门闩，然后同时释放它们。命令提示符要等所有工作线程完成、最终统计打印完毕后才返回。quiet 模式下控制线程通过计数信号量等待全部 worker 的一次合并结束通知，不在采样期间每 10 ms 扫描 worker，也不再因单个 worker 正常结束而唤醒；每个 worker 的首次错误仍立即通知。非 quiet 模式保留周期性统计检查。合并通知在所有 worker 完成采样和 timer 同步、发布 done 后发出；不添加结束屏障，先完成的 worker 仍可进入内核退出/回收路径，因此没有消除全部收尾干扰。启动失败时控制线程直接进入有超时的清理轮询，不依赖合并通知。准备、线程创建和最终报告输出不属于采样窗口，但会影响命令的总墙钟耗时。

短选项支持 `-i1000`、`-i 1000` 和 `-i=1000`；长选项支持 `--interval=1000` 和 `--interval 1000`。不要把无值短选项合并成 `-nq`。未知选项、缺少参数、越界值和位置参数都会被拒绝。

## 参数

| 参数 | 默认值 | 含义与范围 |
| --- | --- | --- |
| `-n` / `--nanosleep` | 无需指定 | Linux 命令行兼容标志；不切换 RT-Thread 的等待实现 |
| `-t[N]` / `--threads[=N]` | `1` | 工作线程数 `1..64`；单独写 `-t` 时按 `RT_CPUS_NR` 创建线程 |
| `-i I` / `--interval=I` | `1000` us | 基础周期，范围 `1..1000000` us |
| `-d D` / `--distance=D` | `500` us | 相邻线程的周期增量，范围 `0..1000000` us |
| `-l L` / `--loops=L` | `0` | 每线程有效样本数；0 表示不启用样本数上限 |
| `-D T` / `--duration=T` | 不启用 | 正数时长；无后缀按秒，也接受小写 `s`、`m`、`h`、`d` |
| `-p P` / `--priority=P` | `1` | RT-Thread 原生线程优先级，范围 `0..RT_THREAD_PRIORITY_MAX-1` |
| `-a[CPU]` / `--affinity[=CPU]` | 不绑定 | `-a` 轮询分配 CPU，`-aN` 把所有线程绑定到 CPU N |
| `-h H` / `--histogram=H` | 不启用 | H 个 1 us 直方图桶，范围 `1..1000000` |
| `-q` / `--quiet` | 不指定 | 关闭运行期间的周期性统计输出；仍打印启动信息和最终报告 |
| `--help` | — | 打印帮助并返回；`-h` 不是帮助选项 |
| `--version` | — | 打印移植版本并返回 |

非直方图模式中，第 `j` 个线程（从 0 开始）的有效周期为：

```text
interval(j) = I + j * D
```

所有有效周期都必须不超过 1000000 us。直方图模式下所有线程都使用 `I`，`-d` 被忽略；为了限制内存使用，多线程直方图的桶数不能超过 65536，单线程可以使用更大的直方图。

时长示例：`-D10`、`-D10s`、`-D2m`、`-D1h`、`-D1d`。不支持小数、大写后缀或 `sec`、`min` 等长后缀；数值及换算结果必须能放入 64 位时基计数器。

## CPU 绑核与优先级

本组件要求 `RT_USING_SMP`，线程数和 CPU 范围由编译配置中的 `RT_CPUS_NR` 决定。当前 SpacemiT K3 示例配置为 4 个 RT-Thread CPU，编号为 0..3。

- 不指定 `-a`：工作线程不通过 cyclictest 显式绑定，由 RT-Thread 调度器放置。
- 指定裸 `-a`：第 0、1、2 个线程依次绑定到 CPU 0、1、2；到达 CPU 数量后循环分配。
- 指定 `-aN`：所有工作线程绑定到 CPU N，N 必须小于 `RT_CPUS_NR`。
- 绑定发生在 `rt_thread_startup()` 之前，因此第一个采样周期也受目标 CPU 约束。
- 报告中的 `CPU:-1` 表示本命令没有请求绑定；它不是线程运行结束时实际所在 CPU 的采样值。

绑核使用 RT-Thread 的 `RT_THREAD_CTRL_BIND_CPU` 接口，只固定线程可以运行的位置，不保证 CPU 独占。中断、关闭中断区间、其他更高优先级线程和同一 CPU 上的其他工作仍会影响结果。

`-p` 使用 RT-Thread 原生优先级，不等同于 Linux `SCHED_FIFO` 的 1..99 标度。RT-Thread 中数值越小优先级越高；当前 K3 配置若 `RT_THREAD_PRIORITY_MAX=32`，合法范围就是 `0..31`。所有 cyclictest 工作线程使用同一个 `-p` 值，默认值为 1。提高优先级也不能消除中断和更高优先级内核活动的影响。

## 读懂报告

启动阶段会输出时基和调度器说明。使用 `-q` 时，采样期间不输出周期性统计；所有工作线程完成后输出最终报告。下面的数字只是格式示例，不代表任何板卡的实测性能：

```text
# Final results (latency in us; skipped deadlines are not samples)
T: 0 P: 1 CPU:-1 I:1000 C:5000 Min:2 Act:4 Avg:5 Max:137 Skipped:3
```

字段含义如下：

- `T`：工作线程索引，从 0 开始，不是 RT-Thread 线程 ID。
- `P`：线程使用的 RT-Thread 原生优先级。
- `CPU`：cyclictest 请求的绑定 CPU；`-1` 表示没有指定 `-a`。
- `I`：该线程的周期，单位为 us。
- `C`：实际记录的有效唤醒样本数。
- `Min` / `Act` / `Max`：最小、最后一次和最大唤醒延迟，单位为 us。
- `Avg`：有效样本延迟之和除以 `C` 后的整数微秒值，不包含 `Skipped`。
- `Skipped`：推进绝对期限时已经错过、没有作为样本记录的后续期限数量。

延迟定义为：

```text
worker 恢复执行后读取的时间 - 本次计划绝对期限
```

结果单位为整数微秒。早于期限的时间差按 0 记录；由于 24 MHz 计数器每个计数约为 41.7 ns，亚微秒部分会被截断。这个数值表示线程实际恢复并执行到时间戳读取位置的延迟，不是单独的定时器 IRQ 入口延迟，也不是空闲 CPU 的理论执行时间。

周期按照固定的绝对时间轴推进，不使用“本次唤醒时间 + 周期”重新起算。记录当前样本后，如果处理工作已经越过后续期限，就把这些期限累计到 `Skipped`，再跳到下一个未来期限；不会为了追赶而连续制造一串补采样。因此比较结果时应同时查看 `Max` 和 `Skipped`，不能只依据较低的平均值判断实时性。

在 `-D` 模式中，线程会在记录唤醒样本后检查自己的截止时间，因此最后一次样本可能使实际线程结束时间略晚于请求时长。`-l` 和 `-D` 同时使用时，`C` 达到 `-l` 或时钟达到该线程的截止时间，哪个先发生就结束该线程。

### 直方图输出

使用 `-h H` 后，命令会打印桶号 `0..H-1`，每个桶代表截断后的 1 us 延迟。延迟 `>= H` 的样本计入 `Histogram Overflows`，仍然参与 `Min`、`Avg` 和 `Max`。每个线程最多记录 H 个溢出样本的周期序号，超过部分以 `others` 汇总。

```text
# Histogram (one microsecond per bucket; columns are threads)
000000 000012
000001 000481
000002 003901
# Total: 000004394
# Min Latencies: 00000
# Avg Latencies: 00001
# Max Latencies: 00137
# Histogram Overflows: 00003
# Histogram Overflow at cycle number (zero based):
# Thread 0: 01234 02678 03902
```

对每个线程，`Total + Histogram Overflows = C`。直方图会产生大量串口输出，但输出发生在采样完成后；如果需要控制台对测量的影响，仍建议使用 `-q`，并避免其他线程在测试期间刷屏。

## 定时实现

### 时间戳与唤醒路径

当前实现使用 K3 RISC-V `rdtime` CSR 作为时间戳来源，默认时基为 24 MHz。24 MHz 只说明时间戳的计数频率，不代表线程一定能以 24 MHz 的精度被中断唤醒。

等待路径直接使用 RT-Thread `rt_hrtimer`：

1. 工作线程根据固定绝对期限计算剩余时间。
2. `sleep_until()` 读取当前 `rdtime`，将绝对期限转换为相对等待时间。
3. `rt_hrtimer_start()` 接收纳秒时长，启动单次定时器；线程以可中断方式等待 completion。
4. 每 CPU 的 RISC-V architectural timer 通过 `sbi_set_timer()` 设置下一事件，定时器回调调用 `rt_completion_done()` 唤醒线程。
5. 工作线程恢复后立即读取 `rdtime`，以此计算唤醒延迟；正常每周期不调用 `rt_hrtimer_stop()`。下一周期复用前，先通过受内核锁保护的状态查询确认上一回调已自然进入 `INACTIVE`，然后才重置 completion 并重新启动。若等待被中断，则保留原定时器及 completion，按同一期限继续等待；若线程因此退出，则由退出路径取消或同步该定时器。
6. 工作线程结束采样或遇到错误退出时，统一调用 `rt_hrtimer_stop()` 取消尚在队列中的定时器或同步仍在执行的回调；已经 `INACTIVE` 的单次定时器无需再 stop。确认 `INACTIVE` 后才报告线程完成并释放栈上的回调对象。

因此，**高精度时间源和高精度唤醒事件是两个独立条件**。只有 `rdtime` 频率正确，并不能证明事件设备已经正确接入。必须启用 `RT_USING_HRTIMER` 及其 `ARCH_TIMER_HRTIMER` 架构支持，并正确注册每 CPU 的事件设备；本组件不提供 tick 粒度的等待回退。

当前 K3 路径使用 24 MHz `CLOCK_TIMER_FREQ` 和每 CPU 的 RISC-V timer，不再通过 TIMERS2 counter0 的 APB clock-event 等待。内核 tick 由固定在 CPU 0 的周期性 hrtimer 产生。cyclictest 使用 pinned 单次定时器，目标 CPU 跟随 worker 的 affinity；`-t4 -a` 时四个 timer 分别固定到 CPU 0–3。不指定 affinity 时，timer 固定到 worker 初始化时所在 CPU，worker 后续仍可能迁移，因此这种情况下仍可能出现跨核唤醒。其他 BSP 或其他时基配置必须重新确认时间源、事件设备和换算关系。

### 绝对期限和计数换算

期限从每个工作线程启动后的时间点建立，之后按固定周期递增。时间戳转纳秒时使用商和余数计算，不把 `1e9 / 24e6` 截断成整数常数，因此不会因为每个计数损失小数纳秒而逐周期漂移。

正常的期限等待通过 hrtimer 完成。SMP 下下一周期复用前若发现上次回调仍为活动状态，会在保持中断可响应的情况下短轮询，等待自然进入 `INACTIVE`；计时超过 1 ms 则报错退出并走统一清理，不使用一 tick 睡眠掩盖收尾延迟。状态查询本身可能等待内核锁，因此该检查不是严格的墙钟超时保证。正常每周期不调用 stop。新接口直接接收纳秒，内核将非零时长向上取整为计数器计数，因此不足一个计数的请求也可以直接提交。

## 测量注意事项

引用测试数字前，应记录至少以下条件：线程数、周期和距离、样本数或时长、`-p`、`-a`、`RT_CPUS_NR`、`RT_TICK_PER_SECOND`、clock-event 类型、CPU 频率/调频策略、电源管理状态、IRQ/外设活动、后台负载、编译器版本和优化等级。

- **优先使用 `-q`。** 非 quiet 模式下，控制线程大约每秒打印一次中间统计；串口输出和相关中断可能增加共享 CPU 上的抖动。`-q` 关闭周期性输出，并无限期阻塞等待 worker 结束/错误通知，去掉采样期间控制线程每 10 ms 的轮询唤醒；启动横幅和最终报告仍保留。这项改动确定减少了周期性控制活动，但尚未证明它是当前长尾来源，也不保证 `Max` 降低。
- **区分时基与 CPU 频率。** `rdtime` 的 24 MHz 是计时器时基，不是 K3 应用核的运行频率，也不能用于推导 DMIPS 或 CPU 性能。
- **先做空载，再做负载。** 分开记录空闲、IRQ/驱动活动和明确后台负载下的结果。不要把不可控的串口刷屏当成可重复的计算负载。
- **注意自身开销。** 周期越短、线程越多，工作线程、hrtimer 队列和调度本身产生的活动越多。`-a` 只能控制位置，不能保证独占。
- **估算堆内存。** 每个工作线程的栈为 16 KiB。直方图模式下，每线程为桶数组和溢出序号数组各分配 H 个 64 位元素，直方图部分约为 `16 * H` 字节，还要加上线程参数和 RT-Thread 线程对象开销。参数合法不代表堆空间一定足够。
- **避免并行 timer probe。** 不要在同一批测试中让其他程序反复改写相同的 clock-event 设备，否则测量的不是单一调度路径。
- **不要只看 Avg。** `Max` 反映尾延迟，`Skipped` 反映周期轴上被错过的期限，两者都应与 `C` 一起记录。

## 与 Linux cyclictest 的差异

本组件保留了 Linux `cyclictest -n` 的核心测量含义：以绝对期限为基准，记录实际恢复时间减计划期限，并以微秒报告。但运行环境和选项并不等价：

- 命令运行在 RT-Thread 内核 msh 上，不是用户态进程；不需要 rootfs、用户 ELF、`clock_nanosleep()` 或 Linux 权限配置。
- `-n` 只是兼容标志，不会切换等待实现；RT-Thread 始终使用 `rt_hrtimer` + completion 路径。
- `-p` 是 RT-Thread 原生线程优先级，不是 Linux `SCHED_FIFO` 优先级。
- `-a` 使用本组件的单 CPU 编号或轮询规则，不支持 Linux 的 CPU 列表、范围和完整 affinity 语法。
- 不提供 Linux 的信号定时器、相对睡眠、NUMA、tracing、内存锁定和 PM QoS 选项。
- 不同内核、clock-event 接入方式、CPU 频率、电源策略和负载下的延迟数字不能直接作为性能排名。

## 启用与构建

Kconfig 默认关闭。进入目标 BSP 的配置菜单：

```text
RT-Thread Components → Utilities → Enable cyclictest latency measurement
```

启用后至少应满足：

```text
CONFIG_RT_USING_CYCLICTEST=y
CONFIG_RT_USING_HRTIMER=y
CONFIG_ARCH_TIMER_HRTIMER=y
CONFIG_RT_USING_CLOCK_TIME=y
CONFIG_RT_USING_SMP=y
```

该组件还依赖 RT-Thread 的堆、信号量、控制台以及 FINSH/MSH 命令和符号表支持。配置选项不可见时，应先检查依赖，不要直接向 `rtconfig.h` 手工添加宏。

在 BSP 目录中可使用：

```sh
scons --menuconfig
scons -j$(nproc)
```

如果是手工修改了 `.config`，必须先重新生成配置头文件，再构建：

```sh
scons --pyconfig-silent
scons -j$(nproc)
```

不要手工编辑 BSP 的 `rtconfig.h`。配置生成后，确认 `.config` 中有 `CONFIG_RT_USING_CYCLICTEST=y`，并确认生成的 `rtconfig.h` 中有 `#define RT_USING_CYCLICTEST`。启动固件后，先执行：

```text
cyclictest --help
```

再执行一个有明确上限的短测试，例如：

```text
cyclictest -n -i1000 -l5000 -q
```

## 文件说明与许可证

| 文件 | 作用 |
| --- | --- |
| `cyclictest.c` | msh 参数解析、工作线程、绝对期限等待、统计和直方图输出 |
| `Kconfig` | 配置项、依赖和帮助文本 |
| `SConscript` | 将组件加入 RT-Thread 构建系统 |
| `COPYING` | rt-tests 0.92 代码对应的 GNU GPL v2 许可证全文 |

本组件为 **GPL-2.0-only**，保留 rt-tests 原作者版权声明。启用并链接到固件后，会对该组合物引入 GPL-2.0 相关义务；这不是固件其他部分许可证的替代说明。分发固件前，应由项目维护者审查与其他链接代码的许可证兼容性，并按许可证要求提供对应源码和版权信息。
