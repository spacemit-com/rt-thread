# cpustress：RT-Thread CPU 压力测试

`cpustress` 在后台运行 CPU 计算负载，支持多 worker（最多 `RT_CPUS_NR` 个）、CPU 绑定、按百分比限制负载（默认 90%），并对每次计算结果做校验。计算方法改编自 stress-ng V0.18.12 的 `stress-cpu.c`，运行框架（命令、线程管理、负载控制）为 RT-Thread 原生实现，不使用 Linux 进程、信号或 fork。

想同时运行 CPU、内存压力并测量实时延迟，请直接按 [cyclictest 的分步操作流程](../../cyclictest/README.md#快速上手cpu--内存压力下测延迟)执行，包括空载对照、启动确认、测量和停止。

## 1. 来源与许可证

本组件包含改编自 stress-ng 的代码，**许可证为 GPL-2.0-or-later**，不是 Apache-2.0。

- 上游：<https://github.com/ColinIanKing/stress-ng>，tag `V0.18.12`（commit `d4eef982dc98fe915aa82303c0a24070d0a51b00`）
- 版权：Copyright (C) 2013-2021 Canonical, Ltd.；Copyright (C) 2022-2025 Colin Ian King
- 改编文件及其上游 sha256：

| 上游文件 | sha256 | 采用的内容 |
| --- | --- | --- |
| `stress-cpu.c` | `4ab54e0cc13a1a8cca7c9abdc83ba7c66b2e0014eb4e424aea594c1c750120e3` | bitops、double、float、gcd、int32、int64、matrixprod 方法及 `--cpu-load` 占空比思路 |
| `core-bitops.h` | `462280a93a1d7b05ca2b8f063eb372024ac529d87abeaa0af7d9ce8aa7414401` | bitreverse32、parity32、popcount32、nextpwr2 通用实现 |
| `core-mwc.c` | `60f01c4997e016b7a46d7265a1704015dfe03cc5a9fe10472e550e5ea034861b` | MWC 随机数生成器与默认种子 |

`COPYING` 为上游 V0.18.12 附带的 GPL v2 全文。各源文件保留上游版权和许可声明，改动说明见 `cpustress_methods.c` 文件头。`cpustress_methods.c` 与 ESOS 树中的同名文件逐字节相同。

链接本组件的固件须按 GPL 条款分发，包括提供对应源码并保留版权和许可声明。同目录的 `memstress` 中独立实现的部分仍为 Apache-2.0，与本组件许可证无关。

## 2. 方法与结果校验

| 方法 | 上游行为（每次调用） | 本组件校验 |
| --- | --- | --- |
| `int32` / `int64` | 默认种子重置 MWC，1000 轮整数运算 | 与上游最终值 `a`、`b` 精确比较，每次都校验 |
| `bitops` | 16384 次位反转、奇偶、popcount、next power of 2 求和 | 与上游 `0x8aac4aab` 精确比较 |
| `gcd` | 16384 次 GCD/LCM | gcd、lcm 两个校验和与上游值精确比较，任一不符即失败 |
| `float` / `double` | 1000 轮 sin/cos 混合运算，上游无校验 | 每次检查结果有限且在 ±64 内；每 16 次中 1 次使用默认种子输入，并与管理线程预先算出的参考值做数值精确相等比较（不区分正负零） |
| `matrixprod` | 128×128 `long double` 矩阵乘法后求和，上游无校验 | 每次检查和在 [0, 128³] 内；参考运算同上 |
| `all`（默认） | 依次轮换以上方法 | 各方法规则同上 |

浮点方法的非参考运算只做范围检查，结果在范围内的微小错误无法被发现；精确比较只发生在参考运算上。`verified` 计数只统计精确比较的次数。

## 3. 与上游 stress-ng 的差异

- 只包含上表 7 种可移植方法，运算序列、循环次数、种子和期望值与上游一致。
- 上游 MWC 是进程级全局状态；这里每个 worker 有独立状态，worker 0 使用上游默认种子，其余 worker 由编号派生固定种子。上游非校验模式的种子来自时间、pid 等，本组件运行可复现。
- 校验始终开启，不依赖 `--verify`。上游 gcd 只有在两个校验和**都**不符时才报错，这里任一不符即报错。
- `float_thresh()` 中的 `(long)` 转换改为 `int64_t`，避免 32 位平台上的未定义转换；在 LP64 上结果相同。
- `matrixprod` 的矩阵由管理线程按 worker 分配（上游为函数内 static），并拆分为可恢复的分步计算：一步填充、每步 8 行乘法、最后一行完成后按上游顺序求和。停止、负载和让出判断都发生在步与步之间。
- 上游的 `OPTIMIZE3`、`TARGET_CLONES` 编译属性、subnormal 控制、`stress_*_put()` 输出槽以及 `pr_fail()` 不移植，分别由组件局部 `-O2`、结果校验和与状态输出代替。
- `ops` 是方法调用次数，不是上游按 `bogo_op_rate` 归一化后的 bogo-ops，二者不能直接比较。
- 负载百分比按 RT-Thread tick 墙钟时间计量；上游优先使用进程 CPU 时间。

移植时做过一次性对照：将移植后的 float、double、matrixprod 与原样编译的上游宏在主机上逐位比较（4000 次 float/double、3 次 matrixprod，0 处不一致）。该对照不在仓库测试中；仓库中的主机测试检查整数方法的上游期望值，以及 matrixprod 分步计算与单次直接计算一致。

## 4. 配置与构建

依赖 `RT_USING_HEAP`、`RT_USING_FINSH`、`FINSH_USING_MSH`。在 menuconfig 的 Utilities → Native stress tests (stress-ng adapted) 中启用 **Enable CPU stress test**。

| 配置项 | 默认值 | 说明 |
| --- | --- | --- |
| `RT_USING_CPUSTRESS` | `n` | 组件总开关 |
| `CPUSTRESS_FLOAT` | `y` | 包含 float、double、matrixprod；需要 libm 的 sin/sinf/cos/cosf |
| `CPUSTRESS_YIELD_MS` | `100` | worker 连续运行这么久后至少休眠 1 tick，范围 10–10000 |
| `CPUSTRESS_RESERVE_KB` | `1024` | 启动检查中保留的空闲堆空间，单位 KiB |

worker 上限固定为 `RT_CPUS_NR`（单核构建为 1）。worker 栈为 8 KiB。`matrixprod` 及 `all` 每 worker 额外分配 3×128×128 个 `long double`，在 RV64 lp64d 上为 768 KiB（`long double` 为软件模拟的 IEEE quad）。

K3 的 `k3_defconfig` 已启用以下配置；工作目录现有 `.config` 不会自动同步，需要通过配置工具加载或合并这些选项：

```text
CONFIG_RT_USING_CPUSTRESS=y
CONFIG_CPUSTRESS_FLOAT=y
CONFIG_CPUSTRESS_YIELD_MS=100
CONFIG_CPUSTRESS_RESERVE_KB=1024
```

然后在 `bsp/spacemit` 中执行 `env -u PYTHONPATH scons --pyconfig-silent` 和 `env -u PYTHONPATH scons -j8`。父目录 `stress-ng/SConscript` 会加载本目录的 `SConscript`，本组件使用局部 `-O2 -Wall -Wextra`。

## 5. 命令参数

```text
cpustress start [--workers=N] [--bind | --cpu=C] [--method=NAME] [--load=P] [--seconds=S]
cpustress status
cpustress stop
cpustress help
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--workers` | `1` | worker 数，1 至 `RT_CPUS_NR` |
| `--bind` | 关闭 | worker i 绑定到 CPU i；单核构建中无效果 |
| `--cpu` | 不绑定 | 把单个 worker 绑定到从 0 开始的 CPU C；只能用于 `--workers=1`，不能与 `--bind` 同用 |
| `--method` | `all` | `all bitops double float gcd int64 int32 matrixprod`；Kconfig 关闭的方法会被拒绝 |
| `--load` | `90` | 每 worker 的负载百分比 0–100；`0` 只休眠不计算 |
| `--seconds` | `60` | 运行秒数，0–31536000；`0` 表示一直运行到 `stop` |

支持 `--key=value` 和 `--key value`，数字只接受十进制。`--workers`、`--cpu`、`--bind` 的含义和组合规则与 `memstress` 相同。这与 stress-ng 不同：stress-ng 的 `--cpu N` 表示 worker 数。不支持上游的 `--cpu-load-slice`、`--cpu-old-metrics`、`--cpu-ops` 以及其他方法。

K3 shell 限制为 `FINSH_CMD_SIZE=80`、`FINSH_ARG_MAX=10`。以下示例都满足该限制。

## 6. 使用示例

一次只能运行一组负载，下一次启动前需等待 `finished`。

```sh
cpustress start --workers=4 --bind --seconds=0  # 4 个 CPU 各 90%，轮换全部方法，直到 stop
cpustress start --workers=4 --bind --load=100   # 4 个 CPU 尽量满载（见第 7 节的周期让出）
cpustress start --cpu=2 --method=int64          # 单 worker 绑定 CPU 2，60 秒
cpustress start --method=gcd                    # 单 worker 不绑定，可被调度到任意 CPU
cpustress start --workers=4 --method=matrixprod --seconds=300
cpustress status
cpustress stop
```

`start` 立即返回 shell。`stop` 只提交请求，最终结果在管理线程收尾后打印。提示 `control busy, retry shortly` 时稍后重试即可。

## 7. 负载与调度行为

- 默认优先级：shell 20，管理线程 `cstctl` 21，worker `cst0`… 22。
- 每个 worker 先连续计算约 10 ms（至少 1 tick），每批计算之间检查停止请求。
- `--load=P`（0 < P < 100）时，每段忙碌时间 B 之后应休眠 B×(100−P)/P，休眠误差累计到后续周期，与上游 `stress_cpu()` 的偏差补偿思路相同。休眠拆成最长 10 ms 的片段，以便及时响应停止。
- 周期让出：无论 `--load` 取何值（包括 100），worker 连续运行 `CPUSTRESS_YIELD_MS`（默认 100 ms）后至少休眠 1 tick，让 idle 线程回收资源，低优先级任务也能运行。K3 为 1000 Hz tick，因此 `--load=100` 的上限约为 100/101 ≈ 99%。这是有意的设计，不是负载控制误差。
- 负载按墙钟 tick 计算。被更高优先级线程或中断抢占的时间也会计入忙碌时间，因此在系统繁忙时实际 CPU 使用率会低于设定值。
- `float`、`double`、`matrixprod` 启动时，管理线程先用默认种子计算一次参考值，此时不持有控制锁，`status`、`stop` 仍可用。参考计算复用 worker 0 的矩阵缓冲区，不额外分配内存。
- matrixprod 使用软件 quad 浮点，计算开销较大。运行拆成填充步骤和每步 8 行的乘法步骤，在步骤之间检查停止和让出条件；单个步骤可能超过 10 ms 的目标计算批次。停止响应还受调度、中断和清理时间影响，**尚未在实板测量耗时，也没有墙钟停止延迟上界保证**。

## 8. 状态与结果解释

| 字段 | 含义 |
| --- | --- |
| `running` / `stopping` / `finished` / `failed` | 运行状态；`failed` 表示启动、分配、绑定或参考值计算失败 |
| `cpu` | 绑定的 CPU（来自 `--bind` 或 `--cpu`）；`-1` 表示未绑定，不是当前执行的 CPU |
| `ops`、`ops/s` | 完成的方法调用次数，以及按墙钟时间计算的平均速率 |
| `verified` | 与精确期望值比较过的次数（整数方法每次，浮点方法仅参考运算） |
| `errors` | 失败的调用次数 |
| `busy` | 忙碌 tick 占（忙碌 + 休眠）tick 的百分比，用于确认 `--load` |
| `checksum` | 所有结果的滚动折叠值，用于使计算结果可观察 |
| 方法计数行 | `--method=all` 时各方法的调用次数 |
| `first error` | 首个错误的方法、类型（`mismatch` 或 `out-of-range`）、期望值与实际值。浮点值以 IEEE double 位模式显示；`out-of-range` 的期望值为 0 |

`result=FAIL` 表示控制失败或记录到任何错误。`result=COMPLETE` 表示本次运行未记录错误，但不保证所有方法都被执行到。

## 9. 验证

主机测试：

- [cpustress_host_test.c](../../../../examples/test/cpustress_host_test.c)
- [cpustress_host_shim.h](../../../../examples/test/cpustress_host_shim.h)

测试直接包含组件源码，用 pthread 模拟 RT-Thread 接口，覆盖：上游期望值；matrixprod 分步计算与单次直接计算逐位一致；整数、NaN、超范围和参考值不符的故障注入；参数边界和 Kconfig 方法开关；`--workers`/`--cpu`/`--bind` 的组合规则与实际绑定调用次数；start/status/stop、重复启动、控制锁忙、8 次重启、定时结束、参考值计算期间停止；`--workers=4 --bind` 下全部方法覆盖；`--load` 为 0/10/25/50/默认 90/100 时的 tick 占空比与进程 CPU 时间；每一次分配、线程创建、启动和绑定失败后的清理与重启；每行输出不超过 K3 的 256 字节 `RT_CONSOLEBUF_SIZE`。

| 配置 | 编译器 / 检查工具 | 结果 |
| --- | --- | --- |
| SMP（4 CPU），全部方法 | gcc ASan + UBSan（含 float-cast-overflow）+ 泄漏检测 | 762 项通过 |
| SMP，全部方法 | gcc -O2 UBSan；gcc -O0；clang ASan + UBSan | 各 762 项通过 |
| SMP，全部方法 | gcc ThreadSanitizer；clang ThreadSanitizer | 各 762 项通过，未报告数据竞争 |
| 单核，全部方法 | gcc ASan + UBSan；gcc ThreadSanitizer | 各 553 项通过 |
| SMP，关闭浮点方法 | gcc ASan + UBSan | 599 项通过 |
| 单核，关闭浮点方法 | gcc -O2 | 444 项通过 |

从 `rt-thread` 根目录运行：

```sh
shim=$(mktemp -d)
touch "$shim/rtthread.h" "$shim/rthw.h" "$shim/rtatomic.h" "$shim/finsh.h"
cc -std=c11 -D_POSIX_C_SOURCE=200809L -Wall -Wextra -Werror -pthread \
   -fsanitize=address,undefined -fno-omit-frame-pointer \
   -I"$shim" examples/test/cpustress_host_test.c -lm -o "$shim/test"
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 "$shim/test"
```

增加 `-DHOST_UNIPROCESSOR` 或 `-DHOST_NO_FLOAT` 可测试对应配置；测数据竞争时改用 `-fsanitize=thread`。设置环境变量 `HOST_VERBOSE=1` 可打印命令输出。负载测试依赖主机计时，主机严重过载时可能不稳定。

目标构建：在 BSP 的临时副本中启用上述配置，K3 固件完整构建和链接通过，`cpustress` 命令进入固件；本组件源文件没有新增编译告警（`rtatomic.h`、`finsh.h` 的既有告警除外）。主机模拟不覆盖目标 CPU 亲和性、优先级调度、中断、RVV/FPU 上下文切换和 idle 回收；**尚未在 K3 实板上运行**，也未做长时间稳定性验证。

## 10. 文件说明

| 文件 | 用途 | 许可证 |
| --- | --- | --- |
| `Kconfig` | 组件开关与配置项 | GPL-2.0-or-later |
| `SConscript` | 构建接入与局部编译参数 | GPL-2.0-or-later |
| `cpustress.h` | 方法、内核状态、选项与统计结构 | GPL-2.0-or-later |
| `cpustress_methods.c` | 改编自 stress-ng 的 7 种方法、MWC 与位运算辅助函数 | GPL-2.0-or-later |
| `cpustress.c` | 命令解析、后台生命周期、负载控制、校验汇总与输出 | GPL-2.0-or-later |
| `COPYING` | stress-ng V0.18.12 附带的 GNU GPL v2 全文 | — |
