# memstress：RT-Thread 内存压力测试

`memstress` 提供后台内存读写、数据模式校验及堆分配/释放压力测试，支持单线程、多线程和 CPU 绑定。当前 K3 BSP 配置支持最多 4 个 worker。

`bandwidth`、`pattern`、`heap` 三类测试参考 stress-ng 常见内存负载的思路，使用 RT-Thread 原生接口独立实现，不含上游源码，算法细节和统计口径与 stress-ng 不兼容。其中 `pattern` 的 `checkerboard`、`walk-0d`、`walk-1d`、`move-inv` 只是与上游同名，算法不同。

可选的 `--test=upstream`（Kconfig `MEMSTRESS_UPSTREAM`，Kconfig 默认关闭，当前目标 defconfig 已启用）提供改编自 stress-ng V0.18.12 `stress-vm.c` 的 8 种 vm 方法，见 1.1 节。这部分位于 `memstress_upstream.c`，许可证为 GPL-2.0-or-later；其余文件为 Apache-2.0，以各文件 SPDX 标记为准。本组件仍不是完整的 stress-ng 移植。

想同时运行 CPU、内存压力并测量实时延迟，请直接按 [cyclictest 的分步操作流程](../../cyclictest/README.md#快速上手cpu--内存压力下测延迟)执行，包括空载对照、启动确认、测量和停止。

## 1. 功能范围

| 测试类型 | 方法 | 行为 |
| --- | --- | --- |
| `bandwidth` | `read` | 连续读取并累积 checksum |
| `bandwidth` | `write` | 连续写入，每轮改变写入值 |
| `bandwidth` | `rw` | 对每个 64 位字先读后写，默认方法 |
| `bandwidth` | `copy` | 在独立源、目标区域间调用 `rt_memcpy` |
| `bandwidth` | `memset` | 调用 `rt_memset` 连续填充 |
| `pattern` | `zero`、`one` | 全零、全一填充后校验 |
| `pattern` | `checkerboard` | 交替使用 `0x55...` 和 `0xaa...` 填充后校验 |
| `pattern` | `walk-0d`、`walk-1d` | 64 位数据字的 walking-zero / walking-one，每种 64 个阶段 |
| `pattern` | `random` | 使用可复现的伪随机数据填充后校验 |
| `pattern` | `move-inv` | 随机填充，校验并取反，再校验反码 |
| `pattern` | `all` | 依次执行全部模式，模式测试的默认方法 |
| `heap` | 不接受 `--method` | 随机分配、填充、校验和释放，统计分配失败与存活字节数 |

模式测试先填满整个 worker 缓冲区，再进行整区校验。带宽测试用于制造负载，其 checksum 不代表完整的数据正确性校验；需要检测数据损坏时使用 `pattern` 或 `heap`。

当前不包含共享缓冲区一致性测试、显式 cache flush/invalidate、页分配器压力、Rowhammer，以及 Linux 的 swap、OOM、NUMA、KSM、THP、fork/COW 等功能。

### 1.1 stress-ng V0.18.12 vm 方法（`--test=upstream`）

来源为 stress-ng 标签 V0.18.12 的 `stress-vm.c`（sha256 `9da25676ef407280f1bc020c51ce0328144ae336ca2970678fdf500f62cfce3a`）。数据模式、读写顺序、期望值、错误计数单位和 bogo 计数增量与上游一致。

| 方法 | 上游函数 | 行为 | 错误单位 |
| --- | --- | --- | --- |
| `checkerboard` | `stress_vm_checkerboard` | 每 8 个 64 位字写两轮交替模式，相邻字两两交换，再整区校验 | 64 位字 |
| `gray` | `stress_vm_gray` | 按字节写格雷码，起始值每轮加 1，再整区校验 | 字节 |
| `incdec` | `stress_vm_incdec` | 清零，逐字节加 val、再减 val（val 每轮加 1），校验全零 | 字节 |
| `read64` | `stress_vm_read64` | 每 256 字节块 32 次 64 位读，带预取；上游不校验 | 无 |
| `walk-0d` | `stress_vm_walking_zero_data` | 每字节依次写入 8 个 walking-zero 值并立即读回 | 字节 |
| `walk-1d` | `stress_vm_walking_one_data` | 每字节依次写入 8 个 walking-one 值并立即读回 | 字节 |
| `write64` | `stress_vm_write64` | 每 256 字节块 32 次 64 位写，值每轮加 1；上游不校验 | 无 |
| `zero-one` | `stress_vm_zero_one` | 全 0 后按位计数校验，再全 1 后按位计数校验 | 位 |
| `all` | `stress_vm_all` | 按上游表顺序依次调用以上 8 种方法，默认方法 | — |

与上游的差异（详见 `memstress_upstream.c` 文件头）：

- 每轮按 64 KiB 分块处理。块间发布统计、周期休眠一个 tick 并检查停止请求，上游则每 4–64 字节检查一次。上游不可中断的 `incdec`、`zero-one` memset 也在块间停止。在上游会 `return 0` 的位置停止时，本轮同样放弃且不提交 bogo 计数，但已发现的错误保留，不丢弃。
- 上游函数内 static 状态（gray/incdec/write64 的 val、`all` 的下标）改为每 worker 独立，对应上游每个 stressor 进程各自一份。`all` 只循环本组件携带的 8 种方法，上游循环全部方法。
- 用 volatile 读写按上游顺序访问内存，代替普通访问加 `stress_asm_mb()`，防止编译器折叠回读校验。`read64`/`write64` 的 32 字展开改为循环。
- 缓冲区每次运行从 RT-Thread 堆分配一次，worker 大小向下对齐到 4096 字节（对应上游页对齐），先清零一次以模拟新匿名映射，之后复用，相当于上游 `--vm-keep`。不包含 mmap、保护页、madvise、mincore、NUMA、OOM、`--vm-hang`、`--vm-ops`、aggressive cache flush 和 `INJECT_BIT_ERRORS`。
- 始终校验，与上游一样只要有错误即判为失败，不依赖 `--verify`。额外记录第一次错误的偏移、期望值和实际值。
- `vm bogo-ops` 按上游退出时的做法输出为内部计数器右移 12 位（`VM_BOGO_SHIFT`）。

## 2. 配置与构建

组件依赖 `RT_USING_HEAP`、`RT_USING_FINSH` 和 `FINSH_USING_MSH`。在 menuconfig 的 Utilities → Native stress tests (stress-ng adapted) 菜单中启用 **Enable native memory stress tests**。源码已整理到 `components/utilities/stress-ng/memstress`，命令名称和配置项保持不变；父目录名称不表示包含完整上游 stress-ng。

| 配置项 | 默认值 | 说明 |
| --- | --- | --- |
| `RT_USING_MEMSTRESS` | `n` | 组件总开关；当前 K3 配置已启用 |
| `MEMSTRESS_MAX_WORKERS` | `4` | 最大 worker 数，配置范围 1–16；运行时还受 CPU 数限制 |
| `MEMSTRESS_RESERVE_KB` | `4096` | 启动检查中保留的空闲堆空间，单位 KiB |
| `MEMSTRESS_PATTERN` | `y` | 包含数据模式校验 |
| `MEMSTRESS_HEAP` | `y` | 包含堆压力测试 |
| `MEMSTRESS_UPSTREAM` | `n` | 包含 `--test=upstream`，即改编自 stress-ng V0.18.12 的 vm 方法，GPL-2.0-or-later |

K3 对应配置：

```text
CONFIG_RT_USING_MEMSTRESS=y
CONFIG_MEMSTRESS_MAX_WORKERS=4
CONFIG_MEMSTRESS_RESERVE_KB=4096
CONFIG_MEMSTRESS_PATTERN=y
CONFIG_MEMSTRESS_HEAP=y
CONFIG_MEMSTRESS_UPSTREAM=y
```

K3 持久 defconfig 已启用 `MEMSTRESS_UPSTREAM`；已有本地 `.config` 需要同步该选项并重新生成 `rtconfig.h`。未启用时 SCons 不编译 `memstress_upstream.c`，不包含这一 GPL 源文件；其他组件（如 cpustress）的许可需单独考虑。

### 2.1 许可证

`memstress_upstream.c` 保留上游版权和 GPL-2.0-or-later 许可声明、来源文件哈希和改动说明。`COPYING` 为上游 V0.18.12 附带的 GNU GPL v2 全文。其余文件为独立实现，采用 Apache-2.0。

启用 `MEMSTRESS_UPSTREAM` 并链接进固件后，该固件组合物需要承担 GPL 义务，例如分发时提供对应源码。Apache-2.0 代码通常被认为与 GPLv3 兼容、与 GPLv2 不兼容；上游允许“GPL v2 或更高版本”，组合分发一般按 GPLv3 处理。是否启用以及分发条款应由项目维护者确认，这里不构成法律意见。

从 `rt-thread` 根目录构建：

```sh
cd bsp/spacemit
env -u PYTHONPATH scons --pyconfig-silent
env -u PYTHONPATH scons -j8
```

修改 `.config` 后应重新生成 `rtconfig.h`，不要手工编辑生成的头文件。Utilities 构建脚本会发现父目录 `stress-ng/SConscript`，再由它加载本目录的 `SConscript`。本组件使用局部 `-O2` 优化，不改变其他组件的优化等级。

上述命令生成 BSP 目录内的 `rtthread.elf` 和 `rtthread.bin`；FIT 打包、部署和烧录需按项目的镜像流程另行执行。

## 3. 命令参数

```text
memstress start [options]
memstress status
memstress stop
memstress help
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--test` | `bandwidth` | `bandwidth`、`pattern`、`heap` 或 `upstream`，后三项受配置开关控制 |
| `--method` | 带宽为 `rw`；模式和 upstream 为 `all` | 取值见功能表和 1.1 节，只在所选测试的方法中查找；`heap` 不接受此参数 |
| `--bytes` | `8M` | 所有 worker 合计的缓冲区或存活堆分配预算 |
| `--workers` | `1` | 1 至配置上限，且不能超过 CPU 数；单核构建只能为 1 |
| `--seconds` | `60` | 运行秒数，范围 0–31536000；0 表示持续运行直到停止 |
| `--cpu` | 不绑定 | 指定从 0 开始的 CPU 编号，仅允许单 worker，不能与 `--bind` 同用 |
| `--bind` | 关闭 | 将 worker 0、1、2……分别绑定到 CPU 0、1、2…… |
| `--seed` | `1` | 伪随机种子，范围 1–4294967295；各 worker 会派生各自的随机状态 |

支持 `--key=value` 和 `--key value` 两种写法。数字使用十进制；只有 `--bytes` 支持 `K/k`、`M/m` 后缀，分别表示 1024 和 1048576 字节，不支持 `G`、`KB`、负数或十六进制。

当前 K3 shell 配置为 `FINSH_CMD_SIZE=80`、`FINSH_ARG_MAX=10`。建议使用 `--key=value` 并省略默认参数，整条命令保持在 80 字符以内。以下示例均符合这两个限制。

## 4. 使用示例

以下各启动示例是独立测试。一次只能运行一组负载，运行下一项前应等待当前测试结束。

### 单核读写

绑定 CPU 0，使用 8 MiB，运行 60 秒：

```sh
memstress start --cpu=0 --bytes=8M --seconds=60
```

不指定 `--cpu` 或 `--bind` 时，单 worker 仍只有一个工作线程，但可以由调度器迁移到不同 CPU，不保证固定在某个核上。

### 四核持续读写

四个 worker 分别绑定 CPU 0–3，合计 16 MiB，持续运行：

```sh
memstress start --bytes=16M --workers=4 --bind --seconds=0
```

启动后立即返回 shell，不需要添加 `&`。运行期间可执行其他命令：

```sh
memstress status
memstress stop
```

`stop` 只提交停止请求。等待最终 `finished` 输出后再启动下一项；若提示 `control busy, retry shortly`，稍后重试即可。

### 四核复制压力

合计 16 MiB，包括全部源、目标区域，默认运行 60 秒：

```sh
memstress start --method=copy --bytes=16M --workers=4 --bind
```

### 数据模式校验

四核依次执行全部模式，默认运行 60 秒：

```sh
memstress start --test=pattern --bytes=16M --workers=4 --bind
```

单 worker 执行随机数据校验，默认使用 8 MiB、运行 60 秒：

```sh
memstress start --test=pattern --method=random --cpu=0
```

定时停止可能中断当前阶段；运行 60 秒不保证完成全部模式，尤其是两种各有 64 阶段的 walking 测试。要持续执行可增加时长或指定 `--seconds=0`，并结合 `passes`、`verified` 判断实际执行量。

### stress-ng vm 方法

需启用 `MEMSTRESS_UPSTREAM`。四核依次执行 8 种上游方法，持续运行：

```sh
memstress start --test=upstream --bytes=16M --workers=4 --bind --seconds=0
```

单 worker 只运行 gray 方法，默认 60 秒：

```sh
memstress start --test=upstream --method=gray --cpu=0
```

`--test=upstream --method=checkerboard` 运行上游算法；`--test=pattern --method=checkerboard` 仍是独立实现的模式测试，两者结果不能互相替代。

### 堆分配/释放压力

四核运行，合计存活分配预算上限 8 MiB，默认运行 60 秒：

```sh
memstress start --test=heap --bytes=8M --workers=4 --bind
```

每个 worker 使用 32 个槽位，单次随机请求最大 64 KiB；因此每 worker 的存活分配理论上限约为 2 MiB，实际通常更小。`--bytes` 是上限，不是必须填满的目标。此模式主要施加分配器与数据校验压力；需要持续访问大缓冲区时使用带宽或模式测试。

## 5. 内存与调度行为

- `--bytes` 是所有 worker 合计预算，按 worker 均分后向下对齐到 64 字节；每 worker 的原始预算至少为 4096 字节。`upstream` 测试使用的缓冲区再向下对齐到 4096 字节。
- 多核使用独立缓冲区。`copy` 在每个 worker 的预算内划分源和目标区域，两者均计入预算。
- 启动时检查空闲堆是否足以容纳预算、配置的保留空间以及估算的管理线程和 worker 开销。默认保留 4 MiB，但这只是准入检查，不能阻止其他任务随后分配内存，也不是对分配器元数据开销的精确预测。
- 测试从 RT-Thread 堆申请内存，不直接扫描物理地址，不将 Linux/RT-Thread 共享窗口作为测试区，也不覆盖独立页分配池。
- K3 默认 shell 优先级为 20，管理线程为 21，worker 为 22。worker 定期休眠一个 tick，为其他任务和 idle 回收线程资源留出运行机会。因此负载并非无间断占满 CPU。
- 访问循环按最多 64 KiB 分块检查停止请求；实际停止延迟还受调度和分配器操作影响。堆测试停止时直接释放剩余块，不继续对这些块执行校验。
- 管理线程等待 worker 停止访问后释放缓冲区。RT-Thread 动态线程及线程栈由 idle 后续回收，刚结束时堆用量不一定立即恢复到运行前的数值。

## 6. 状态与结果解释

`status` 输出当前运行快照；结束后仍可查询最后一次结果。主要字段如下：

| 字段 | 含义 |
| --- | --- |
| `running` / `stopping` / `finished` / `failed` | 运行中、停止处理中、已结束或启动/运行控制失败；数据错误另看 `errors` 和 `result` |
| `budget` | 请求的合计预算；实际分配受对齐和测试类型影响 |
| `elapsed` | 基于 RT-Thread tick 的墙钟时间，包含工作区内容初始化、调度和主动休眠 |
| `cpu` | 配置的绑定 CPU；`-1` 表示未绑定，不是当前执行 CPU |
| `passes` | 带宽模式完整扫过一次缓冲区的次数，或模式校验完成一个阶段的次数；`upstream` 为完整完成的方法调用次数。都不是 `all` 完整套数，堆模式不使用此计数 |
| `ops` | 带宽/模式/upstream 测试的处理块数（upstream 每个阶段的每个 64 KiB 块计一次），或堆测试循环次数；不能直接跨类型比较 |
| `verified` | 实际已比较的字节数；`walk-0d`/`walk-1d` 每字节比较 8 次，计 8 字节；`read64`/`write64` 为 0 |
| `errors` | 数据不匹配次数；`upstream` 按 1.1 节的上游单位（字、字节或位）计数 |
| `vm bogo-ops` | 仅 `upstream`：stress-ng V0.18.12 vm 计数器右移 12 位，各方法增量与上游相同 |
| `read` / `write` | 从开始运行到当前的逻辑流量平均速率，单位 MiB/s |
| `alloc` / `free` / `failures` | 堆分配成功、释放及分配失败次数 |
| `live` / `peak` | 每 worker 当前及峰值存活请求字节数，不包括分配器元数据 |
| `first mismatch` | 第一次错误的偏移、期望值和实际值；堆模式偏移相对于发生错误的分配块 |
| `checksum` | 用于使带宽访问结果可观察的累积/采样值；堆模式记录最后处理的槽位编号 |

流量按逻辑访问字节数统计：例如复制 N 字节计为读取 N 字节、写入 N 字节。它不测量 cache miss、DDR 控制器事务或实际 DDR 总线吞吐。带宽测试准备阶段的填充不计入流量，但其时间计入墙钟平均值。

`result=FAIL` 表示启动/控制失败或检测到数据不匹配。`result=COMPLETE` 表示本次运行结束且未记录上述错误，不保证所有模式都执行完，也不代表全部物理内存通过检测。堆分配失败单独统计，即使出现此类失败也可能显示 `COMPLETE (allocation failures recorded)`。

## 7. 验证与复现

当前版本已完成 K3 交叉编译与链接，确认 shell 命令进入固件。主机测试位于：

- [memstress_host_test.c](../../../../examples/test/memstress_host_test.c)
- [memstress_host_shim.h](../../../../examples/test/memstress_host_shim.h)

主机测试直接包含组件源码，通过 pthread 和模拟 RT-Thread 接口验证参数边界、数据内容、损坏检测、启动失败清理、重复启动、停止与重启。

`upstream` 方法另有以下测试：按上游算法手工推导的整区期望数据和读、写、校验、bogo 计数，包括不足 64 KiB 的末块；填充与校验之间翻转两个字节；通过测试用 load 钩子模拟固定为 0/1 的位，检查各方法的错误单位和第一次错误记录；用 store 钩子检查一轮内的写入顺序；在每个可能的块边界停止，检查 bogo 提交位置和每 worker 状态；`all` 的方法顺序；首次清零及清零阶段停止；生命周期测试中的后台 upstream 运行。修改上游常量、写入顺序、校验、计数和停止逻辑的 20 种变异均被测试检出。

已完成的测试包括：

| 配置 | 检查工具 | 结果 |
| --- | --- | --- |
| SMP，全功能（含 upstream） | ASan + UBSan + 泄漏检测 | 43,682 项通过 |
| 单核，全功能（含 upstream） | ASan + UBSan + 泄漏检测 | 43,493 项通过 |
| SMP，不含 upstream（`-DHOST_NO_UPSTREAM`） | ASan + UBSan + 泄漏检测 | 42,997 项通过 |
| SMP，仅带宽 | 严格 `-Werror`、ASan + UBSan + 泄漏检测 | 41,608 项通过 |
| SMP，全功能（含 upstream） | ThreadSanitizer | 43,682 项通过，未报告数据竞争 |

另在不修改 BSP 配置的前提下，用 BSP 工具链和编译选项、临时加入 `MEMSTRESS_UPSTREAM` 的 `rtconfig.h` 副本，以 `-O0`/`-O2 -Wall -Wextra` 单独编译了三个源文件；组件文件本身无告警。`memstress_upstream.o` 引用 libgcc 的 `__popcountdi2`（GCC 对按位计数循环的优化）。随后已在隔离源码副本中启用 `MEMSTRESS_UPSTREAM` 和 cpustress 完成完整固件链接，并确认 `__fsym_memstress`、`__fsym_cpustress`、`ms_upstream` 进入 ELF。

测试结束时没有跟踪到未释放分配或残留主机线程对象。以下命令从 `rt-thread` 根目录运行，需要支持对应 sanitizer 的主机 C 编译器：

```sh
shim=$(mktemp -d)
touch "$shim/rtthread.h" "$shim/rthw.h" "$shim/rtatomic.h" "$shim/finsh.h"
cc -std=c11 -D_POSIX_C_SOURCE=200809L -Wall -Wextra -Werror \
   -pthread -fsanitize=address,undefined -fno-omit-frame-pointer \
   -I"$shim" examples/test/memstress_host_test.c -o "$shim/test"
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 \
UBSAN_OPTIONS=halt_on_error=1 "$shim/test"
```

编译时增加 `-DHOST_UNIPROCESSOR` 可测试单核配置，增加 `-DHOST_BANDWIDTH_ONLY` 可测试仅带宽配置，增加 `-DHOST_NO_UPSTREAM` 可测试不含 upstream 的配置。测试数据竞争时，将 `-fsanitize=address,undefined` 替换为 `-fsanitize=thread`，并使用 `TSAN_OPTIONS=halt_on_error=1` 运行；不要将 ThreadSanitizer 与 AddressSanitizer 合用。

主机模拟不覆盖目标 CPU 亲和性、优先级调度、中断行为、目标 SLAB 分配器或 idle 线程回收。当前尚未完成 K3 实板运行和长时间稳定性验证，也未因本组件重新打包 FIT 镜像。目标构建通过，但仍存在 RT-Thread 原子头文件、FinSH 导出宏和设备树相关告警。

## 8. 文件说明

| 文件 | 用途 |
| --- | --- |
| `Kconfig` | 组件、worker 数、内存保留和可选负载配置（Apache-2.0） |
| `SConscript` | 构建接入及局部编译参数，按配置加入 upstream 源文件（Apache-2.0） |
| `memstress.h` | 选项、worker 状态和统计结构（Apache-2.0） |
| `memstress.c` | 命令解析、后台生命周期、资源管理与结果输出（Apache-2.0） |
| `memstress_workloads.c` | 带宽、模式校验和堆压力负载，独立实现（Apache-2.0） |
| `memstress_upstream.c` | 改编自 stress-ng V0.18.12 的 8 种 vm 方法，与 ESOS 副本逐字节相同（GPL-2.0-or-later） |
| `COPYING` | stress-ng V0.18.12 附带的 GNU GPL v2 全文 |
