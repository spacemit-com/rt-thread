# K3 RT-Thread 性能测试说明

性能测试套件位于 `bsp/spacemit/ports/rt-perf-test/`，通过 RT-Thread MSH 命令启动。测试覆盖实时延迟、调度压力、RPMsg、内存访问和算法计算。

## 测试命令

| 命令 | 测试内容 |
|---|---|
| `rtlat_perf` | wakeup、优先级抢占、semaphore、mutex、mailbox、message queue、IRQ 和 timer 延迟 |
| `sched_perf` | 调度压力、周期抖动、IPC 唤醒和超时统计 |
| `mem_perf` | 顺序读、随机读、`memcpy`、`memset` 和 D-cache 操作 |
| `rpmsg_perf` | Linux 与 RT-Thread 之间的 RPMsg request/echo 往返和吞吐 |
| `rpmsg_send_test` | Linux 发送 DATA、RT-Thread 返回 ACK 的往返测试 |
| `ekf_perf` | EKF/Kalman 浮点计算 |
| `foc_perf` | FOC 控制计算 |
| `signal_perf` | FIR/IIR 和 FFT |
| `ahrs_perf` | 四元数 AHRS |
| `mpc_perf` | 四轮 MPC |
| `model_perf` | 模型推理仿真 |
| `lmb_ctx` | 线程上下文切换 |
| `lmb_ctx_pipe` | pipe 路径上下文切换 |
| `lmb_pipe` | pipe 往返 |
| `lmb_bw_pipe` | pipe 吞吐 |
| `tinymembench` | 内存延迟和带宽 |
| `lmb_lat_mem_rd` | pointer chase 延迟 |
| `lmb_bw_mem` | 内存带宽 |
| `lmb_stream` | STREAM 内存操作 |

## 实时延迟测试

### `rtlat_perf`

```text
rtlat_perf
rtlat_perf -l 3000
rtlat_perf -t 4 -l 500
rtlat_perf -t 4 -a 0,1 -l 200 -p 5
rtlat_perf -i 100 -l 200
```

| 参数 | 含义 |
|---|---|
| `-t <threads>` | wakeup 测试线程数 |
| `-i <period_us>` | wakeup 周期，单位 µs |
| `-l <samples>` | 每个线程的样本数 |
| `-a <cpu_list>` | 线程绑定的 CPU 列表 |
| `-p <priority>` | 测试线程优先级 |

`rtlat_perf` 默认执行 wakeup、优先级抢占、IPC、IRQ 和 timer 子项，测试完成后自动退出。wakeup 测试使用 `rdtime` 计时，并通过 `rt_clock_hrtimer_ndelay()` 进行亚 tick 睡眠。

### `sched_perf`

```text
sched_perf
```

测试持续 10 s，输出周期抖动、周期长度、控制线程计算时间、IPC 唤醒延迟和超时计数。

## RPMsg 测试

RT-Thread 侧先启动服务：

```text
rpmsg_perf 0
```

Linux 侧运行 `bsp/spacemit/ports/rt-perf-test/07_rpmsg/k3_rpmsg_perf.c` 对应的测试程序。测试服务名为 `rpmsg:perf_test`，RT-Thread 地址为 `1002`，Linux 地址为 `1003`。单个 frame 最大长度为 496 bytes，最大 payload 为 476 bytes。

Linux 侧常用参数：

```text
k3_rpmsg_perf -c /dev/rpmsg_ctrl1 -n 10000 -s 128
k3_rpmsg_perf -c /dev/rpmsg_ctrl1 -n 50000 -s 256 -r 5000 -t 5000
```

| 参数 | 含义 |
|---|---|
| `-c <device>` | RPMsg control 设备 |
| `-d <device>` | RPMsg data 设备；默认自动查找新建的 `/dev/rpmsgX` |
| `-n <count>` | 发送包数量 |
| `-s <bytes>` | payload 大小，范围 `0..476` |
| `-r <count>` | 进度输出间隔 |
| `-t <ms>` | 单包等待回包的超时时间 |
| `-w <us>` | 慢包阈值，设置为 `0` 关闭 |

`/dev/rpmsg_ctrlN` 的编号由 remoteproc 加载顺序决定。运行前应确认 control 设备属于 RT-Thread 对应的 remoteproc，并使用程序自动发现的数据设备。

## 当前 RTT 数据

以下数据来自 K3 AMP 配置下的 RTT 侧测试。延迟单位为 µs，带宽单位为 MB/s，RPMsg 为单包 request/echo 往返时间。

| 测试项 | 命令 | 结果 | 统计口径 |
|---|---|---|---|
| wakeup latency，1 线程 | `rtlat_perf -l 3000` | min 20 / avg 21 / p50 21 / p90 21 / p99 22 / max 28，missed 0 | 3000 样本，period 1000 µs |
| wakeup latency，4 线程 | `rtlat_perf -t 4` | p99 21–31 / max 24–43，missed 0 | 每核 1000 样本 |
| 优先级抢占 | `rtlat_perf` | min 2 / avg 3 / max 6 | µs |
| semaphore | `rtlat_perf` | min 2 / avg 3 / max 6 | µs |
| mutex | `rtlat_perf` | min 3 / avg 3 / max 7 | µs |
| mailbox | `rtlat_perf` | min 3 / avg 3 / max 7 | µs |
| message queue | `rtlat_perf` | min 4 / avg 4 / max 8 | µs |
| IRQ wakeup | `rtlat_perf` | min 6 / avg 6 / max 15 | 不含中断入口和向量分发 |
| timer accuracy | `rtlat_perf` | min 4 / avg 4 / max 12 | µs |
| hrtimer 到期至回调 | `rtlat_perf` | min 14 / avg 15 / max 16 | period 500/1000/2000 µs，最终复测 |
| RPMsg 往返，4 B | `rpmsg_perf` | p50 56.96 / 44.62，p99 61.33 / 48.75 | non-cacheable / cacheable，各 10000 包 |
| RPMsg 往返，128 B | `rpmsg_perf` | p50 63.08 / 46.67，p99 67.42 / 49.83 | non-cacheable / cacheable，各 10000 包 |
| RPMsg 往返，476 B | `rpmsg_perf` | p50 81.54 / 47.04，p99 85.83 / 50.58 | non-cacheable / cacheable，各 10000 包 |
| `memcpy` | `mem_perf` | 1.94 GB/s | — |
| `memset` | `mem_perf` | 2.05 GB/s | — |
| `tinymembench` memcpy / memset | `tinymembench` | 9191.8 / 15133.6 | 4 MiB 缓冲 |
| `tinymembench` 单读，4 MiB / 8 MiB | `tinymembench` | 12.2 / 92.2 | ns |
| `lmb_bw_mem` bcopy，64 KiB / 4 MiB / 8 MiB | `lmb_bw_mem` | 11155.1 / 9256.4 / 6010.6 | MB/s |

## RTT 与 Linux 同测试程序对比

以下数据来自 `tinymembench`，两侧使用相同测试程序。Linux 延迟数据取 `NOHUGEPAGE` 结果。延迟单位为 ns，带宽单位为 MB/s。

| 类别 | 测试项 | 工作集 | RTT | Linux | Linux / RTT |
|---|---|---:|---:|---:|---:|
| 延迟 | 单读 | 4 MiB | 12.2 | 14.1 | 1.16x |
| 延迟 | 单读 | 8 MiB | 92.2 | 91.0 | 0.99x |
| 延迟 | 双读 | 4 MiB | 14.6 | 17.5 | 1.20x |
| 延迟 | 双读 | 8 MiB | 133.6 | 133.3 | 1.00x |
| 带宽 | C copy | 4 MiB | 1269.6 | 6420.6 | 5.06x |
| 带宽 | C copy backwards | 4 MiB | 1306.0 | 6435.0 | 4.92x |
| 带宽 | C copy prefetched（32 B） | 4 MiB | 1281.0 | 6381.1 | 4.98x |
| 带宽 | C 2-pass copy | 4 MiB | 635.8 | 5248.6 | 8.26x |
| 带宽 | standard memcpy | 4 MiB | 9191.8 | 6420.6 | 0.70x |
| 带宽 | C fill | 4 MiB | 2112.8 | 15664.2 | 7.42x |
| 带宽 | C fill（shuffle 16 B） | 4 MiB | 7071.8 | 15679.5 | 2.22x |
| 带宽 | C fill（shuffle 32 B） | 4 MiB | 7098.3 | 15680.9 | 2.21x |
| 带宽 | C fill（shuffle 64 B） | 4 MiB | 7005.4 | 13480.0 | 1.93x |
| 带宽 | standard memset | 4 MiB | 15133.6 | 15666.8 | 1.04x |

`Linux / RTT` 对延迟表示延迟倍数，对带宽表示带宽倍数。`standard memcpy` 的 RTT 数值高于 Linux，其余带宽项目的比值大于 1 表示 Linux 数值更高。

## 测试注意事项

- 单项延迟测试应单独执行。多个 1000 Hz 测试同时运行时，线程会互相影响延迟统计。
- `rtlat_perf` 的 `-a` 和 `-t` 参数用于控制测试线程绑核。需要比较不同 CPU 配置时，应保持样本数、周期和优先级一致。
- `rpmsg_perf` 需要 Linux 侧配套程序。RT-Thread 侧先启动 echo 服务，再在 Linux 侧创建 endpoint。
- `tinymembench` 的 C 循环、`memcpy` 和 `memset` 分别对应不同实现路径，结果按测试项分别解读。
- 测试输出频率会影响实时性测试。分析延迟时应减少无关日志。

## 参考

- `bsp/spacemit/ports/rt-perf-test/README.md`
- `bsp/spacemit/ports/rt-perf-test/06_rtlat/rtlat_perf_test.c`
- `bsp/spacemit/ports/rt-perf-test/07_rpmsg/README.md`
- `bsp/spacemit/ports/rt-perf-test/07_rpmsg/k3_rpmsg_perf.c`
- `components/utilities/benchmark/`
