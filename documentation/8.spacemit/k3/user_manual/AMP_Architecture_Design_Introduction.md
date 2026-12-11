# K3 AMP 架构设计文档

> 适用范围：SpacemiT K3（com260 平台）AMP 产品形态
> 文档性质：架构设计说明。描述「为什么这样划分」「各部分如何协作」「边界在哪里」，不展开具体配置项的取值与修改步骤——那部分见《AMP 系统构建及配置文档》。

---

## 1. 设计目标与约束

### 1.1 为什么是 AMP

K3 是一颗 16 核 X100（RISC-V，rv64imafdcvh）+ 2 核 RT24 的异构 SoC。单一大内核 SMP 能拿到吞吐，但拿不到下面这几样东西：

| 需求 | SMP Linux 的困难 | AMP 的做法 |
|---|---|---|
| 确定性响应延迟 | 调度器抖动、中断线程化、锁竞争，尾延迟在百微秒到毫秒级不可控 | 拿独立的核跑 RTOS，实时任务不被 Linux 调度影响 |
| 快速启动 | 内核解压 + 驱动探测，秒级 | RT 域先起，Linux 起来之前实时功能已经可用 |
| 故障隔离 | 一个内核 panic 全系统停摆 | RT 域与 Linux 域各自独立的地址空间与内核，M-mode 兜底 |
因此本设计不是「为了用满核」，而是**把不同性质的工作负载放到不同特权/不同 OS 的域里，用硬件隔离保证互不干扰**。

### 1.2 设计约束

架构上的每一个选择，基本都是下面这几条约束推出来的：

1. **M-mode 是唯一的全局仲裁者。** S-mode 之间没有任何硬件级互信机制。跨域的一切「许可」——能不能访问某段物理地址、能不能启停某个 hart、能不能注入中断——都必须由 M-mode 固件（OpenSBI）判定。
2. **PMP 条目有限。** RISC-V 的物理内存保护靠 PMP，条目数是硬上限。域内的内存区不能无限细粒度，必须按 2 的幂对齐、可合并。条目耗尽时**不会报错，只会静默失去保护**——这是本设计里最危险的一类失效。
3. **Mailbox 没有数据通路。** K3 的 mailbox 每通道只有 32 位消息寄存器，语义是门铃（doorbell）：只能表达「有事发生」。协议载荷必须走共享内存。
4. **硬件不保证跨核 cache 一致。** 两个 OS 的 cache 各自为政，共享内存的可见性必须由软件用 fence + cache clean/invalidate 维护。
5. **两个域的内存视图必须自洽。** Linux 和 RT 各自持有一份设备树，描述的是同一套硬件。任何一方「以为」自己拥有的资源，另一方必须「以为」不拥有——否则就是双主冲突。

### 1.3 设计原则

- **最小特权**：不显式授予的一律拒绝（早期用 order=64 的 allmem 兜底，现已改为逐区显式授予）。
- **单向依赖**：RT 域启动不依赖 Linux；Linux 启动不依赖 RT 域的实时功能。必须依赖的地方（如 RT 使用被 Linux 托管的时钟）用显式握手，并带超时。
- **门铃 + 共享内存**：所有跨域协议都是「写共享内存 → 敲门铃 → 对端排空」。
- **主从固定**：每条链路的主从角色在设备树与驱动模型里写死，不做动态协商（动态协商需要一个双方都信任的第三方，而这里没有）。

---

## 2. 总体架构

### 2.1 三类执行体

系统里同时存在三种不同的执行环境，其中两种是「OS」，一种是「固件」：

```
                      ┌──────────────────────────────────────────────┐
   M-mode             │  OpenSBI (fw_dynamic)                        │
                      │  · 域仲裁 / PMP / HSM / 中断委托              │
                      │  · SBI MPXY 消息代理（RPMI 过路）             │
                      └───────┬──────────────────┬───────────────────┘
                              │ sbi_hsm_hart_start│ ecall
        ┌─────────────────────┴──┐            ┌──┴──────────────────────┐
        │ X100 × 4  (cpu_0..3)   │            │ X100 × 12 (cpu_4..15)   │
        │ RT-Thread Smart        │◄──rpmsg ──►│ Linux 6.18              │
        │ 实时应用域              │            │ 通用计算域               │
        └────────────────────────────────────────────────────────────────┘
```

三者的关系要点：

- **OpenSBI** 不承担任何业务逻辑，只做三件事：域隔离的建立与执行、hart 生命周期管理、中断路由的静态划分。它与 OS 的接口是 SBI。
- **RT-Thread Smart（下称 RT-Smart）** 跑在 X100 上，是完整的 MMU 用户态/内核态分离的 RTOS，负责实时任务与实时外设。
- **Linux** 跑在 X100 上，负责通用计算、网络、存储、显示、大部分外设驱动。

### 2.2 分层视图

| 层 | 内容 | 谁拥有 |
|---|---|---|
| 应用层 | RT 实时业务、Linux 用户态程序 | 各自域 |
| OS 服务层 | rpmsg 服务（RT-Smart ↔ Linux） | 见 §7 |
| OS 内核层 | 两个内核，各自独立的调度、内存管理、驱动模型 | 各自域 |
| 隔离层 | OpenSBI 域：PMP 区间 + 权限掩码 + hart 归属 + 中断委托 | M-mode |
| 硬件层 | X100/RT24、DDR/SRAM、APLIC/IMSIC、mailbox、外设 | SoC |

### 2.3 两条交互链路

整个系统只有两条跨域通路，其余都是域内行为：

| # | 链路 | 协议 | 载体 | 用途 |
|---|---|---|---|---|
| ① | Linux ↔ RT-Smart (X100) | RPMsg（OpenAMP + virtio） | vring + mailbox 门铃 | 通用数据通路；时钟/复位代理服务也跑在这条链路上 |
| ② | RT-Smart → Linux | 上述 ① 之上的请求-应答服务 | 同 ① | RT 作为客户端，借用 Linux 托管的时钟/复位资源 |

OpenAMP 用 mailbox0 作为门铃。Linux 在这套架构里扮演双重角色：OpenAMP 的 host，以及时钟/复位代理的服务端。

---

## 3. 硬件资源视图

### 3.1 CPU 拓扑

| 组 | 核 | 架构 | 角色 | 归属域 |
|---|---|---|---|---|
| 大核 | cpu_0 ~ cpu_3 | X100，rv64imafdcvh，sv39，64KB I/D | RT-Smart（SMP 4 核） | `rtthread-domain` |
| 大核 | cpu_4 ~ cpu_15 | 同上 | Linux（SMP 12 核） | `linux-domain` |

**为什么 4:12**：实时域的性能需求是「确定的低延迟」，不是「高吞吐」，4 核足够覆盖实时任务与实时外设；剩下的 12 核给 Linux 拿吞吐。比例是产品决策，但架构上重要的是——**这个比例由设备树里的 `possible-harts` 决定，两个域互斥且并集为全集**，不存在「既属于 A 又属于 B」的核。

### 3.2 内存拓扑

```
0x0000_0000 ┌────────────────────────────┐
            │ 低 4GB 外设窗口 (mmio)      │  两域均 RW，无 X
            │ UART/APLIC/IMSIC/GPIO/...  │
0xC080_0000 │ FSBL / SPL 运行区          │
0xC086_2000 │ vring1 (12KB, SRAM)        │  OpenAMP 队列，低延迟
0xC086_5000 │ vring0 (12KB, SRAM)        │
0xCAC9_0000 │ mailbox0 ~ mailbox4        │
0x1_0000_0000 └────────────────────────────┘
0x1_0000_0000 ┌────────────────────────────┐
            │ OpenSBI fw_dynamic         │
0x1_0200_0000 │ U-Boot main                │
            │                            │
            │ Linux DDR (linux_mem)      │  linux-domain RWX；rtthread-domain 全禁
            │ ...                        │
0x1_C000_0000 ├────────────────────────────┤
            │ RT-Smart 镜像 + 私有内存    │  64MB (order=0x1a)
            │ 0x1_C000_0000 ~ 0x1_C3FF_FFFF│  rtthread-domain RWX；linux-domain 全禁
0x1_C700_0000 ├────────────────────────────┤
            │ 共享窗口 shmem 16MB         │  两域均 RW，无 X
            │  +0x0000 rsc_table (4KB)    │
            │  +0x1000 vdev0buffer (1020KB)│
0x1_C800_0000 └────────────────────────────┘
0x10_0000_0000  PCIe MMIO 64GB 窗口         两域均 RW，无 X
0x20_0000_0000...
```

设计要点：

- **共享窗口只有 16MB，且被切成三段**：资源表、virtio 缓冲池、剩余预留。RT 私有 64MB 与 Linux DDR 在物理上相邻但权限相反，靠「最小区域优先」规则裁决（见 §5.3）。
- **vring 放在低 4GB SRAM 而不是共享窗口**，是为了延迟——vring 是每次收发的必经路径，SRAM 的访存延迟远低于 DDR。代价是它落在「两域都 RW」的 mmio 窗口里，保护依赖的是双方约定而非 PMP。
- **共享窗口无执行权限**（0x1f 掩码不含 X）。这是刻意的：跨域数据永远不可执行，避免把数据面变成代码注入面。

### 3.3 中断拓扑

K3 的中断控制器是 APLIC + IMSIC 组合，且**在 M/S 之间做了静态切分**：

```
        外设中断源
           │
   ┌───────┴────────┐
   │  maplic (M-mode)│
   │  source 58      │ ← GPIO：留在 M-mode
   └───────┬────────┘
           │ riscv,delegate = <&saplic 1 57> <&saplic 59 512>
   ┌───────┴────────┐
   │ saplic (S-mode) │
   └───┬────────┬───┘
       │        │
   ┌───┴──┐  ┌──┴───┐
   │  RT  │  │Linux │
   │IMSIC │  │IMSIC │
   └──────┘  └──────┘
```

关键设计：

- **委托范围是 1~57 与 59~512，58 被刻意保留在 M-mode。** 原因是 GPIO 控制器被两个域共享——同一个 GPIO 控制器上有 RT 用的引脚，也有 Linux 用的引脚。如果整块控制器连同中断线都交给 S-mode，两个 OS 会互相抢中断。做法是：GPIO 的中断父节点挂在 maplic 上，由 M-mode 的 dispatcher 按引脚归属把中断转发给正确的域。
- **Linux 的 GPIO 走 MSI 而非直连中断线**：Linux DTS 里 `gpio` 删除 `interrupts`/`interrupt-parent`，改用 `msi-parent = <&simsic>` 并声明 `spacemit,m-mode-gpio-dispatcher`。这样 GPIO 中断先到 M-mode，再由 M-mode 转成 MSI 投递给 Linux 的 IMSIC。
- **同一个 mailbox，两侧看到的是不同的中断号**（Linux 211 / RT 210）。这不是笔误：mailbox 有两套独立的中断用户平面（USER0/USER1），每套有自己的 status/enable 寄存器组和独立的中断线。两侧各占一套，互不干扰。
- **Linux 的 GPIO 走 MSI 而非直连中断线**：Linux DTS 里 `gpio` 删除 `interrupts`/`interrupt-parent`，改用 `msi-parent = <&simsic>` 并声明 `spacemit,m-mode-gpio-dispatcher`。这样 GPIO 中断先到 M-mode，再由 M-mode 转成 MSI 投递给 Linux 的 IMSIC。
- **同一个 mailbox，两侧看到的是不同的中断号**（Linux 211 / RT 210）。这不是笔误：mailbox 有两套独立的中断用户平面（USER0/USER1），每套有自己的 status/enable 寄存器组和独立的中断线。两侧各占一套，互不干扰。

### 3.4 Mailbox 硬件模型

每个 mailbox 控制器提供 4 条 FIFO 通道，**每通道是一个能存多条消息的小 FIFO**（`num_msg` 4 位、`is_full`/`is_empty` 状态），而不是单个寄存器。寄存器布局：

| 偏移 | 寄存器 | 作用 |
|---|---|---|
| `0x00` | `mbox_version` | 版本 |
| `0x10` | `mbox_sysconfig` | 系统配置（通道数等） |
| `0x100` | `mbox_irq[0]` | 用户平面 0：`irq_status` / `irq_status_clr` / `irq_en_set` / `irq_en_clr` |
| `0x1xx` | `mbox_irq[1]` | 用户平面 1：同上 |
| `0x???` | `mbox_msg[chan]` | 每通道 32 位消息寄存器 |

中断状态按通道两两配对：`bit(2i)` = 有新消息，`bit(2i+1)` = 发送 FIFO 未满。发送侧在 FIFO 满时使能「未满」中断做流控。

**`ap-communicate` 属性决定「我是哪一侧」。** 这是两侧共享同一份驱动代码时的角色开关：置位时本端使用 USER0、对端使用 USER1，不置位则相反。RT-Smart 的 DTS 刻意**不加**这个属性，因为对端（Linux）加了——两者必须互补，加错会导致双方监听同一平面而互相吞掉中断。

---

## 4. 启动架构

### 4.1 启动链

```
BootROM
  → FSBL                     @0xC0800000
  → U-Boot SPL               @0xC0801000
      · 主镜像其实是 fw_dynamic.itb（OpenSBI），从 opensbi_offset 读入
      · board_load_extra_fits() 依 FIT 配置挑板级 DT：
          用 TLV 里的产品名与 FIT config 的 description 严格比对，
          k3-com260-amp 命中对应配置，取出 k3-com260-amp.dtb
      · 同一步载入 u-boot.itb
      · 若 /chosen/opensbi-domains/rtthread-domain 存在：
          加载 rtthread.itb → LZO 解压 → 0x1_C0000000 (≤1MiB)
      · spl_invoke_opensbi()，把 u-boot.itb 的板级 DT 作为 FDT 传入
  → OpenSBI fw_dynamic       @0x1_0000_0000
      · early_init: 内存修正、CCI、warmboot 地址、C2/C3 预暖
      · 从 DTS 建立域 → sbi_domain_finalize()
      · cold hart (cpu_0) 原地留 RT 域；cpu_4 由 HSM 拉起
  → 两个域并行：
      · cpu_0..3  → RT-Smart @0x1_C0000000
      · cpu_4..15 → U-Boot main @0x1_0200_0000 → Linux
```

一个容易忽略的细节：**传给 OpenSBI 的设备树来自 `u-boot.itb` 的板级配置，而不是 OpenSBI 自己的 FIT**。`fw_dynamic.itb` 只装 OpenSBI 本体，不含 FDT；SPL 用 `spl_fit_append_fdt()` 把从 u-boot.itb 里选出的 DTB 附上。因此「域定义在 U-Boot 的 DTS 里」不是口头约定，而是启动机制决定的。

### 4.2 SPL 的 AMP 分支

SPL 是**唯一知道「这是一台 AMP 机器」的早期阶段**，它的判断逻辑有两个独立条件：

1. **产品形态**：`board_is_amp()` 检查 TLV 里的产品名是否带 `-amp` 后缀。这决定用哪套 flash/分区配置。
2. **DTS 内容**：`/chosen/opensbi-domains/rtthread-domain` 节点是否存在。这决定是否加载 RT 镜像。

两者是「与」的关系但用途不同：前者决定**打包与分区布局**，后者决定**是否真的启动第二个 OS**。这个分离是有意义的——可以烧一个 AMP 分区布局但暂时不启 RT 的镜像来调试。

RT 镜像加载失败时 SPL 直接 `hang()`，不做降级。理由：AMP 产品里 RT 域承担了实时功能，静默降级为「只有 Linux」会让用户以为系统正常而实时功能缺失，比停机更难排查。

SPL 不解析 Linux 的 DTS，也不碰 RT 的 DTS——它只读 U-Boot 自己的那份（三份 DTS 的关系见 §5.1 末尾）。

### 4.3 OpenSBI 的域终结

`sbi_domain_finalize()` 是整个隔离架构的落地时刻。它做三件事：

1. **把域配置写进每个 hart 的 scratch 区**。冷启动 hart（cpu_0）直接改写自己的运行上下文；其余 hart 通过 `sbi_hsm_hart_start` 逐个拉起，每个 hart 在冷启动路径上从 scratch 读回自己的域。
2. **为每个 hart 配置 PMP**。这是域内 `regions` 的真正落点——每个 hart 的 PMP 条目由它所属域的 memregion 列表展开而来。
3. **修正设备树**：`spacemit_k3_fixup_linux_mem()` 在运行期按实际 DDR 容量重算 Linux 内存区；`spacemit_k3_post_fdt_fixup()` 把 RT 的 64MB 私有内存以 `no-map` 的 reserved-memory 形式注入 Linux 的 DTB。后者是隔离的「软」一半——即使 Linux 拿到全部物理地址，它也不会去碰被标记为 no-map 的区域。

**为什么 RT 的内存要注入 Linux 的 DTB 而不是只靠 PMP**：PMP 是硬的，但它一旦失效（条目耗尽、配置错误）就是灾难。no-map 是软的但可靠——Linux 的内存管理器根本不会分配那块地址。两者叠加，硬保护防越权，软标记防误用。

### 4.4 启动时序契约

AMP 里最脆弱的部分不是隔离，而是**启动顺序**。这里有两条明确的契约：

**契约 A：RT-Smart 必须等 Linux 的 virtio 驱动就绪。**

RT-Smart 的 `rt_hw_board_init()` 在 `rt_hw_interrupt_init()` **之前**做 OpenAMP 早期初始化，然后原地忙等资源表里 `vdev.status` 出现 `DRIVER_OK`。也就是说：

- RT 已经起来、能跑代码、有自己的栈和堆，
- 但**中断还没打开**，
- 它在等一个由 Linux 写的共享内存标志。

这是一个刻意的顺序倒置。原因是：RT 侧需要等待 Linux 完成 APLIC 共享寄存器的初始化之后，RT 侧才可以安全地使用这些共享寄存器，无需自己再重新初始化。等到 `DRIVER_OK` 时 Linux 的 virtio 驱动探测已完成，共享中断控制器状态也已就绪，RT 再打开中断是安全的。

代价是：**如果 Linux 永远起不来，RT-Smart 会永远卡在这个忙等里**（没有超时）。这是当前实现的一个已知风险点，见 §10。

### 4.5 故障传播

| 故障点 | 后果 | 当前行为 |
|---|---|---|
| RT 镜像加载失败 | RT 域缺失 | SPL 停机 |
| RT 镜像超 1MiB | 放不下 | 构建期 `mk_rtthread()` 报错 |
| Linux 起不来 | RT 卡在 `DRIVER_OK` 等待 | 无超时，永久等待 |
| PMP 条目耗尽 | 后者静默失去保护 | **无告警**，最危险的失效 |

---

## 5. 隔离架构

### 5.1 三份设备树

隔离配置散落在三份设备树里，各自描述「我这一侧看到的硬件」：

| 文件 | 视角 | 作用 |
|---|---|---|
| U-Boot `k3-com260-amp.dts` | **仲裁者视角** | 定义域、memregion、hart 归属、中断委托。这是唯一一份「全知」的 DTS |
| Linux `k3-com260-amp.dts` + `k3.dtsi` | Linux 视角 | 只声明 Linux 拥有的资源；RT 的内存以 no-map 标记 |
| RT-Smart `k3-rtthread.dts` | RT 视角 | 只声明 RT 拥有的资源：4 核、64MB、自己的串口/定时器/mailbox |

设计规则：**任何资源在三份 DTS 里的所有权声明必须互斥且完备**。U-Boot 的 DTS 是权威，另外两份是它的投影。实践中出现过「Linux DTS 没关掉某个 RT 要用的外设」的双主冲突，因此有一个硬性检查项：RT 要用的每个外设节点，Linux DTS 里必须 `status = "disabled"`。

还有一个构建层面的耦合值得注意：**Linux 的 DTB 不是 U-Boot 打包的**。U-Boot 的 `dtb_env` 在 bootfs 里按产品名找 `${dtb_dir}/${product_name}.dtb`，GRUB 路径同理。也就是说域定义（U-Boot DTS，编进 u-boot.itb）和 Linux 视角（bootfs 里的独立 dtb）是两个分别发布的产物，一致性靠**同一个产品名**维系。改了域划分却忘了换 bootfs 里的 dtb，是这套架构里最容易犯的错误之一。

### 5.2 CPU 隔离

三层保障，任何一层单独都不够：

1. **域归属**：`possible-harts` 决定一个域能用哪些 hart。不在列表里的 hart，域内的 SBI 调用一律被拒。
2. **HSM 检查**：`sbi_hsm_hart_start()` 在处理请求前调用 `sbi_domain_check_addr()` 一类的域校验——不是「你的域里有这个 hart」，而是「这个 hart 属于发起者的域」。Linux 无法启动 RT 的核，反之亦然。
3. **冷启动入口**：每个域的 `next-addr` / `next-mode` 写死。OpenSBI 拉起 hart 时直接从该地址进入 S-mode，没有中间加载器，也没有「谁改了这个地址」的窗口。

一个推论：**核归属在运行期不可变**。想改 4:12 的比例只能改 DTS 重新构建，不做热插拔。这是有意的——动态核迁移与确定性延迟目标直接矛盾。

还有两个实现细节会影响对这套机制的判断：

- **所有域共享同一份 DTB，S-mode 看不到域配置。** OpenSBI 在把控制权交给 S-mode 之前调用 `fdt_domain_fixup()`：删掉每个 CPU 节点上的 `opensbi-domain` 属性，并整节点删除 `/chosen/opensbi-domains`。也就是说 Linux 和 RT 拿到的设备树里**没有任何线索**表明另一边存在、占了哪些核、占了哪段内存。
- **CPU 节点是「统一重开」的，不是按域裁剪的。** 冷启动 hart（cpu_0）的 `fdt_cpu_fixup()` 会把不属于自己域的 CPU 节点全部 disable——这会把 Linux 的 12 个核也一起关掉。因此 K3 平台层加了 `spacemit_k3_post_fdt_fixup()`，在之后把「属于任一域」的 CPU 节点重新置为 `okay`。副作用是：Linux 的 DTB 里 16 个核都是 enabled，Linux 启动时会尝试拉起 cpu_0~3，而被 HSM 的域检查拒绝，最终在线的只有 12 个。

这个「共享 DTB + 运行期修补」的设计是这套方案里最不直观的部分：它意味着**设备树不再是每域一份的静态描述，而是一份被固件动态编辑过的公共文档**。

### 5.3 内存隔离

域的 `regions` 是一个 `<memregion, 权限掩码>` 的列表：

| 掩码 | 含义 |
|---|---|
| `0x00` | 拒绝（无 R/W/X） |
| `0x1f` | R + W，无 X |
| `0x3f` | R + W + X |
| `0x40` | `ENF_PERMISSIONS`：PMP 锁定，M-mode 自己也不能改（用于 Linux 内存区） |

两个域的配置是**镜像对称**的：

```
rtthread-domain: mmio=RW, pcie_mmio=RW, linux_mem=deny, rtthread_mem=RWX, shmem=RW
linux-domain:    mmio=RW, pcie_mmio=RW, rtthread_mem=deny, linux_mem=RWX, shmem=RW
```

**重叠区域的裁决规则是「最小区域优先」**。因为 `rtthread_mem`（order=0x1a，64MB）落在 `linux_mem`（order=0x20，4GB）内部，两个域里都必须同时列出这两条，靠尺寸决定谁覆盖谁：

- 在 `rtthread-domain` 里，`linux_mem` 是 deny、`rtthread_mem` 是 RWX → 64MB 内部被 RWX 覆盖，外部被 deny。
- 在 `linux-domain` 里，`linux_mem` 是 RWX、`rtthread_mem` 是 deny → 正好相反。

这个规则要求**区域必须按 2 的幂对齐**（`size = 2^order`）。所以 64MB 的 RT 内存必须从 64MB 对齐的地址开始（0x1_C000_0000 满足），16MB 的共享窗口必须从 16MB 对齐的地址开始（0x1_C700_0000 满足）。这是布局上的硬约束，不是随便选的。

`spacemit,mem-size` 属性存在的原因也在这里：order 只能是 2 的幂，而实际需求（64MB）恰好是 2 的幂；如果要的是 48MB，就必须用 `order=0x1a` 再靠 `mem-size` 截断——**order 决定 PMP 覆盖范围，mem-size 决定逻辑大小**。

**PMP 条目耗尽是静默失效**。域的 regions 条目越多，每个 hart 的 PMP 条目消耗越大。K3 的实现没有「条目不够就报错」的路径。因此拆外设区域的实践必须谨慎——每加一个精细区域，就离上限更近一步，而越过上限的那一刻没有任何提示。

架构上还有一个显式的数量上限：解析器的 `FDT_DOMAIN_REGION_MAX_COUNT = 16`，**每个域最多 16 个 memregion**。超过就不再解析，对应地址落回「未授予 = 拒绝」。这比 PMP 静默失败要好，但它同样是配置阶段才会暴露的问题。

此外，OpenSBI 的 early_init 还额外把 RT24 的两个核（RCPU0/RCPU1）相关寄存器保持区登记为 `ENF_PERMISSIONS` 区，防止任一 S-mode 域改写小核的启动入口或跨域保持状态。

### 5.4 外设隔离

外设隔离是三个层次的叠加，缺一不可：

| 层 | 手段 | 强度 |
|---|---|---|
| 硬件层 | PMP 拒绝访问 | 强，但受条目数限制 |
| 固件层 | 域的 regions 里把外设区段正反列出 | 强，同样受条目数限制 |
| OS 层 | Linux DTS 关掉该节点；RT DTS 打开该节点 | 弱（可被绕过），但保证驱动不 probe |

**默认配置是整块低 4GB 共用**——目前两个域对 `mmio` 都是 RW。这是先跑通、后收紧的策略：AMP 的第一阶段目标是「两个 OS 都能起来且不打架」，细粒度外设隔离是第二阶段。

细化隔离时，框架本身提供了一步自动化：memregion 节点可以带 `devices = <&phandle ...>` 属性列出归属该区的外设节点。OpenSBI 在生成某个域的 DTB 时，会检查该域对每个 memregion 的权限——**权限为 0 的区域，其 `devices` 列表里的节点被自动置为 `status = "disabled"`**。于是拆分流程变成：切出区域 → 填 `devices` → 在 RT 域授予、Linux 域拒绝。Linux 侧的设备节点由固件关掉，不需要手改两份 DTS 再对齐。

但这不能完全替代人工检查：`devices` 只覆盖被显式列出的节点，一个外设的 pinctrl、clock、regulator 引用链不会跟着关；共享同一 MMIO 页的多个外设也无法只关一个。所以「固件关节点」是兜底，不是全部。

### 5.5 中断隔离

见 §3.3 的拓扑。补充几点设计考虑：

- **委托是静态的、一次性的**。`riscv,delegate` 在域建立时生效，运行期不改。因此「把这个中断临时借给另一个域」在这套架构里做不到——需要的话走 MSI 注入。
- **SBI 没有通用的跨域 IPI。** `sbi_ipi_send_many()` 在发送前取当前域的 `interruptible_mask`，只能命中本域的 hart；跨域的唤醒必须绕道，实际只有两条路：mailbox 门铃，或写目标 hart 的 IMSIC S-file 直接注入 MSI。
- **M-mode 保留 source 58 的代价**：GPIO 中断多了一跳（外设 → maplic → M-mode dispatcher → 目标 hart 的 IMSIC → Linux）。K3 的实现里 dispatcher 注册在固定 EIID（2）上，`fdt_gpio_spacemit_parse()` 解析路由表后，处理函数按路由调 `imsic_irq_send(hartid, eiid)` 写目标 hart 的 S-file。这条路径同时服务两个域：RT 的引脚投给 RT 的 hart，Linux 的投给 Linux 的 hart。
- **两个域的 APLIC 是同一个 saplic**。S-mode 看到的是同一组中断源，靠各自的 IMSIC 和 hart 掩码区分。这也意味着一个外设中断如果同时在两个域的使能位里，就是双投递——所以外设归属必须唯一。

### 5.6 时钟/复位代理

时钟和复位控制器是**被 Linux 托管、但 RT 也要用**的典型共享资源。直接让 RT 操作 CRU 寄存器会与 Linux 的 clk 框架产生状态不一致（Linux 以为自己独占频率，实际被 RT 改了）。

设计是**代理模型**：

```
RT-Smart 驱动  →  本地 clk/reset 框架  →  proxy transport  →  rpmsg  →  Linux proxy 服务  →  Linux clk/reset 框架  →  CRU
```

- RT 侧注册的是「假」的 clock provider / reset controller，它们的 `set_rate`/`assert` 不碰硬件，而是封装成请求发出去。
- Linux 侧实现真正的操作，返回结果。
- 请求带 `client_id` + 序号 + 超时，transport 层做互斥与去重。
- 启动时 RT 会**阻塞等待**两个服务就绪（clock、reset），超时 30 秒。等待点放在 init 的 "2" 级之后、"3" 级之前，保证任何依赖 CRU 的 DEVICE 级驱动都不会看到未连接的链路。

这个模型的代价是每次时钟操作都有一次核间往返；收益是**时钟状态只有一个所有者**，不会出现两边各记一份频率、实际硬件只有一个值的情况。

### 5.7 隔离强度评估

诚实地划分哪些是硬隔离、哪些是软约定：

| 边界 | 强度 | 说明 |
|---|---|---|
| CPU 归属 | 硬 | 域 + HSM 双重检查 |
| RT 私有 64MB | 硬 | PMP deny，且 Linux 侧 no-map |
| Linux DDR | 硬 | PMP 由 RT 域 deny，Linux 侧 ENF_PERMISSIONS 锁定 |
| 共享窗口 | 软 | 两域都 RW，靠协议约定谁写哪段 |
| 低 4GB 外设区 | **软** | 两域都 RW，目前靠 DTS 归属约定 |
| vring (SRAM) | **软** | 落在 mmio 窗口内，两域都可写 |
| 中断源 | 硬（M/S 切分） | 但域内的源归属靠 DTS |
| CRU 寄存器 | 软 | 靠代理模型避免双写，PMP 没有拦 |

「软」的这几项是当前架构的主要攻击面/误用面，也是 §10 里演进建议的重点。

---

## 6. 核间通信架构

### 6.1 OpenAMP / virtio

```
Linux (host)                              RT-Smart (remote)
  k3-rproc (attach 型)
    ├─ 读 resource table（共享窗口 0x1C7000000）
    ├─ 建 2 个 vring（SRAM 0xC0862000 / 0xC0865000）
    ├─ 建 rpmsg 端点
    └─ kick = mbox_send_message(mailbox0, "kick")
                                          drv_openamp
                                            ├─ early init：解析 DTS、映射 rsc/vring
                                            ├─ 等 DRIVER_OK
                                            ├─ 建 vdev / 2 个 vring
                                            └─ 注册 rpmsg 服务
```

关键设计：

- **Linux 是 host，RT-Smart 是 remote，但 Linux 不「启动」RT-Smart。** `k3-rproc` 是 attach 型驱动：`rproc->state = RPROC_DETACHED`，`start`/`stop` 是空操作。RT 已经由 OpenSBI 启动了，Linux 只是把已经跑着的远端「接上」。这避免了「Linux 重新加载 RT 固件」这种在 AMP 里没有意义的操作。
- **kick 之前必须把状态写回。** `spacemit_rproc_kick()` 在敲门铃前用 `memcpy_toio()` 把资源表（尤其是 `status` 字段）重新写一遍。资源表在 Linux 侧是 ioremap 的，本身非缓存，所以这一步不是「flush cache」，而是保证 vring 建立过程中驱动的写入以正确的顺序落到内存，然后才发出「请你看一眼」的信号。不做这一步的典型后果是 RT 侧看到 `DRIVER_OK` 但读不到 vring 内容，卡在 `rproc_virtio_wait_remote_ready()`。
- **资源表布局是绑定契约**：`memory-region` 的四项按位置解释，顺序固定为 `rsc_table / vring0 / vring1 / vdev0buffer`。Linux 与 RT 两侧的 DTS 必须给出同样的四项、同样的顺序。
- **端点名固定为 `rpmsg-k3`**，服务名（clock/reset proxy）在其上再做一层分发。

### 6.2 共享内存模型

| 区域 | 地址 | 大小 | 归属 |
|---|---|---|---|
| `rtt0_amp_shared` | 0x1C7000000 | 16MB | 两域 RW，no-map |
| `rtt0_amp_rsc_table` | 0x1C7000000 | 4KB | virtio 资源表 |
| `rtt0_amp_vdev0buffer` | 0x1C7001000 | 1020KB | rpmsg 数据缓冲（shared-dma-pool） |
| `rtt0_amp_vdev0vring0` | 0xC0865000 | 12KB | vring 0（SRAM） |
| `rtt0_amp_vdev0vring1` | 0xC0862000 | 12KB | vring 1（SRAM） |

设计要点：

- **资源表在共享窗口的最前面**，因为 Linux 的 remoteproc 需要在探测阶段就知道 vring 在哪——先读到资源表，才能建 vring。
- **数据缓冲用 `shared-dma-pool`**，让 Linux 侧能通过 DMA API 拿到底层物理地址做一致性维护。
- **vring 单独放在 SRAM**，见 §3.2。
- 三段区域在 Linux 侧都是 `no-map`：Linux 不会为它们建线性映射，访问走 ioremap。这是为了让 cache 行为可控（不做投机预取，也不会被内存回收动到）。

### 6.3 通信矩阵

| 发起方 → 接收方 | 通路 | 典型用途 |
|---|---|---|
| Linux → RT-Smart | rpmsg | 数据下发、控制命令 |
| RT-Smart → Linux | rpmsg | 数据上报、日志 |
| RT-Smart → Linux | rpmsg service（同步 RPC） | 时钟/复位代理 |
| RT-Smart ↔ RT-Smart | 域内 IPI | SMP 调度、TLB shootdown |

---

## 7. 各域软件架构

### 7.1 RT-Smart（X100 × 4）——实时应用域

**职责**：跑实时任务与实时外设，作为 OpenAMP 的 remote 端和时钟/复位代理的客户端。

| 组件 | 内容 |
|---|---|
| 内核 | RT-Thread Smart（MMU、用户态/内核态分离、SMP 4 核） |
| 启动顺序 | MMU → heap → OFW → **OpenAMP early init** → **等 DRIVER_OK** → 中断初始化 → tick → 组件初始化 |
| 通信 | `drv_mbox`（K3 mailbox 控制器）+ libmetal + OpenAMP + `drv_openamp` |
| 代理 | `cru_proxy/`：clock proxy、reset proxy、transport、ready |
| 外设 | 自己的 UART、TIMERS2、mailbox0、部分 GPIO |

**启动顺序是 RT-Smart 最特殊的地方**，值得单独说明：

```
rt_hw_board_init()
 ├─ MMU / 页表 / heap            ← 先把内存管理建好
 ├─ rt_fdt_unflatten()           ← OFW 树要早于任何 PIC 探测
 ├─ k3_openamp_early_init_from_dts("rtt-amp")
 │    ├─ 解析 memory-region 四项
 │    ├─ ioremap 资源表并填充 vring 地址
 │    └─ 等 Linux 写 DRIVER_OK   ← 忙等，无超时
 ├─ rt_hw_interrupt_init()       ← 到这里才开中断
 ├─ rt_pic_init() / rt_pic_irq_init()
 ├─ rt_hw_tick_init()
 └─ rt_components_board_init()
      └─ (init "2") drv_openamp 建 vdev/端点
      └─ (init "2" 之后) proxy_ready 等 clock/reset 服务
      └─ (init "3") 各 DEVICE 驱动
```

这个顺序解决了一个具体问题：**Linux 的 virtio 驱动探测时会读写资源表**，如果 RT 已经开了中断，任何来自 mailbox 的中断都会在端点未建立时到达。把 OpenAMP 初始化提到中断之前，等于让 RT 在「无中断」状态下完成所有共享内存的准备工作。

代价是 §4.4 提到的忙等风险。

### 7.2 Linux（X100 × 12）——通用计算域

**职责**：通用计算、网络、存储、显示、大部分外设；同时扮演三个角色：

2. **OpenAMP host**：`k3-rproc` attach 到 RT-Smart，管理 vring 与 rpmsg 端点。
3. **代理服务端**：响应 RT 的时钟/复位请求，实际操作用 Linux 自己的 clk/reset 框架。

**`k3-rproc` 的设计特征**：

- `RPROC_DETACHED` 初始状态，`attach`/`detach` 而非 `start`/`stop`。
- `kick` 前 flush vring（`spacemit_rproc_kick`）。
- 支持 suspend/resume 时的 RT 状态保存（`k3-rproc-suspend.S`、snapshot 机制），这是 AMP 下 Linux 睡眠时保持 RT 域可恢复的关键。
- 兼容字符串 `spacemit,k3-rproc` 挂在 `/soc` 下，与 RT 侧的 `spacemit,rtt-amp` 是同一对绑定的两半。

---

## 8. 构建与镜像架构

> 本节只讲架构层面的组织方式，具体命令与参数见构建文档。

### 8.1 多工程协同

一个 AMP 产品由 5 个独立构建的工程组成，由 `tools/scripts/build.sh` 统一编排：

| 工程 | 产物 | 说明 |
|---|---|---|
| `uboot-2022.10` | `u-boot.itb`（含 SPL + U-Boot + 域 DTS） | AMP 的仲裁配置在这里 |
| `opensbi` | `fw_dynamic` | 域隔离与 MPXY |
| `linux-6.18` | `Image` + `dtb` + 模块 | 通用域 |
| `rt-thread` | `rtthread.itb`（LZO，≤1MiB） | 实时域 |

协同的关键是**镜像地址与大小在构建期就固定**：RT 镜像的 load/entry 地址、1MiB 上限，都是构建脚本里的常量。这意味着改内存布局必须同时改多个工程，不存在「只改一处生效」的路径——这是有意的耦合，避免运行期不一致。

### 8.2 产物与分区

| 分区 | 大小 | 内容 |
|---|---|---|
| `esos` | 4MB（NOR 3MB） | ESOS 镜像（平台管理，非 X100 域） |
| `opensbi` | 7MB | `fw_dynamic` |
| `uboot` | 8MB（NOR 4MB） | `u-boot.itb` |
| `rtthread` | 12MB / 上限 1MB | `rtthread.itb` |
| `bootfs` / `rootfs` | 剩余 | Linux 引导与根文件系统 |

RT 分区 12MB 但镜像上限 1MB——分区的剩余空间是留给未来（比如带调试符号的版本、或更大的应用），当前 LZO 压缩后必须 ≤1MiB，因为 SPL 的解压缓冲只有那么大。

三个正式产物（`fw_dynamic.itb` / `u-boot.itb` / `rtthread.itb`）彼此独立，由 SPL 分别装载。仓库里还有一个 `uboot-opensbi.its` 生成的合并调试镜像（把 opensbi、uboot、rtthread、rcpu 打进一个 FIT），构建脚本会产出它，但它**不是正式启动路径**——只用于单镜像调试。

### 8.3 产品形态开关

AMP 与非 AMP 共用同一套代码树，靠一个开关切换：**TLV 中的产品名是否以 `-amp` 结尾**。

这个开关影响：

- SPL 用哪套 flash/分区配置（`partition_universal_amp.json` vs 默认）
- `board_is_amp()` 的返回值
- 是否加载 rtthread.itb

用 TLV 名字而不是独立配置项，是为了让**同一颗芯片上的不同板子可以共存**——烧录工具只认产品名，不需要知道 AMP 的内部细节。

### 8.4 内存预算

| 域 | 预算 | 说明 |
|---|---|---|
| RT-Smart | 64MB 私有 + 16MB 共享（共用） | 含内核、堆、用户态 |
| Linux | 剩余 DDR | 由 OpenSBI 在运行期按实际容量修正 |

RT 的 64MB 是硬预算。

---

## 9. 关键设计决策与权衡

| 决策 | 备选 | 选择理由 | 代价 |
|---|---|---|---|
| 用 OpenSBI 域做隔离 | 各自加 PMP / 只靠 DTS 约定 | 单一仲裁者、无法被 S-mode 绕过 | 配置集中且易错；条目耗尽静默 |
| 4:12 静态划分 | 动态核迁移 | 确定性延迟 | 不能按负载调整 |
| Mailbox 只做门铃 | 用 mailbox 传小消息 | 协议统一走共享内存，无消息大小分裂 | 每次交互多一次内存往返 |
| Linux 为 OpenAMP host | RT 为 host | Linux 有完整的 remoteproc/rpmsg 框架；RT 侧更轻 | Linux 必须后起（RT 要等它） |
| RT 用代理访问 CRU | RT 直接操作 CRU | 时钟状态单一所有者 | 每次操作一次核间往返 |
| RT 内存注入 Linux no-map | 只靠 PMP | 双重保护 | 需要 post-FDT fixup 逻辑 |
| RT 镜像上限 1MiB | 无限制 | SPL 解压缓冲固定 | 功能受限于镜像大小 |

---

## 附录 A：地址与内存映射

| 组件 | 物理地址 | 说明 |
|---|---|---|
| FSBL | 0xC0800000 | BootROM 跳入 |
| U-Boot SPL | 0xC0801000 | FSBL 跳入 |
| vring1 | 0xC0862000 | 12KB，SRAM |
| vring0 | 0xC0865000 | 12KB，SRAM |
| mailbox0 | 0xCAC90000 | Linux↔RT，Linux IRQ 211 / RT IRQ 210 |
| OpenSBI fw_dynamic | 0x1_00000000 | |
| U-Boot main | 0x1_02000000 | linux-domain next-addr |
| RT-Smart 镜像/入口 | 0x1_C0000000 | rtthread-domain next-addr；rtthread-mem base |
| RT 私有内存 | 0x1_C0000000 ~ 0x1_C3FFFFFF | 64MB，order=0x1a |
| 共享窗口 | 0x1_C7000000 ~ 0x1_C7FFFFFF | 16MB，order=0x18 |
| rsc_table | 0x1_C7000000 | 4KB |
| vdev0buffer | 0x1_C7001000 | 1020KB |

## 附录 B：通信原语对照

| 概念 | OpenAMP |
|---|---|
| 门铃 | mailbox（`"kick"` 字符串） |
| 队列 | 2 个 vring（各 12KB） |
| 单元 | 描述符 + buffer |
| 寻址 | `rpmsg endpoint` 地址 |
| 匹配 | vring 描述符索引 |
| 一致性 | 软件 flush + DMA 映射 |
| 主从 | Linux host / RT remote |

## 附录 C：关键代码索引

| 主题 | 文件 |
|---|---|
| 域定义 | `uboot-2022.10/arch/riscv/dts/k3-com260-amp.dts` |
| 域解析与 DTB 修补 | `opensbi/lib/utils/fdt/fdt_domain.c` |
| K3 平台胶水 | `opensbi/platform/generic/spacemit/spacemit_k3.c`、`k3_corepm.c` |
| GPIO 中断转发 | `opensbi/lib/utils/gpio/gpio_spacemit.c` |
| SPL AMP 加载 | `uboot-2022.10/board/spacemit/k3/spl_extra_fit.c` |
| 产品形态判断 | `uboot-2022.10/board/spacemit/k3/k3.c` |
| Linux 域视图 | `linux-6.18/arch/riscv/boot/dts/spacemit/k3-com260-amp.dts` |
| Linux rproc | `linux-6.18/drivers/remoteproc/k3-rproc.c` |
| Linux 时钟代理 | `linux-6.18/drivers/soc/spacemit/spacemit-clock-proxy{,-rpmsg}.c` |
| Linux 复位代理 | `linux-6.18/drivers/soc/spacemit/spacemit-reset-proxy{,-rpmsg}.c` |
| RT 域视图 | `rt-thread/bsp/spacemit/board/k3/k3-rtthread.dts` |
| RT 启动顺序 | `rt-thread/bsp/spacemit/driver/board.c` |
| RT mailbox | `rt-thread/bsp/spacemit/driver/drv_mbox.c` |
| RT OpenAMP | `rt-thread/bsp/spacemit/ports/drv_openamp.c` |
| RT 代理 | `rt-thread/bsp/spacemit/driver/cru_proxy/` |



## 附录 D：术语表

| 术语 | 含义 |
|---|---|
| AMP | Asymmetric Multi-Processing，各核跑不同 OS 或不同配置的内核 |
| 域（domain） | OpenSBI 概念：一组 hart + 一组内存区间 + 权限掩码 |
| memregion | 域的内存区间描述，`base` + `order`（大小 = 2^order） |
| ENF_PERMISSIONS | PMP 锁定标志，M-mode 也不能修改该条目 |
| HSM | Hart State Management，SBI 的核启停/挂起接口 |
| MPXY | SBI Message Proxy 扩展，把消息通道抽象成 ecall |
| RPMI | RISC-V Platform Management Interface，平台管理协议 |
| 服务组 | RPMI 的功能分类，16 位 ID |
| vring | virtio 的环形队列 |
| resource table | virtio 远端固件向 host 描述自身资源的表 |
| rproc | Linux remoteproc 框架，管理远端处理器 |
| attach 型 | remoteproc 驱动只连接已运行的远端，不负责加载固件 |
