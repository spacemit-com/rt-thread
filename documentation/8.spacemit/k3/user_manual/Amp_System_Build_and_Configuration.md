# K3 AMP 系统构建及配置文档

| 项目 | 内容 |
|---|---|
| 适用芯片 | SpacemiT K3（`TARGET_CHIP=k3`） |
| 适用板型 | com260_fix（`TARGET_BOARD=com260_fix`） |
| 文档版本 | v1.0 |
| 日期 | 2026/10/31 |
| 涉及组件 | FSBL、OpenSBI、U-Boot、RT-Thread Smart、Linux 6.18 |

---

## 1. 文档说明

　　本文说明 K3 平台上 AMP（Asymmetric Multi-Processing，异构多核）系统的**构建方法**与**硬件隔离配置方式**，重点回答三个问题：

1. **怎么构建**：从源码目录出发，一条条 `make` 命令产出哪些镜像、烧到哪个分区。
2. **怎么隔离**：CPU 核、内存、外设三类硬件资源分别在哪个文件里、用什么语法、按什么规则分配给 RT-Thread Smart（下称 RT-Smart）与 Linux。
3. **客户怎么改参数**：把"想改的东西"和"要改的文件/属性"整理成对照表，客户按表修改即可，无需理解 OpenSBI 内部实现。

　　阅读前提：读者应熟悉设备树（DTS）语法与 RISC-V 特权级（M/S/U）基本概念。

---

## 2. AMP 系统架构

### 2.1 核与操作系统的划分

　　K3 共 16 个 RISC-V hart（`cpu_0` ~ `cpu_15`，4 cluster × 4 core），本方案按 **4 : 12** 划分：

| 处理器组 | hart | 运行的操作系统 | 角色 |
|---|---|---|---|
| RT 域 | `cpu_0` ~ `cpu_3` | RT-Thread Smart（4 核 SMP） | 实时控制、外设直管 |
| Linux 域 | `cpu_4` ~ `cpu_15` | Linux 6.18（12 核 SMP） | 通用计算、应用承载 |

### 2.2 启动链路

```
BootROM
  └─> FSBL                     (0xC0800000)
       └─> U-Boot SPL          (0xC0801000)
            ├─ 加载 rtthread.itb -> 0x1_C0000000   ← SPL 完成，U-Boot 不参与
            ├─ 加载 u-boot.itb
            └─ spl_invoke_opensbi()  -> fw_dynamic @ 0x1_00000000
                 └─> OpenSBI 解析 /chosen/opensbi-domains
                      ├─ 冷启动核 cpu_0：next_addr = 0x1_C0000000 -> RT-Smart
                      └─ sbi_hsm_hart_start(cpu_4, 0x1_02000000) -> U-Boot
                           └─> U-Boot 引导 Linux（k3-com260_fix-amp.dtb）
```

　　三个要点：

- **RT-Smart 的镜像由 SPL 加载，不是 U-Boot。** U-Boot 里没有任何"启动另一个核"的私有逻辑；从核的启动完全由 OpenSBI 域机制（HSM）完成。
- **冷启动核是 `cpu_0`**（`spacemit_k3_cold_boot_allowed()` 仅对 hartid 0 返回 true）。因为 `cpu_0` 恰好是 RT 域的 `boot-hart`，所以 OpenSBI 直接改写它的 `next_addr` 跳入 RT-Smart；Linux 域的 `boot-hart`（`cpu_4`）则通过 HSM 唤醒。
- **哪些核进哪个域，只由设备树决定，不写死在 C 代码里。** 平台层只调用 `fdt_domains_populate()`。

### 2.3 三份关键设备树

| 文件 | 用途 | 打到哪里 |
|---|---|---|
| `uboot-2022.10/arch/riscv/dts/k3-com260_fix-amp.dts` | **隔离模型的唯一定义处**：域、内存区、核分配、外设授权 | 编译进 `u-boot.itb`（`uboot_fdt.its` 的 `k3-com260_fix-amp.dtb` 条目），SPL 在运行时按 TLV 产品名（`board_fit_config_name_match`）选中后传给 OpenSBI |
| `linux-6.18/arch/riscv/boot/dts/spacemit/k3-com260_fix-amp.dts` | Linux 侧视角：reserved-memory、rproc 节点、proxy 使能 | 两处都有：`Image.itb`（`kernel_fdt.its` 的 `fdt_18`）内嵌一份；bootfs 另存 `/spacemit/k3-com260_fix-amp.dtb`（`bootfs.cfg`） |
| `rt-thread/bsp/spacemit/board/k3/k3-rtthread.dts` | RT 侧视角：只描述 RT 自己能看到的设备（`/cpus`、`/memory`、UART、APLIC、IMSIC） | 编译为 `k3-rtthread.dtb`，经 `driver/dtb.S` 的 `.incbin` 嵌入 `rtthread.bin`，随后打进 `rtthread.itb` |

　　`k3-rtthread.dts` **不参与隔离决策**——它只声明 RT 侧打算驱动哪些设备，实际能不能访问由 OpenSBI 按 `k3-com260_fix-amp.dts` 下发的域权限决定。域里没授权的设备，写进这份 dts 也只会 probe 失败。

　　注意 `k3-com260_fix-amp.dtb` 有**两份同名不同源**的产物：`output/uboot/k3-com260_fix-amp.dtb` 来自 U-Boot 树，进 `u-boot.itb` 供 OpenSBI 解析域；`output/kernel/k3-com260_fix-amp.dtb` 来自 Linux 树，进 `Image.itb` 供内核使用。两者内容不同，不要混用。

---

## 3. 系统构建

### 3.1 获取源码

　　AMP 方案使用独立的 repo manifest，与普通 release 方案隔离：

```bash
mkdir buildroot-k3-amp; cd buildroot-k3-amp
repo init -u ssh://$USER@gerrit.dc.com:29418/manifests -b k3-dev -m buildroot-for-k3-amp.xml
repo sync -j32
repo start k3-amp --all
```

　　代码分支规则：`buildroot-ext` 的修改提交到 `k3-amp` 分支；`buildroot` 仓库的修改提交到 `2025.02.x` 分支（不是 k3-amp 分支）。

> 如果 `repo init` 或 `repo sync` 超时，大概率是代理问题，可设置：
> ```bash
> export http_proxy=http://proxy1.dc.com:1080/
> export https_proxy=http://proxy1.dc.com:1080/
> export no_proxy=10.0.0.0/8,192.168.0.0/16,.bianbu.xyz,.dc.com
> export REPO_URL='http://gerrit.dc.com:8080/git-repo'
> ```

### 3.2 构建命令

　　在仓库根目录运行 `make envconfig` 选择方案，之后会自动开始编译：

```bash
make envconfig
# 选 spacemit_k3_defconfig
```

　　编译产物位于 `./output/k3/images/` 目录下。

　　如需修改 defconfig：

```bash
make menuconfig           # 配置 buildroot
make update-defconfig     # 保存配置
make                      # 编译
```

### 3.3 单独编译各组件

#### 3.3.1 内核

```bash
make linux-menuconfig         # 配置
make linux-update-defconfig   # 保存配置
make linux                    # 编译
make linux-dirclean           # 清理
make linux-rebuild            # 重新编译
```

#### 3.3.2 U-Boot

```bash
make uboot-menuconfig         # 配置
make uboot-update-defconfig   # 保存配置
make uboot                    # 编译
make uboot-dirclean           # 清理
make uboot-rebuild            # 重新编译
```

#### 3.3.3 OpenSBI

```bash
make opensbi          # 编译
make opensbi-dirclean # 清理
make opensbi-rebuild  # 重新编译
```

#### 3.3.4 RT-Thread（AMP 方案）

```bash
make rt-thread          # 编译
make rt-thread-dirclean # 清理
make rt-thread-rebuild  # 重新编译
```

**硬性约束：`rtthread.itb` 必须 ≤ 1 MiB。** 分区大小决定此上限，超限时构建报错。常见超限原因：打开调试符号或引入大体积组件，裁剪后重新 `make rt-thread`。

#### 3.3.5 应用包（以 adb 为例）

```bash
make adb             # 编译
make adb-rebuild     # 增量重编
make adb-dirclean    # 清理
```

### 3.4 清理命令

```bash
# 全局清理
make distclean   # 删除 .config、dl 目录、output 目录
make clean       # 仅删除方案 output/xxx 目录

# 单包清理（以 adb 为例）
make adb-dirclean
```

更多命令参考：`make help`

### 3.5 编译产物与烧录

　　编译完成后产物位于 `./output/k3/images/`，包含两种格式：

| 文件 | 用途 |
|---|---|
| `Buildroot-K3-<时间戳>.zip` | Titan 刷机工具专用，直接在刷机界面选择此文件 |
| `Buildroot-K3-<时间戳>-sdcard.img` | sdcard 镜像，`dd` 或 Balena Etcher 写卡后插卡启动 |

　　按 FEL+RST 键进入刷机模式，用 Titan 工具烧录 `.zip` 镜像至板载存储（SSD/UFS/SPI NOR）；卡启动直接写 sdcard 镜像。

> 如编译时遇到 package 下载失败，把 `buildroot/dl/` 目录下的源码包从能联网的机器复制过来，或联系相关人员获取。

### 3.6 镜像与分区的对应关系

　　**GPT（eMMC/UFS）—— `partition_universal_amp.json`**

| 分区 | offset | size | image |
|---|---|---|---|
| env | 640K | 64K | env.bin |
| bootinfo | 1M | 128K | factory/bootinfo_block.bin |
| fsbl | 1536K | 512K | factory/FSBL.bin |
| esos | 4M | 3M | esos.itb |
| opensbi | 7M | 1M | fw_dynamic.itb |
| uboot | 8M | 4M | u-boot.itb |
| **rtthread** | **12M** | **1M** | **rtthread.itb** |
| bootfs | 16M | 256M | bootfs.vfat |
| rootfs | 剩余 | — | — |

　　**MTD（SPI NOR，8M）—— `partition_8M_amp.json`**

| 分区 | offset | size | image |
|---|---|---|---|
| bootinfo | 0 | 128K | factory/bootinfo_spinor.bin |
| fsbl | 128K | 512K | factory/FSBL.bin |
| env | 640K | 64K | env.bin |
| esos | 704K | 1M | esos.itb |
| opensbi | 1728K | 384K | fw_dynamic.itb |
| uboot | 2112K | 4032K | u-boot.itb |
| **rtthread** | **6144K (0x600000)** | **1M** | **rtthread.itb** |

　　这两个 `rtthread` 分区的偏移值，正是 SPL 中 `rtthread_offset` 环境变量的默认值（MMC/UFS `0xc00000`、NOR `0x600000`）。**改分区表必须同步改 `rtthread_offset`**。

---

## 4. CPU 核隔离配置

### 4.1 配置位置

　　全部在 `uboot-2022.10/arch/riscv/dts/k3-com260_fix-amp.dts` 的 `/chosen/opensbi-domains` 节点下。

```dts
chosen {
    opensbi-domains {
        compatible = "opensbi,domain,config";

        rtthread_domain: rtthread-domain {
            possible-harts = <&cpu_0 &cpu_1 &cpu_2 &cpu_3>;
            boot-hart      = <&cpu_0>;
            next-addr      = <0x1 0xc0000000>;
            next-mode      = <0x01>;          /* 0x01 = S 模式 */
        };

        linux_domain: linux-domain {
            possible-harts = <&cpu_4 &cpu_5 &cpu_6 &cpu_7 &cpu_15
                              &cpu_8 &cpu_9 &cpu_10 &cpu_11
                              &cpu_12 &cpu_13 &cpu_14>;
            boot-hart      = <&cpu_4>;
            next-addr      = <0x1 0x02000000>; /* U-Boot 装载地址 */
            next-mode      = <0x01>;
        };
    };
};

&cpu_0 { opensbi-domain = <&rtthread_domain>; };
/* cpu_1 ~ cpu_3 同理 */
&cpu_4 { opensbi-domain = <&linux_domain>; };
/* cpu_5 ~ cpu_15 同理 */
```

### 4.2 三个属性的含义

| 属性 | 含义 | 注意 |
|---|---|---|
| `opensbi-domain` | **每个 CPU 节点上的属性**，把该 hart 归属到某个域。这是核分配的唯一依据。 | 必须在 `&cpu_N` 节点上写，而不是在域节点里写；写漏的 hart 会留在 root 域，谁也用不了 |
| `possible-harts` | 该域的 hart 集合，用于校验（域内 hart 必须与 `opensbi-domain` 互相对应） | 与上面的 `opensbi-domain` 必须**互相一致**，不一致会导致 `sanitize_domain` 报错 |
| `boot-hart` | 该域的启动核 | 冷启动核（hartid 0）所在域的 `boot-hart` 会直接跳转；其他域通过 HSM 唤醒 |
| `next-addr` | 该域第一个核的入口物理地址 | RT 域 = `0x1_C0000000`（与 RT ITS 一致）；Linux 域 = U-Boot 入口 |
| `next-mode` | 入口特权级，`0x01` = S 模式 | 两个域都是 S 模式 |

### 4.3 启动过程（OpenSBI 内部）

　　`sbi_domain_finalize()` 遍历所有域：

```c
if (dom->boot_hartid == cold_hartid) {
    scratch->next_addr = dom->next_addr;      /* 冷启动核：直接改写返回地址 */
    scratch->next_mode = dom->next_mode;
    scratch->next_arg1 = dom->next_arg1;
} else {
    sbi_hsm_hart_start(scratch, NULL, dom->boot_hartid,
                       dom->next_addr, dom->next_mode, dom->next_arg1);
}
```

　　`sbi_hsm_hart_start()` 会先用 `sbi_domain_check_addr()` 校验入口地址**是否落在目标域的可执行区内**，校验失败返回 `SBI_EINVALID_ADDR`，从核永远起不来。因此 `next-addr` 必须落在该域权限含 `X` 的 memregion 内。

### 4.4 修改核分配的步骤

　　以改成「RT 用 2 核，Linux 用 14 核」为例：

1. 改 U-Boot DTS：`rtthread_domain` 的 `possible-harts = <&cpu_0 &cpu_1>`，删除 `&cpu_2`/`&cpu_3` 上的 `opensbi-domain`，改为 `<&linux_domain>`，并把它们加进 `linux_domain` 的 `possible-harts`。
2. 改 RT-Smart 的 `rt-thread/bsp/spacemit/rtconfig.h`：`RT_CPUS_NR 2`。**必须与 RT 域 hart 数一致**，否则 SMP 启动会拉起不存在的核。
3. 重新构建 `make rtthread && make uboot && make ...`。

> 注意：Linux 侧无需改动。Linux 能看到几个核，完全由 OpenSBI 分给 Linux 域多少 hart 决定；`k3-cpus.dtsi` 里 16 个 cpu 节点都是 `status = "okay"`，但域外的核 Linux 根本访问不到，PMP 会拦截。

---

## 5. 内存隔离配置

### 5.1 内存区定义

　　同一 DTS 文件中的 memregion 节点：

```dts
mmio: mmio {
    base  = <0x0 0x0>;
    order = <0x20>;                 /* 2^32 = 4 GiB，低 4G 外设空间 */
};

linux_mem: linux-mem {
    base  = <0x1 0x00000000>;
    order = <0x20>;                 /* 占位值，运行期被 OpenSBI 重算 */
};

rtthread_mem: rtthread-mem {
    base  = <0x1 0xc0000000>;
    order = <0x1a>;                 /* 2^26 = 64 MiB —— 真正的尺寸由此决定 */
};

shmem: shmem {
    base  = <0x1 0xc7000000>;
    order = <0x18>;                 /* 2^24 = 16 MiB，共享窗口 */
};

pcie_mmio: pcie-mmio {
    base  = <0x10 0x00000000>;
    order = <0x24>;                 /* 64 GiB，PCIe MMIO */
};
```

　　**`base` + `order` 的语义**：区域为 `[base, base + 2^order - 1]`，且 `base` 必须按 `2^order` 对齐（`is_region_valid()` 会检查，不对齐直接判非法）。区域的**大小只由 `order` 决定**——例如 `rtthread-mem` 的 `order = <0x1a>` 即 64 MiB。调整内存大小时必须同步改 `order`，并保证 `base` 仍然对齐。

### 5.2 区域权限位

　　每个域通过 `regions` 属性声明"我对每个区域有什么权限"，格式是 `&<区域节点> <权限掩码>`：

```dts
rtthread_domain: rtthread-domain {
    regions = <&mmio        0x1f
               &pcie_mmio   0x1f
               &linux_mem   0x0
               &rtthread_mem 0x3f
               &shmem       0x1f>;
};

linux_domain: linux-domain {
    regions = <&mmio        0x1f
               &pcie_mmio   0x1f
               &rtthread_mem 0x0
               &linux_mem   0x3f
               &shmem       0x1f>;
};
```

　　掩码位定义（`sbi_domain.h`）：

| 位 | 值 | 含义 |
|---|---|---|
| bit0 | `0x01` | M 模式 读 |
| bit1 | `0x02` | M 模式 写 |
| bit2 | `0x04` | M 模式 执行 |
| bit3 | `0x08` | S/U 模式 读 |
| bit4 | `0x10` | S/U 模式 写 |
| bit5 | `0x20` | S/U 模式 执行 |
| bit6 | `0x40` | `ENF_PERMISSIONS`：生成 `PMP_L`，**连 M 模式也拒绝** |

　　常见取值：

| 掩码 | 含义 | 典型用途 |
|---|---|---|
| `0x1f` | M RWX + SU RW（**无 SU X**） | 外设 MMIO：可读写，不可执行 |
| `0x3f` | M RWX + SU RWX | 本域自有内存：可执行 |
| `0x0` | 完全禁止 | 对方域的私有内存 |
| `0x40` | 强制拒绝（含 M 模式） | 保护固件运行区域 |

### 5.3 重叠区域的裁决规则

　　`linux_mem`（`0x0`）与 `rtthread_mem`（`0x3f`）在物理上是重叠的：`rtthread_mem` 落在 `linux_mem` 的 32 GiB 范围内。谁生效？

　　OpenSBI 在 `sanitize_domain()` 里做三件事：

1. **按 `order` 升序排序**（order 小的排前面，即"更具体"的在前；order 相同按 base 升序）；
2. **删除被覆盖的区域**（`is_region_subset`，若 A 是 B 的子集且权限相同则 A 可替代 B）；
3. 查找时 `sbi_domain_check_addr()` **遍历到第一个命中的区域就返回**。

　　结论：**更小的区域赢得该地址段**。所以：

- `0x1_C0000000 ~ 0x1_C3FFFFFF`（64 MiB）：`rtthread_mem` 的 `0x3f` 生效，Linux 域在此为 `0x0`（完全禁止）。
- `0x1_C7000000 ~ 0x1_C7FFFFFF`（16 MiB）：`shmem` 的 `0x1f` 生效，两个域都可读写。
- 其余 `linux_mem` 范围：Linux `0x3f`（可执行），RT `0x0`。

> 因为依赖"小区域覆盖大区域"，**调整大小时必须保持 `rtthread_mem` / `shmem` 的 `order` 小于 `linux_mem` 的 order**，否则覆盖关系反转，隔离会失效。目前 64MiB(2^26) 与 16MiB(2^24) 都远小于 32GiB(2^32)，安全。

### 5.4 Linux 内存区的运行期重算

　　`linux-mem` 的 `base`/`order` 在 DTS 里写的是占位值，启动时被 `spacemit_k3_fixup_linux_mem()` 覆盖：

1. 读取 `/memory` 节点的 `reg`，得到真实 DDR 的 `base` 与 `size`（当前 `base = 0x1_02000000`、`size = 0x1_FE000000`）；
2. 计算 `min_order_for_base`：使 `2^order >= (base & -base)` 的最小 order（保证对齐）；
3. 计算 `min_order_for_size`：使 `2^order >= size` 的最小 order（保证覆盖）；
4. 取两者较大值写入 `linux-mem` 的 `order`，`base` 写为真实 DDR base；
5. 串口打印 `spacemit_k3_fixup: updated linux-mem base=..., order=...`。

　　**客户价值：更换 DDR 容量不需要改 DTS 的 linux-mem。** 只需保证 `/memory` 节点描述正确。

### 5.5 共享内存布局（两侧必须一致）

| 区域 | 物理地址 | 大小 | 用途 | 定义处 |
|---|---|---|---|---|
| `rsc_table` | `0x1_C7000000` | 4 KiB | virtio 资源表 | Linux reserved-memory / RT `memory-region[0]` |
| `vdev0buffer` | `0x1_C7001000` | `0xFF000`（1020 KiB） | rpmsg 数据缓冲（shared-dma-pool） | 同上 |
| `vdev0vring0` | `0xC0865000` | 12 KiB | vq0 描述符环 | 同上 |
| `vdev0vring1` | `0xC0862000` | 12 KiB | vq1 描述符环 | 同上 |

　　vring 放在**低 4 GiB 的 SRAM 区**（读写延迟最低，且 `mmio` 区域两侧权限均为 `0x1f`，双方都能访问）；数据缓冲放在 DDR 高地址的共享窗口（满足大吞吐）。两者都**落在 Linux `/memory` 范围之外**，加上 `no-map` 双重保护，Linux 内存管理不会回收。

> **易错点**：Linux 侧 `k3-com260_fix-amp.dts` 里有一条注释称 `0x1C7000000` 是 "RT-Thread 窗口顶端"，这是**过期注释**——`0x1_C7000000` 实际在 RT 窗口（`0x1_C0000000~0x1_C3FFFFFF`）之外，属于 `linux_mem` 范围，靠 `shmem` 区域的 `0x1f` 获得双方访问权。以地址为准，不要以注释为准。

### 5.6 RT-Smart 侧的内存边界

　　RT-Smart 自己的内存边界在 `rt-thread/bsp/spacemit/driver/board.h`：

```c
#define KERNEL_VADDR_START  0xffffffc000000000
#define RT_HW_HEAP_BEGIN    (&__bss_end)
#define RT_HW_HEAP_END      (KERNEL_VADDR_START + 56MB)
#define RT_HW_PAGE_START    RT_HW_HEAP_END
#define RT_HW_PAGE_END      (RT_HW_PAGE_START + 8MB)
```

　　堆 56 MiB + 页区 8 MiB = **64 MiB，正好等于 `rtthread_mem` 的 `order = 0x1a`**。这三个数字（域 order、RT 堆+页配置、ITS 的 `load`）改动时必须同步。

　　链接脚本 `link_smart.lds` 里 `MEMORY { SRAM : ORIGIN = __VIRT_BASE, LENGTH = 512M }` 中的 512M 只是虚拟地址空间预留，不是物理上限——物理上限由 PMP 域约束在 64 MiB。物理-虚拟偏移 `PV_OFFSET` 在启动时由 `rt_hw_mem_setup_early()` 动态算出。

---

## 6. 外设隔离配置

### 6.1 隔离手段的层次

　　K3 的外设隔离分三个层次，客户按需求选择：

| 层次 | 手段 | 隔离强度 | 适用 |
|---|---|---|---|
| 1. 硬件域（PMP） | 拆 `mmio` region，按域给 `0x1f` / `0x0` | 强（越权直接 fault） | 需要真正隔离的外设 |
| 2. 软件归属 | 两侧 DTS 的 `status` 互斥 | 弱（靠约定，无硬件保护） | 绝大多数外设 |
| 3. 共享代理 | clock/reset proxy、GPIO M 模式转发 | — | 双方都要用同一控制器时 |

### 6.2 默认配置：整个低 4G 共用

　　当前配置里，`mmio` 区域（base `0x0`，order `0x20`，覆盖全部低 4 GiB 外设）在两个域都是 `0x1f`，含义是：

- **RT-Smart 与 Linux 都可以读写低 4G 的任意外设寄存器**；
- 但**双方都没有执行权限**（`0x1f` 不含 SU_X）。

　　也就是说，当前的隔离**只在内存层面是硬的**，外设层面靠"谁的 DTS 里 `status = "okay"`"来划分。这带来一个直接后果：

> **串口无法通过域权限做到独占。** `uart0@0xd4017000` 落在 `mmio` 范围内，两侧都是 `0x1f`。若客户希望 RT 用 uart0、Linux 用 uart1，必须做第 6.3 节的区域拆分。

### 6.3 拆分外设区域做硬隔离

　　以"uart0 只给 RT-Smart，Linux 不可访问"为例：

　　**第一步**，在 `opensbi-domains` 下新增两条精细区域（注意：必须从 `mmio` 大区域里"挖"出来，靠小区域覆盖大区域的规则生效）：

```dts
uart0_reg: uart0-reg {
    base  = <0x0 0xd4017000>;
    order = <0xc>;                  /* 4 KiB */
};
```

　　**第二步**，在两个域的 `regions` 里追加，权限一正一反：

```dts
rtthread_domain: rtthread-domain {
    regions = <&mmio        0x1f
               &uart0_reg   0x1f      /* RT：可读写 */
               ...>;
};

linux_domain: linux-domain {
    regions = <&mmio        0x1f
               &uart0_reg   0x0       /* Linux：禁止 */
               ...>;
};
```

　　**第三步**，在 Linux DTS 里把该节点关掉，避免 Linux 驱动去碰它产生 fault：

```dts
&uart0 { status = "disabled"; };
```

> **PMP 条目限制（重要）**：每条 region 消耗一个 PMP 条目，条目数由硬件 `pmp_count` 决定。`sbi_hart.c` 中的循环是：
> ```c
> if (pmp_count <= pmp_idx) break;
> ```
> **超出后剩余的 region 会被静默丢弃，不报错**——表现为"某个外设莫名其妙能越权访问"。此外，region 的 `order` 若小于 PMP 粒度（通常 4 KiB，`order = 0xc`），该条也会被静默跳过。
>
> 实践建议：把相邻外设合并成较大区域（如整个 UART 控制器块用 `order = 0x10`），控制精细区域总数在 4 条以内。

### 6.4 中断隔离

　　中断相关的特殊配置：

```dts
&maplic {
    riscv,delegate = <&saplic 1 57  &saplic 59 512>;
};

&gpio {
    interrupt-parent = <&maplic>;
    spacemit,pinctrl = <&pinctrl>;
};
```

- `maplic`（M 模式 APLIC）通过 `riscv,delegate` 把中断源 1–57、59–512 **委托给 `saplic`**（S 模式 APLIC）。未委托的源 58 保留在 M 模式，由 OpenSBI 处理。
- 中断最终通过 `simsic`（IMSIC）以 MSI 形式投递。

　　Linux 侧对应的 GPIO 配置（`k3-com260_fix-amp.dts`）：

```dts
&gpio {
    /* 走 M 模式托管的中断路由 + MSI parent */
    /delete-property/ interrupts;
    /delete-property/ interrupt-parent;
    msi-parent = <&simsic>;
    spacemit,m-mode-gpio-dispatcher;
};
```

　　含义：GPIO 中断不再直接连到 APLIC 的某条线（那会与 RT 侧争用），而是经 **SBI 扩展由 M 模式统一转发**给对应的核。

### 6.5 时钟 / 复位代理

　　AP 共享同一套 MPMU/APBC/APMU 时钟与复位寄存器。如果 RT-Smart 与 Linux 各自直写 CRU，会互相破坏。因此 AMP 配置强制启用代理：

```dts
&spacemit_clock_proxy { status = "okay"; };
&spacemit_reset_proxy { status = "okay"; };
```

　　这两个节点在 `k3.dtsi` 里默认 `disabled`，AMP 场景必须 `okay`。

　　工作机制：RT-Smart 侧通过 RPMsg（service 名 `spacemit-clock` / `spacemit-reset`）向 Linux 侧发送时钟/复位请求，由 Linux 的 CRU 驱动统一仲裁后执行，RT 侧不直写硬件 CRU 寄存器。

> **运行时注意事项**：RT-Smart 的驱动在解析 clock/reset 引用时依赖这个代理。若 Linux 侧尚未启动完成，代理应答会超时，驱动需要具备重试能力。调试时若看到 RT 侧外设初始化超时，先确认 Linux 已经 boot 完成、proxy 服务已就绪。

　　对应内核配置（`k3_defconfig` 已默认开启）：

```
CONFIG_SPACEMIT_CLOCK_PROXY_RPMSG=y
CONFIG_SPACEMIT_RESET_PROXY_RPMSG=y
```

### 6.6 平台保留区域

　　平台在冷启动时会往 root 域强制加入若干保留区域，权限为 `ENF_PERMISSIONS`（`PMP_L`，连 M 模式也拒绝）：

| 区域 | 地址 | 大小 |
|---|---|---|
| 运行空间 0 | `0x1_00200000` | 4 MiB |
| 运行空间 1 | `0x1_00800000` | 4 MiB |
| 固件设备树 | `0x1_00D00000` | 1 MiB |
| 寄存器保护区 | `0xd4282000` | 4 KiB |

　　这些区域由 bootloader 与平台固件占用，RT 域与 Linux 域都不可访问。客户不要把 RT 的内存区或外设区规划到这些地址上，否则会在访问时直接触发 fault。

---

## 7. 核间通信（RPMsg）

### 7.1 通道参数

| 参数 | 值 | 定义处 |
|---|---|---|
| 通道名 | `rpmsg-k3` | `rt-thread/bsp/spacemit/ports/drv_openamp.c` |
| 最大负载 | 496 字节/包 | 同上 |
| 描述符数 | 16 / vring | 同上 |
| vring 对齐 | 4 KiB | 同上 |
| vring 数量 | 2（notifyid 0 / 1） | 同上 |
| mailbox 通道 | `vq0`、`vq1` | Linux `mbox-names` |
| RT 侧 compatible | `spacemit,rtt-amp` | `k3-rtthread.dts` |
| Linux 侧 compatible | `spacemit,k3-rproc` | `k3-com260_fix-amp.dts` |

　　`memory-region` 的解析是**按位置**的，顺序不能乱：

| 索引 | 含义 |
|---|---|
| `[0]` | rsc_table |
| `[1]` | vring0 |
| `[2]` | vring1 |
| `[3]` | shbuf（数据缓冲） |

### 7.2 启动时序（关键行为）

　　RT-Smart 在 `rt_hw_board_init()` 中做了一件特殊的事：

```c
if (k3_openamp_early_init_from_dts("rtt-amp") == RT_EOK) {
    rt_kprintf("OpenAMP early init done\n");
    wait_for_linux_driver_ready();     /* 忙等，等 Linux 置 DRIVER_OK */
}
rt_hw_interrupt_init();
rt_pic_init();
```

　　`wait_for_linux_driver_ready()` **在中断初始化之前忙等**资源表偏移 44 处的 virtio `status` 字节变成 `DRIVER_OK`（即 Linux 的 remoteproc 驱动完成 probe）。

　　**这带来一个必知的行为特征**：

> **如果 Linux 不启动（或启动失败），RT-Smart 会停在 `Waiting for Linux virtio driver ready...` 这一行不动。** 这不是死机，是设计上的同步点——目的是避免 RT 先使能 APLIC 中断、Linux 后注册处理函数造成的中断竞争。

　　调试建议：若要单独验证 RT-Smart，可临时注释掉该等待，或让 Linux 先启动。

### 7.3 Linux 侧是"attach 型"驱动

　　`spacemit_rproc_start()` 是空实现：

```c
/* Do nothing: has been latched from spl */
```

　　`spacemit_rproc_stop()` 同样为空（`/* TODO */`）。

　　含义：

- Linux **不负责启动 RT-Smart**，从核生命周期由 SPL/OpenSBI 掌控；
- `echo stop > /sys/class/remoteproc/remoteproc0/state` **不会真正停掉 RT-Smart 的核**；
- `firmware` 属性对本驱动基本无用（不加载固件）；
- 驱动的实际工作是：解析 `memory-region` → 建立 vdev → 提供 mailbox 通知通道。

### 7.4 资源表的读写方式

　　资源表位于 `no-map` 的 DDR 区域，必须用 `ioremap` 映射后访问。RISC-V 上 device memory 不能用普通的 `memcpy` / 直接解引用（会触发非对齐或访问权限异常），因此驱动中：

- 读取：`memcpy_fromio()` 拷到 kmalloc 缓冲后再解析；
- 写入：`memcpy_toio()`；
- 大小限制：`RSC_TABLE_MAX_SIZE = 64 KiB`。

　　**客户自定义资源表时，必须保证 `memory-region` 区域带 `no-map`**，否则 ioremap 失败。

### 7.5 用户态使用

　　本方案使用 attach 型驱动，Linux 不控制 RT-Smart 的核生命周期，remoteproc 的 `start`/`stop` 命令**对 RT-Smart 本身没有实际效果**（`spacemit_rproc_start/stop()` 均为空实现）。以下是实际可用的接口。

**查看 RT-Smart 状态**

```bash
cat /sys/class/remoteproc/remoteproc0/state   # 应显示 "attached"
cat /sys/class/remoteproc/remoteproc0/name
```

**rpmsg 通信**

Linux 侧通过 rpmsg 字符设备与 RT-Smart 通信（需内核开启 `CONFIG_RPMSG_CHAR`）：

```bash
ls /dev/rpmsg*          # 应出现 /dev/rpmsg_ctrl0 和 /dev/rpmsg0
```

通过 `ioctl(RPMSG_CREATE_EPT_IOCTL)` 对 `/dev/rpmsg_ctrl0` 创建端点，得到 `/dev/rpmsgX`，之后对该设备 `read`/`write` 即可与 RT 侧对应端点通信。

> `echo start > /sys/class/remoteproc/remoteproc0/state`、`echo start > /dev/remoteproc0`（需 `CONFIG_REMOTEPROC_CDEV`）以及 TTY 形式（`CONFIG_RPMSG_TTY`）**在本方案中均不适用**：前者只影响 host 侧的 vdev 附着状态，后两者依赖内核配置且不是本方案默认使用的接口。

---

## 8. 客户参数配置方式

### 8.1 快速对照表

| 想改什么 | 改哪个文件 | 改哪个属性/变量 | 同步修改 |
|---|---|---|---|
| 启用 AMP 产品形态 | TLV 产品名 | 以 `-amp` 结尾 | 见 8.2 |
| RT 分几个核 | `uboot-2022.10/arch/riscv/dts/k3-com260_fix-amp.dts` | `rtthread-domain` 的 `possible-harts` | `&cpu_N` 的 `opensbi-domain`；RT 的 `RT_CPUS_NR` |
| Linux 分几个核 | 同上 | `linux-domain` 的 `possible-harts` | 同上 |
| RT 内存大小 | 同上 | `rtthread-mem` 的 `order` | `rtthread.its` 的 `load`；`board.h` 的堆/页边界 |
| 共享内存大小/地址 | 同上 | `shmem` 的 `base` / `order` | Linux DTS 的 `rtt0_amp_shared`；RT DTS 的 `memory-region` |
| Linux 内存大小 | **不用改** | — | OpenSBI 按 `/memory` 自动重算 |
| 外设归谁 | 两侧 DTS | `status` 互斥；硬隔离需拆 `mmio` region | 见 6.3 |
| RT 镜像加载偏移 | U-Boot 环境变量 | `rtthread_offset` | 分区表 `rtthread` 分区 offset |
| 串口参数 | `devices/k3/common/env_k3.txt` | `console=`、`earlycon=` | — |
| 内核启动参数 | 同上 + `k3.env` | `commonargs` | — |
| 分区布局 | `devices/k3/common/flash_config/partition_*_amp.json` | — | `rtthread_offset`、打包脚本 |

### 8.2 AMP 产品形态开关

　　这是客户最容易忽略、也最关键的一个开关。`uboot-2022.10/board/spacemit/k3/k3.c`：

```c
bool board_is_amp(void)
{
    char name[64] = {0};
    if (get_tlvinfo(TLV_CODE_PRODUCT_NAME, (u8 *)name, sizeof(name) - 1) <= 0)
        strlcpy(name, DEFAULT_PRODUCT_NAME, sizeof(name));
    len = strlen(name);
    return len >= 4 && !strcmp(name + len - 4, "-amp");
}

const char *flash_config_file_name(void)
{
    return board_is_amp() ? FLASH_CONFIG_FILE_NAME_AMP : FLASH_CONFIG_FILE_NAME;
}
```

　　判断依据：**TLV 中的产品名字符串是否以 `-amp` 结尾**。

- 是 → 使用 `partition_*_amp.json` 分区表；
- 否 → 使用普通分区表，**`rtthread` 分区不存在，AMP 无法工作**。

　　烧写前务必确认产品名。这个值通常由工厂烧写工具写入 TLV 区域，量产时由产线配置。

### 8.3 SPL 侧的 AMP 触发条件

　　`spl_extra_fit.c` 中，RT 镜像的加载有两个条件（`~:1160`）：

```c
if (spl_boot_list[0] != BOOT_DEVICE_BOARD &&
    spl_image->fdt_addr &&
    fdt_path_offset(spl_image->fdt_addr,
                    "/chosen/opensbi-domains/rtthread-domain") >= 0 &&
    ...)
```

1. **DTB 中存在 `/chosen/opensbi-domains/rtthread-domain` 节点**——即选中的 DTB 必须是 `k3-com260_fix-amp.dtb`；
2. 加载失败会 `hang()` 并打印 `AMP: RT FIT load failed`。

　　加载偏移（`spl_load_amp_rt()`）：

```c
case BOOT_DEVICE_NOR:   offset ?: 0x600000;   /* 6144K，见 partition_8M_amp.json */
case BOOT_DEVICE_MMC1/2: offset ?: 0xc00000;  /* 12M，见 partition_universal_amp.json */
case BOOT_DEVICE_UFS:   offset ?: 0xc00000;
```

　　成功时打印 `AMP: RT-Smart loaded`。

　　**注意**：加载 RT 镜像的是 SPL，不是 U-Boot proper。烧到介质中的场景，RT-Smart 使用 `rt-thread/rtthread.its` 打包成独立的 `rtthread.itb`，落在独立的 `rtthread` 分区里，由 SPL 按 `rtthread_offset` 单独读取；`u-boot.itb` 里并不包含 RT-Smart。

### 8.4 内存参数修改示例

　　**需求：把 RT 私有内存从 64 MiB 扩到 128 MiB。**

1. `uboot-2022.10/arch/riscv/dts/k3-com260_fix-amp.dts`：

   ```dts
   rtthread_mem: rtthread-mem {
       base  = <0x1 0xc0000000>;
       order = <0x1b>;              /* 2^27 = 128 MiB（原 0x1a = 64 MiB） */
   };
   ```

2. 确认不与 `shmem` 冲突：`shmem` 在 `0x1_C7000000`，而 128 MiB 窗口覆盖 `0x1_C0000000 ~ 0x1_C7FFFFFF`，**正好包含 shmem 那 16 MiB**。因为 shmem 的 order 更小（`0x18` < `0x1b`），按 5.3 的规则 shmem 优先，两侧仍可访问——但共享窗口此时位于 RT 私有区内，**Linux 访问它靠的是 shmem 的 `0x1f` 授权，语义上变得不清晰**。更规范的做法是把 shmem 搬到 RT 窗口之外，例如 `0x1_C8000000`。

3. `output/rtthread.its`：`load`/`entry` 保持不变（RT 起始地址没变），但若镜像变大需确认仍 ≤ 1 MiB。

4. RT 侧 `board.h`：`RT_HW_HEAP_END` 的 56MB 与页区 8MB 需按新容量调整（总和应等于新窗口大小）。

5. Linux 侧 `k3-com260_fix-amp.dts` —— 这里有两类内存，处理方式**完全不同**：

   **（a）RT 私有区 `rtthread-mem`：无需手改。** 若 RT 窗口仍落在 `linux_mem` 内，`spacemit_k3_fdt_fixup()` 会自动往 Linux DTB 注入 `/reserved-memory/rtthread-mem@<addr>` 的 `no-map` 节点。这依赖 U-Boot DTS 里节点名严格为 `rtthread-mem`。

   **（b）共享区 `shmem`：必须在 Linux DTS 里显式 reserved，OpenSBI 不会替你注入。** `spacemit_k3_fdt_fixup()` 只处理 `rtthread-mem` 一个节点，不读 `shmem`。若 Linux DTS 没有对应的 `no-map` 保留区，内核会把这 16 MiB 当作普通可用内存分配出去，与 RT 侧的共用缓冲区互相踩踏。当前 Linux DTS 里已有：

   ```dts
   reserved-memory {
       rtt0_amp_shared: rtt0_amp_shared@1c7000000 {
           reg = <0x1 0xc7000000  0x0 0x1000000>;
           no-map;
       };
   };
   ```

   搬移或调整 shmem 时，`base`、`reg` 必须与 U-Boot DTS 的 `shmem` 节点逐字对齐，改一处就要改另一处。`rtt0_amp_rsc_table`、`rtt0_amp_vdev0vring0/1`、`rtt0_amp_vdev0buffer` 这几个子区同样落在共享窗口内，一并核对。

---

## 9. 烧写与部署

### 9.1 编译产物

　　`make envconfig` 选择 `spacemit_k3_defconfig` 并编译完成后，产物位于 `./output/k3/images/`：

| 文件 | 格式 | 用途 |
|---|---|---|
| `Buildroot-K3-<时间戳>.zip` | Titan 刷机包 | 板载存储（eMMC/UFS/SPI NOR）烧写 |
| `Buildroot-K3-<时间戳>-sdcard.img` | GPT 完整镜像 | sdcard 启动 |

### 9.2 烧写板载存储

　　按住 **FEL + RST** 键进入刷机模式，使用 **Titan Flasher** 工具选择 `.zip` 文件烧写即可。支持 eMMC、UFS、SPI NOR 三种介质，工具会自动按分区表下发各镜像。

### 9.3 卡启动

```bash
# dd 方式
sudo dd if=Buildroot-K3-<时间戳>-sdcard.img of=/dev/sdX bs=4M status=progress
sync
```

　　也可用 Balena Etcher 或 Titan Flasher 写卡，插卡即可启动。

### 9.4 烧写后的快速确认

| 检查点 | 期望输出 |
|---|---|
| SPL 阶段串口 | `AMP: RT-Smart loaded` |
| OpenSBI 阶段 | `spacemit_k3_fixup: updated linux-mem base=..., order=...` |
| RT-Smart 启动 | `OpenAMP early init done` → `Waiting for Linux virtio driver ready...` |
| Linux 起来后 | `Linux virtio driver ready (status=0x07)` |
| RT 堆信息 | `heap: [0x... - 0x...]`，范围应在 64 MiB 窗口内 |

---

## 10. 排错指南

| 现象 | 可能原因 | 排查方法 |
|---|---|---|
| 串口只有 BootROM 输出 | FSBL/bootinfo 损坏或分区错位 | 确认 `board_is_amp()` 为真、分区表为 `*_amp.json` |
| 打印 `AMP: RT FIT load failed` 后挂死 | `rtthread.itb` 不在 `rtthread_offset`，或 DTB 无 `rtthread-domain` 节点 | 核对分区偏移；`fdtdump` 检查 DTB |
| RT 停在 `Waiting for Linux virtio driver ready...` | Linux 未启动或 `k3-rproc` 未 probe | 检查 Linux 串口；`cat /sys/class/remoteproc/remoteproc0/state` |
| Linux 崩溃在保护区访问 | 域权限配置错误 | 检查对应地址所在 region 与掩码 |
| 某外设"莫名其妙能越权访问" | PMP 条目超限，后面的 region 被静默丢弃 | 减少精细 region 数量 |
| RT 侧时钟/复位初始化超时 | clock proxy 未就绪 | 确认 Linux 侧 `spacemit_clock_proxy` 为 `okay` 且已 boot 完成 |
| `make rtthread` 报 ITB 超限 | 镜像 > 1 MiB | 关闭调试符号、裁剪组件 |
| Linux 只能看到 12 个核 | **正常**，域外核 Linux 不可见 | 如需更多核，改 `possible-harts` |
| `echo stop` 后 RT 仍在运行 | **正常**，attach 型驱动不控制从核 | 无（设计如此） |

---

## 11. 已知限制与注意事项

1. **内存区域大小只由 `order` 决定**：`spacemit,domain,memregion` 没有独立的大小属性，`[base, base + 2^order - 1]` 就是全部语义。改大小必须改 `order`，并保证 `base` 仍按 `2^order` 对齐。

2. **PMP 条目超限静默失败**：`sbi_hart.c` 中 `if (pmp_count <= pmp_idx) break;` 直接跳出循环，不打印任何错误。region 数量是硬约束。

3. **`rtthread.itb` ≤ 1 MiB**：由分区大小决定，构建脚本强制校验。

4. **外设隔离默认是软的**：`mmio` 整块 4 GiB 在两侧都是 `0x1f`，当前外设归属靠 DTS `status` 约定。需要硬隔离必须拆分 region。

5. **串口不能靠域权限独占**：`uart0` 在 `mmio` 范围内，双方都可访问。

6. **AMP 不复用休眠快照机制**：`k3-rproc.c` 中 hibernation 初始化显式排除了 `rtt_amp_rproc` 节点。AMP 场景下的 suspend/resume 行为与普通多核场景不同，不能混用文档。

8. **Linux 侧 `next-addr` 的语义是 U-Boot 入口**（`0x1_02000000`），不是 Linux 内核入口。Linux 由 U-Boot 再引导。

---

## 附录 A：关键文件清单

| 路径 | 作用 |
|---|---|
| `buildroot-ext/configs/spacemit_k3_defconfig` | Buildroot 方案配置（`make envconfig` 时选择） |
| `Makefile` | 构建入口（`make envconfig` / `make linux-rebuild` 等） |
| `uboot-2022.10/arch/riscv/dts/k3-com260_fix-amp.dts` | **隔离模型定义**（域、内存、核、外设授权） |
| `uboot-2022.10/board/spacemit/k3/k3.c` | `board_is_amp()` 产品名开关 |
| `uboot-2022.10/board/spacemit/k3/spl_extra_fit.c` | `spl_load_amp_rt()` RT 镜像加载 |
| `uboot-2022.10/include/configs/k3.h` | `rtthread_offset` 等环境默认值 |
| `opensbi/lib/utils/fdt/fdt_domain.c` | DTS 域解析 |
| `opensbi/lib/sbi/sbi_domain.c` | 域校验、地址检查、HSM 启动 |
| `opensbi/lib/sbi/sbi_hart.c` | PMP 条目录入 |
| `opensbi/platform/generic/spacemit/spacemit_k3.c` | linux-mem 重算、reserved-memory 注入 |
| `linux-6.18/arch/riscv/boot/dts/spacemit/k3-com260_fix-amp.dts` | Linux 侧 AMP 设备树 |
| `linux-6.18/drivers/remoteproc/k3-rproc.c` | Linux remoteproc 驱动 |
| `rt-thread/bsp/spacemit/rtconfig.h` | `RT_CPUS_NR` 等 RT 配置 |
| `rt-thread/bsp/spacemit/driver/board.h` | RT 堆/页内存边界 |
| `rt-thread/bsp/spacemit/board/k3/k3-rtthread.dts` | RT 侧设备树 |
| `rt-thread/bsp/spacemit/ports/drv_openamp.c` | RPMsg 通道实现 |
| `devices/k3/common/flash_config/partition_*_amp.json` | AMP 分区表 |
| `devices/k3/common/env_k3.txt` | U-Boot 运行环境变量 |

## 附录 B：地址速查

| 项目 | 地址 | 说明 |
|---|---|---|
| DDR 起始 | `0x1_02000000` | `/memory` 节点，大小 `0x1_FE000000` |
| DDR 结束 | `0x2_FFFF_FFFF` | |
| RT-Smart 镜像 / 入口 | `0x1_C0000000` | ITS `load` = `entry` |
| RT 私有内存窗口 | `0x1_C0000000 ~ 0x1_C3FFFFFF` | 64 MiB，order `0x1a` |
| 共享窗口 | `0x1_C7000000 ~ 0x1_C7FFFFFF` | 16 MiB，order `0x18` |
| rsc_table | `0x1_C7000000` | 4 KiB |
| vdev0buffer | `0x1_C7001000` | 1020 KiB |
| vring0 | `0xC0865000` | 12 KiB |
| vring1 | `0xC0862000` | 12 KiB |
| mailbox0 | `0xCAC90000` | Linux IRQ 211，RT IRQ 210 |
| uart0 | `0xD4017000` | IRQ 251 |
| OpenSBI | `0x1_00000000` | `fw_dynamic` |
| U-Boot | `0x1_02000000` | SPL 加载，OpenSBI 跳转 |
| SPL | `0xC0801000` | |
| FSBL | `0xC0800000` | |
| 固件运行空间 0 / 1 | `0x1_00200000` / `0x1_00800000` | PMP_L 保护（见 6.6）|

---

**日期：2026/10/31**
