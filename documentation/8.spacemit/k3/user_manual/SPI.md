# SPI

本文介绍 SpacemiT K3 小核端（RT-Thread / RT-Smart）SPI 控制器的配置、应用接口和测试方法。

文中的路径均相对于 RT-Thread 仓库根目录。示例使用 `spi0` 总线和外接 SPI NOR Flash。

## 总体架构

RT-Thread 的 SPI 驱动体系属于 I/O 设备管理框架的一部分，主要由以下三个部分组成：

1. **I/O 设备管理层与 SPI 框架层**：由 RT-Thread 框架提供，包含 SPI 总线设备（`struct rt_spi_bus`）和 SPI 外设（`struct rt_spi_device`）的抽象。负责总线和设备管理、访问互斥，并向应用或外设驱动提供统一的 API，如 `rt_spi_configure()`、`rt_spi_transfer()` 和 `rt_spi_send_then_recv()`。

2. **SPI 控制器驱动（BSP 驱动）**：K3 SPI 硬件控制器的底层实现，位于 `bsp/spacemit/driver/spi/spi-k1.c`。通过实现 SPI 框架要求的 `configure`、`xfer` 接口，完成总线参数配置、片选控制、FIFO 数据收发和中断处理，屏蔽具体控制器的硬件差异。

3. **SPI 外设驱动**：面向挂载在 SPI 总线上的具体器件，如 SPI NOR Flash、SPI 传感器等。负责器件命令、寄存器和数据格式等协议处理，通过 SPI 框架完成底层通信，不直接操作 SPI 控制器寄存器。

典型调用关系为“应用程序 → SPI 外设驱动 → SPI 框架 → SPI 控制器驱动 → 硬件”。应用也可以像 `spi_test` 一样直接调用 SPI API，自行实现外设协议，而不经过独立的外设驱动。

![](assets/spi_framework.png)

## 模块介绍

SPI（Serial Peripheral Interface）是一种同步串行通信接口。主设备提供 SCK 时钟，并通过片选信号选择外设；MOSI 和 MISO 分别用于发送和接收数据。

本文介绍普通四线、单数据线（x1）SPI 主机用法，不涉及 Dual/Quad SPI。驱动保留主机 PIO、主机 DMA 和从机 PIO 路径；当前硬件验证覆盖主机 PIO，从机和 DMA 路径尚未完成硬件验证。

### 功能介绍

SPI 软件主要由以下部分组成：

- **SPI 框架层**：由 RT-Thread 提供，使用 `struct rt_spi_bus` 表示总线，使用 `struct rt_spi_device` 表示挂载在总线上的外设，并提供统一的配置和传输 API。
- **SPI 控制器驱动**：负责配置 K3 SPI 控制器、管理片选、处理中断以及完成 FIFO 或 DMA 数据传输。
- **SPI 外设驱动和应用**：根据具体外设协议组织命令和数据，例如 SPI NOR Flash 的读 ID、擦除和页编程操作。

控制器驱动仅提供 SPI 传输能力，不等同于已经提供 SPI NOR、SPI NAND 或传感器的完整设备驱动。本文的 `spi_test` 是针对标准 SPI NOR 的验证工具。

### 源码结构介绍

| 路径 | 说明 |
| :--- | :--- |
| `bsp/spacemit/driver/spi/spi-k1.c` | K1/K3 SPI 控制器驱动 |
| `bsp/spacemit/driver/spi/spi_test.c` | SPI NOR MSH 测试命令 |
| `bsp/spacemit/driver/spi/SConscript` | 驱动和可选测试程序的构建规则 |
| `bsp/spacemit/driver/Kconfig` | BSP 配置项 |
| `bsp/spacemit/board/k3/k3-rtthread.dts` | SPI 控制器节点、时钟、复位和中断配置 |
| `bsp/spacemit/board/k3/k3-pinctrl.dtsi` | SPI 引脚复用组 |
| `components/drivers/spi/` | RT-Thread SPI 框架实现 |
| `components/drivers/include/drivers/dev_spi.h` | SPI 数据结构和 API 声明 |

## 关键特性

### 特性

| 特性     | 特性说明                                       |
| :------- | :--------------------------------------------- |
| 通信协议 | 支持 SSP/SPI/MicroWire/PSP 协议                |
| 通信频率 | 最高频率支持 52Mbps, 最低频率支持 800Kbps      |
| 通信倍数 | x1                                             |
| 支持外设 | 支持 SPI-NOR 和 SPI-NAND 闪存、各类 SPI 传感器 |

### 性能参数

- **通信频率**
通讯频率只支持 51.2M / 25.6M / 12.8M / 6.4M / 3.2M / 1.6M / 800k

- **通信倍速**
SPI 通信倍速支持 x1 模式。

**测试方法：** 使用示波器或逻辑分析仪检测 SCK 信号频率。

## 配置介绍

配置包括驱动使能、设备树和 AMP 资源分配。

### CONFIG 配置

通过 `./build.sh menuconfig` 配置。当前 BSP 的菜单项位于：

```text
SpacemiT K3 BSP drivers
    [*] Enable K1/K3 SPI controller
    [*] Enable SPI NOR shell test command
```

| 配置项 | 说明 |
| :--- | :--- |
| `BSP_USING_SPI` | 使能控制器驱动，默认关闭 |
| `RT_USING_SPI` | SPI 框架，由 `BSP_USING_SPI` 自动选择 |
| `BSP_USING_PINCTRL` | K3 pinctrl，由 `BSP_USING_SPI` 自动选择 |
| `RT_USING_DMA` | DMA 框架；当前驱动包含 DMA API 调用，需要保留启用，板级 defconfig 已启用 |
| `BSP_SPI_TEST` | 使能 `spi_test`，默认关闭，依赖 SPI、FINSH 和 MSH |

`BSP_USING_SPI` 还依赖 `RT_USING_OFW`、`RT_USING_DM`、`RT_USING_PIC`、`BSP_USING_SPACEMIT_CRU_PROXY` 和 `BSP_USING_OPENAMP`。时钟/复位代理需要 `RT_USING_CLK`、`RT_USING_RESET`。

测试配置示例：

```text
CONFIG_BSP_USING_SPI=y
CONFIG_RT_USING_DMA=y
CONFIG_RT_USING_FINSH=y
CONFIG_FINSH_USING_MSH=y
CONFIG_BSP_SPI_TEST=y
```

启用 DMA 框架不代表 SPI 实际使用 DMA。当前板级 SPI 节点没有配置 `dmas`，默认使用中断 PIO；不能照搬其他 BSP 的 `BSP_USING_DMA` 配置项。

### DTS 配置

#### 控制器与总线名称

当前 `k3-rtthread.dts` 定义了以下节点，默认均为 `disabled`：

| 节点 | 寄存器基地址 | APLIC 中断源编号 | 总线名称 |
| :--- | :--- | :--- | :--- |
| `spi0` | `0xd4040000` | 283 | `spi0` |
| `spi1` | `0xd4040800` | 282 | `spi1` |
| `spi2` | `0xf0613000` | 54 | `spi2` |
| `spi3` | `0xd401c000` | 55 | `spi3` |

总线名称由设备树 `aliases` 中的 `spiN` 决定。这里的硬件中断源编号与运行时日志中的系统 IRQ 编号不是同一个概念。

#### pinctrl

根据开发板原理图选择 `k3-pinctrl.dtsi` 中的引脚组。以 `ssp0_2_cfg` 为例：

| Pad | 功能 |
| :--- | :--- |
| 104 | SPI0 TX / MOSI |
| 105 | SPI0 RX / MISO |
| 106 | SPI0 SCK |
| 107 | SPI0 FRM / CS |

#### 配置示例

在板级 DTS 中启用已定义的控制器并选择引脚：

```dts
ssp0-2-cfg {
    ssp0-0-pins {
        power-source = <1800>;
    };
    ssp0-1-pins {
        power-source = <1800>;
    };
};

&spi0 {
    pinctrl-names = "default";
    pinctrl-0 = <&ssp0_2_cfg>;
    spi-max-frequency = <51200000>;
    status = "okay";
};
```

基础节点已经定义了 `compatible`、`reg`、`interrupts`、`clocks` 和 `resets`。其中：

- `compatible` 为 `"spacemit,k3-spi"`，驱动也匹配 `"spacemit,k1-spi"`。
- `clock-names` 为 `"core", "bus"`，通过 `proxy_apbc` 或 `proxy_apbc2` 引用 Linux 代理时钟。
- `interrupts` 第二个 cell 为 `4`，表示高电平触发。
- `spi-max-frequency` 是控制器频率上限，具体传输频率仍由应用配置。

## 示例使用

### API 介绍

应用包含 `<rtthread.h>` 和 `<rtdevice.h>`，使用标准 SPI API：

```c
rt_device_t rt_device_find(const char *name);

rt_err_t rt_spi_bus_attach_device(struct rt_spi_device *device,
                                 const char *name,
                                 const char *bus_name,
                                 void *user_data);

rt_err_t rt_spi_configure(struct rt_spi_device *device,
                         struct rt_spi_configuration *cfg);

rt_ssize_t rt_spi_transfer(struct rt_spi_device *device,
                          const void *send_buf,
                          void *recv_buf,
                          rt_size_t length);

rt_err_t rt_spi_send_then_recv(struct rt_spi_device *device,
                              const void *send_buf,
                              rt_size_t send_length,
                              void *recv_buf,
                              rt_size_t recv_length);

rt_err_t rt_spi_send_then_send(struct rt_spi_device *device,
                              const void *send_buf1,
                              rt_size_t send_length1,
                              const void *send_buf2,
                              rt_size_t send_length2);
```

`rt_device_find("spi0")` 查找到的是总线，不是可直接传给传输 API 的外设。应用需要先挂载或查找一个 `struct rt_spi_device`。

`rt_spi_transfer()` 返回实际传输字节数或负错误码，必须与请求长度比较；`rt_spi_send_then_recv()` 和 `rt_spi_send_then_send()` 返回 `RT_EOK` 或错误码。后两者在命令和数据阶段之间保持片选有效，适用于 NOR 读命令和页编程。

### 应用开发

完整参考实现见 `bsp/spacemit/driver/spi/spi_test.c`。主要步骤为：

1. 查找 `spi0` 总线，挂载 SPI 外设，使用唯一设备名称，且外设结构体生命周期必须覆盖所有传输。
2. 设置模式、字宽和频率，例如 `RT_SPI_MSB | RT_SPI_MODE_0`、8 bit、1 MHz。
3. 调用传输接口，并检查返回值。
4. 对 NOR 的写使能、擦除、等待就绪、编程等多条命令，用 `rt_spi_take_bus()` / `rt_spi_release_bus()` 保证完整事务不被其他客户端插入。
5. 不再使用临时外设时，通过 `rt_spi_bus_detach_device()` 注销；注销成功后才能释放外设结构体。

本仓库的 `rt_spi_configure()` 可能返回 `-RT_EBUSY`，表示当前设备不是总线 owner，配置延迟到取得总线时应用。不能简单将其视为配置成功：后续 `rt_spi_take_bus()` 或传输返回值仍需检查。测试程序已有完整处理示例。

对于大于 8 bit 的字宽，传输长度仍以字节为单位：9～16 bit 使用 2 字节存储，17～32 bit 使用 4 字节存储，长度应按对应存储宽度对齐。

## Debug 介绍

### MSH 命令行

使用 `list_device` 检查总线是否注册：

```text
msh /> list_device
device           type         ref count
-------- -------------------- ----------
spi0             SPI Bus      0
```

以上仅展示相关条目，实际输出还会包含其他设备。总线存在不代表时钟代理、接线和外设通信已经正常。

`spi_test` 执行期间会临时挂载名为 `spitst` 的 SPI 设备，正常退出后注销；不要将其当作永久注册的 Flash 设备。

可使用 `pinctrl_dump 104 4` 查看示例引脚组的配置，并使用示波器检查 CS、SCK、MOSI 和 MISO。

## 测试介绍

### 测试前提与风险

启用 `BSP_SPI_TEST`，将标准 SPI NOR 接到目标总线的原生片选。测试使用 **Mode 0、8 bit、MSB first**，默认频率为 **1 MHz**。

除 JEDEC ID 查询外，读写测试要求 Flash 容量符合 JEDEC 容量字段，并在 64 KiB～16 MiB 范围内；使用标准 3 字节地址。写入和擦除还要求支持 `0x20` 的 4 KiB 扇区擦除、`0x02` 的 256 字节页编程，以及标准状态寄存器和写使能命令。不能直接用于 SPI NAND 或需要 4 字节寻址的器件。

**`write`、`erase`、`rw`、`sweep` 和 `stress` 会改变或销毁 Flash 数据，不备份也不恢复。必须先确认测试范围不含启动镜像、分区表、文件系统或业务数据。**

下文使用 `0x60000` 作为示例 scratch 地址，并不保证该地址在其他系统上空闲。频率单位为 Hz，地址和长度单位为字节，数值支持十进制和 `0x` 十六进制。

### 命令格式

| 命令 | 功能 |
| :--- | :--- |
| `spi_test <bus> [hz]` | 只读 JEDEC ID，不擦写 |
| `spi_test read <bus> [hz] [offset] [length]` | 读取并按十六进制输出 |
| `spi_test write <bus> [hz] [offset] [length]` | 写入固定 `0x55` 并校验，不自动擦除 |
| `spi_test erase <bus> [hz] [offset] [length]` | 擦除并校验 `0xff` |
| `spi_test <bus> rw <address> [hz]` | 单个 4 KiB 扇区擦除、页编程和回读校验 |
| `spi_test <bus> sweep <address>` | 在 8 个请求频率下执行 `rw` |
| `spi_test <bus> stress <address> [hz]` | 单个 4 KiB 扇区的 20000 次稳定性测试 |

`read` / `write` 默认 offset 为 0、length 为 256；`erase` 默认 offset 为 0、length 为 4096。可选参数按位置填写，不能跳过前面的参数。

`erase` 的 offset 和 length，以及 `rw` / `sweep` / `stress` 的 address，必须按 4096 字节对齐。所有访问范围还必须落在检测到的 Flash 容量内。

### JEDEC ID 与基本读写

先进行非破坏性的 ID 查询：

```text
msh /> spi_test spi0
SPI NOR test: requested 1000000 Hz, mode 0, 8 bits
JEDEC ID: c8 40 13
SPI NOR JEDEC READ PASS
```

上述 ID 为测试器件示例，实际值取决于 Flash 型号。

以下命令使用同一个已确认空闲的扇区；擦除和写入具有破坏性：

```text
msh /> spi_test read spi0 1000000 0x60000 256
msh /> spi_test erase spi0 1000000 0x60000 4096
msh /> spi_test write spi0 1000000 0x60000 256
msh /> spi_test read spi0 1000000 0x60000 256
```

`write` 预先检查整个范围是否能按 NOR 的 1→0 规则写成 `0x55`。若需要将某位从 0 改为 1，命令会拒绝写入并提示先擦除；它不会自动擦除周围数据。跨页写入会按 256 字节页边界拆分，并在完成后回读校验。

### 单扇区测试

```text
msh /> spi_test spi0 rw 0x60000 1000000
```

该命令先擦除并读取校验整个 4 KiB 扇区为 `0xff`，然后仅向第一页写入 256 字节测试图案，最后校验这一页和其余 3840 字节的擦除状态。成功输出：

```text
PASS erase: 4096 bytes verified as 0xff
PASS program: 256-byte pattern and 3840 erased bytes verified
SPI NOR ERASE/PROGRAM PASS
```

### 多频点测试

```text
msh /> spi_test spi0 sweep 0x60000
```

依次请求以下频率，每个频率均执行一次上述破坏性 `rw` 测试，遇到第一次错误即停止：

```text
812500 / 1000000 / 1625000 / 3250000 /
6500000 / 13000000 / 26000000 / 51200000 Hz
```

这些是测试程序的请求值，不是已确认全部可用的实测 SCK 频率。高频测试前应检查 Flash 规格、IO 电压和板级信号质量。

### 20000 次稳定性测试

```text
msh /> spi_test spi0 stress 0x60000 1000000
```

每次循环执行：

1. 擦除所选 4 KiB 扇区。
2. 读取整个 4 KiB，校验为 `0xff`。
3. 分 16 页写满 4 KiB，测试图案随偏移和循环次数变化。
4. 读取整个 4 KiB，校验所有数据。

测试固定执行 20000 次，每完成 1000 次输出一次进度，遇到第一次错误停止。运行期间持续占用 SPI 总线，MSH 命令同步等待测试结束，其他客户端不能使用同一总线。

**该测试对同一个扇区执行 20000 次擦除，存在明显磨损。执行前必须核对 Flash 擦写寿命，且不应反复使用有重要数据或剩余寿命不足的扇区。**

已有主机 PIO、1 MHz 配置的硬件测试结果如下：

```text
Stress summary: elapsed=3164 s completed_cycles=20000/20000 failed_cycles=0
SPI NOR 20000-CYCLE STRESS PASS
```

该结果仅说明对应硬件和配置完成了本次测试，不代表 DMA、从机模式或所有频率均已验证。测试耗时也不是固定值。

## FAQ

| 现象 | 排查方向 |
| :--- | :--- |
| MSH 找不到 `spi_test` | 检查 `BSP_SPI_TEST`、FINSH、MSH 是否启用，确认已重新生成配置并运行新镜像 |
| 找不到 `spi0` | 检查 `BSP_USING_SPI`、DTS `status`、`aliases`、pinctrl 和 probe 错误日志 |
| 返回 `-RT_EBUSY` | 检查代理服务是否就绪、是否在 IRQ 开启的线程上下文调用，并区分延迟配置返回值与真正的传输失败 |
| ID 为全 0、全 `ff` 或不稳定 | 检查供电、共地、MOSI/MISO 接线、CS、引脚组、IO 电压和时钟模式，先降低频率测试 |
| 返回 `-RT_ETIMEOUT`，日志为 `-110` | 检查中断路由、APLIC MSI EOI、控制器时钟和 FIFO 状态 |
| 提示 `Erase required` | 现有数据无法直接写成 `0x55`，确认范围安全后先执行独立擦除命令 |
| 提示地址或长度不对齐 | 擦除范围按 4 KiB 对齐，`rw` / `sweep` / `stress` 的 scratch 地址也按 4 KiB 对齐 |
| 提示容量不支持或越界 | 检查 JEDEC 容量字段、3 字节寻址限制和实际 Flash 容量 |
| 启用了 DMA 框架但仍使用 PIO | DMA 框架不等于控制器 provider；当前板级节点未配置 DMA 通道，PIO 是预期路径 |
