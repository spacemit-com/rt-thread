# K3 RT-Smart UART

介绍 K3 AMP 系统中 RT-Smart 端 UART 驱动的功能、配置和测试方法。适用于 CoM260 开发板，RT-Smart 运行在分配给它的 AP 核上。

## 模块介绍

UART 使用 TX、RX 进行异步串口通信，四线连接额外使用 RTS、CTS 实现硬件流控。接收端通过 RTS 通知对端是否可以继续发送，对端由 CTS 控制发送。

### 软件框架

K3 UART 基于 RT-Thread 设备模型和串口框架实现。应用通过统一设备接口访问串口，串口框架管理接收缓冲区并调用底层驱动，K3 驱动负责寄存器操作和中断处理。

```text
应用 / uart_test / 串口控制台
        │ rt_device_open / control / read / write / close
        ▼
RT-Thread 设备层 + 串口框架（dev_serial.c）
        │ 参数配置、接收缓冲区、接收通知
        │ rt_uart_ops：configure / control / putc / getc
        ▼
K3 UART 驱动（drv_uart.c）
        ├─ OFW / platform：匹配设备树，获取寄存器、中断等资源
        ├─ pinctrl 框架：配置 TX/RX、RTS/CTS 引脚
        ├─ clk/reset 框架 → CRU 代理 → RPMsg → Linux 时钟/复位服务
        └─ UART 寄存器和中断：配置参数、发送和接收数据
                │
                ▼
         UART 硬件 FIFO / TX、RX 引脚
         RTS、CTS 引脚用于硬件流控
```

各层的职责如下：

| 层次 | 职责 |
| --- | --- |
| 应用与测试工具 | 使用设备名打开串口、设置参数、读写数据；`uart_test` 是可选应用工具 |
| 设备层与串口框架 | 提供统一设备接口，管理串口接收缓冲区，将请求分发给 `rt_uart_ops` 回调 |
| K3 UART 驱动 | 实现 `configure/control/putc/getc`，处理 UART 中断，并通过 `rt_hw_serial_register()` 注册串口设备 |
| 板级资源与代理 | 通过设备树提供资源和引脚配置；时钟、复位操作经 CRU 代理交给 Linux 执行 |

主要工作过程：

- **初始化**：platform 总线根据设备树 `compatible` 匹配驱动并调用 `k3_uart_probe()`；驱动映射寄存器、获取中断，配置 pinctrl 和 clk/reset 资源，然后注册串口设备并挂接中断处理函数。
- **发送**：应用调用 `rt_device_write()`，串口框架调用 `k3_putc()`，驱动轮询发送就绪状态并将字符写入发送寄存器，由 UART 硬件发送。
- **接收**：数据进入硬件 RX FIFO 后触发中断，`k3_uart_isr()` 调用 `rt_hw_serial_isr(..., RT_SERIAL_EVENT_RX_IND)`；串口框架通过 `k3_getc()` 取出数据放入软件接收缓冲区，并在已设置回调时通知上层，应用通过 `rt_device_read()` 读取。

时钟、复位管理走 RPMsg；所需资源就绪后，UART 数据由本地硬件收发，RPMsg 不承载 UART 字节数据。时钟代理框架详见 [K3 时钟代理使用文档](k3-clk-proxy.md)。

### 功能介绍

应用通过 RT-Thread 串口框架访问 UART。K3 驱动负责参数配置、中断接收、轮询发送以及硬件流控；通过 pinctrl 框架配置引脚，通过 clk/reset 框架管理时钟和复位。

当前 AMP 方案中，时钟、复位请求通过 CRU 代理和 RPMsg 交给 Linux 处理。串口数据直接经过 UART 硬件收发，不通过 RPMsg 传输。

### 源码结构介绍

以下路径相对于 `rt-thread` 仓库：

```text
bsp/spacemit/driver/uart/
├── drv_uart.c          # UART 驱动
├── drv_uart.h          # 状态查询接口
├── drv_uart_test.c     # 可选的 uart_test 工具
└── SConscript          # 驱动和测试工具的编译控制

bsp/spacemit/driver/Kconfig                 # UART 配置选项
bsp/spacemit/board/k3/k3_defconfig           # 默认配置
bsp/spacemit/board/k3/k3-rtthread.dts         # 控制器及板级配置
bsp/spacemit/board/k3/k3-pinctrl.dtsi         # 引脚复用定义
```

## 关键特性

| 项目 | 当前实现 |
| --- | --- |
| 控制器匹配 | `spacemit,k3-uart`，AP UART 与 RUART0 使用同一驱动 |
| 参数配置 | 波特率、5～8 位数据位、1/2 位停止位、无/奇/偶校验 |
| 收发方式 | 轮询发送、中断接收；当前未实现 DMA 收发 |
| 硬件流控 | RTS/CTS，需控制器、引脚组和实际接线配套 |
| 默认状态 | AP UART0～UART10 均为 `disabled`；RUART0 用作控制台 |
| 测试工具 | 可选编译，支持配置检查、外部回环、双板后台流控老化 |

波特率由输入时钟和整数分频决定，实际值可能与请求值略有差异。测试工具接受的波特率范围为 9600～3000000，这个参数范围不等同于所有频点都已通过硬件验证；双板流控测试固定使用 115200、8N1。

## 配置介绍

### CONFIG 配置

`SpacemiT K3 BSP drivers` 菜单提供两个选项：

| 选项 | 默认值 | 作用 |
| --- | --- | --- |
| `BSP_USING_UART` | y | 编译 K3 UART 驱动，依赖 `RT_USING_SERIAL`、`RT_USING_OFW` |
| `BSP_USING_UART_TEST` | n | 编译 `uart_test`，依赖 UART 驱动及 `RT_USING_FINSH` 等框架选项 |

测试时，在 `bsp/spacemit/.config` 中配置：

```ini
CONFIG_BSP_USING_UART=y
CONFIG_BSP_USING_UART_TEST=y
```

关闭测试时，将第二行改为：

```ini
# CONFIG_BSP_USING_UART_TEST is not set
```

测试开关只控制测试工具是否编译，不改变 UART 驱动的接口。驱动开启后，具体串口是否注册由设备树 `status` 决定。沿用 AMP 默认配置中的 OFW、pinctrl、clk/reset、OpenAMP 和 CRU 代理支持。

`k3_defconfig` 是首次生成配置的来源；已有 `.config` 时，只修改 defconfig 不会自动改变本次构建。不要手工修改生成的 `rtconfig.h`。

### DTS 配置

默认设备树只保留控制台别名：

```dts
aliases {
    serial0 = &r_uart0;
};

chosen {
    stdout-path = "serial0:115200n8";
};
```

因此 RT 设备名 `uart0` 对应硬件 **RUART0**，并非 AP UART0。控制台使用 GPIO122/TX、GPIO123/RX，即排针 29、32。

AP UART 节点已有寄存器、中断、时钟和复位资源，默认未绑定 pinctrl 且状态为 `disabled`。以 UART1、UART5 测试为例，在 `k3-rtthread.dts` 末尾追加下面的板级覆盖配置：

```dts
/ {
    aliases {
        serial1 = &uart1;
        serial5 = &uart5;
    };
};

&uart1 {
    pinctrl-names = "default";
    pinctrl-0 = <&uart1_1_cfg>;
    auto-flow-control;
    status = "okay";
};

&uart5 {
    pinctrl-names = "default";
    pinctrl-0 = <&uart5_2_cfg>;
    status = "okay";
};

&uart1_1_cfg {
    uart1-0-pins {
        power-source = <3300>;
    };
};

&uart5_2_cfg {
    uart5-0-pins {
        power-source = <3300>;
    };
};
```

当前测试工具按 `uart1`、`uart5` 查找设备，测试时需要上述别名。没有别名时设备名由框架分配，可能与硬件编号不同。两板测试时，两块板都需要相同的测试配置，并确保 Linux 或其他系统不同时占用这些串口及引脚。

`power-source` 单位是 mV，必须与板上实际 IO 供电匹配。上述值适用于本 CoM260 排针测试配置，其他板型需核对原理图。引用的引脚组包含 `drive-strength = <25>`；当前 pinctrl 驱动对外部供电引脚需要电压信息来选择驱动强度表。

默认控制台已单独保留以下配置，不要删除：

```dts
&ruart0_3_cfg {
    ruart0-0-pins {
        power-source = <3300>;
    };
};
```

### 编译与加载

在已配置好的 K3 AMP SDK 根目录执行：

```sh
make rtthread && make uboot
```

`make rtthread` 编译 `rt-thread` 下的代码和设备树，生成 `rtthread.elf/bin/map`；`make uboot` 将 RT 镜像打包到 `output/u-boot-opensbi.itb`。通过现有 AMP 加载流程使用这份新镜像，并配套 AMP 的 Linux `Image.itb`。

## 示例使用

应用使用标准设备接口，设备名必须与实际注册结果一致：

| 接口 | 用途 |
| --- | --- |
| `rt_device_find()` | 根据设备名查找串口 |
| `rt_device_control(dev, RT_DEVICE_CTRL_CONFIG, &cfg)` | 设置 `struct serial_configure` 参数 |
| `rt_device_open()` | 打开设备，当前接收使用 `RT_DEVICE_FLAG_INT_RX` |
| `rt_device_write()` | 发送数据，检查返回的实际写入长度 |
| `rt_device_read()` | 读取接收缓冲区，检查实际读取长度 |
| `rt_device_close()` | 关闭设备 |

具体配置、超时处理和收发示例见 `bsp/spacemit/driver/uart/drv_uart_test.c`。

## Debug 介绍

以下命令均在 RT-Smart 的 `msh />` 中执行。

```sh
list device
uart_test list
```

`list device` 查看全部注册设备。`uart_test list` 只检查固定的 `uart0、uart1、uart5`，显示设备角色、实际波特率和 RTS/CTS 能力；未注册时显示 `missing`。它不是自动枚举所有 UART。

测试工具拒绝测试控制台或已被打开的端口。使用 RUART0 作为控制台时，UART1、UART5 可用于下面的测试。

## 测试介绍

### 配置检查

无需接回环线，不发送测试数据：

```sh
uart_test config uart1
uart_test config uart5
```

UART1 检查流控开启、关闭及配置恢复；UART5 检查两线配置，并验证驱动拒绝不支持的 RTS/CTS 配置。输出 `PASS` 表示对应检查通过，不能据此判定实际通信已通过。

### 单板外部回环

在同一块板上短接对应排针，数字为 40Pin 排针的物理编号：

| 测试对象 | 接线 |
| --- | --- |
| UART1 两线 | 8（TX）↔10（RX） |
| UART1 四线 | 8↔10，11（RTS）↔36（CTS） |
| UART5 两线 | 3（TX）↔5（RX） |

```sh
# UART5：默认 115200，4 轮，关闭流控
uart_test uart5

# UART1：115200，100 轮，关闭流控
uart_test uart1 115200 100 0

# UART1：115200，100 轮，开启流控，需要四线回环
uart_test uart1 115200 100 1

# 顺序测试 UART1、UART5，两组 TX/RX 回环线都需接好
uart_test all 115200 100
```

参数格式为 `uart_test <uart1|uart5|all> [baud] [rounds] [flow]`。回环轮数为 1～1024；`flow=1` 仅用于 UART1，`all` 仅支持关闭流控。

每轮校验 256 字节，并检查接收中断及错误计数。成功输出示例：

```text
PASS uart1 baud=115200 bytes=25600 flow=1
```

回环测试在前台运行。单板四线回环可验证流控配置下的通信，但不会主动制造接收拥堵；验证 CTS 阻塞及恢复请使用双板流控测试。

### 双板硬件流控老化

移除单板回环跳线，将两块板的 UART1 交叉连接并共地：

| 板 A | 板 B |
| --- | --- |
| 8（TX） | 10（RX） |
| 10（RX） | 8（TX） |
| 11（RTS） | 36（CTS） |
| 36（CTS） | 11（RTS） |
| GND | GND |

先在板 B 启动接收：

```sh
uart_test flow rx
```

再于 60 秒内在板 A 启动发送：

```sh
uart_test flow tx
```

默认测试 **1000 轮**。可在两端都追加相同轮数，例如 `uart_test flow rx 10` 与 `uart_test flow tx 10`。轮数范围为 1～1000000。测试在后台线程中运行，栈为 16 KiB，控制台仍可使用；交换两块板的 RX/TX 角色可测试反方向。

每轮使用 115200、8N1、RTS/CTS 传输 8192 字节。接收端暂停硬件 FIFO 的接收服务 2 秒，制造背压；发送端检查 CTS 阻塞，接收端恢复后校验数据。双方完成本轮确认后才计为成功。

查看本板进度或请求停止：

```sh
uart_test flow status
uart_test flow stop
```

首轮、每 10 轮及结束时打印统计，示例：

```text
FLOW TX: round=10/1000 passed=10 failed=0
FLOW TX: DONE round=1000/1000 passed=1000 failed=0
```

首次失败会打印原因和阶段并停止，`failed` 为 1，不会持续累计失败。两端都显示 `DONE` 且 `passed` 等于目标轮数时，测试完成。

`stop` 在当前轮完成或超时后生效，需要在两块板分别执行。失败或停止后，等两端任务都退出，再重新先启动 RX、后启动 TX。

## FAQ

| 现象 | 检查项 |
| --- | --- |
| `uart_test: command not found` | 检查当前 `.config` 是否开启测试，以及板上是否加载了重新打包的镜像 |
| `uart1/uart5: missing` | 检查 `status`、pinctrl、电压配置、代理资源和测试别名；用 `list device` 查看实际名称 |
| 回环超时或数据不一致 | 检查排针编号、TX/RX 接线、参数和端口占用 |
| 流控握手失败 | 两端轮数一致，接收先启动，60 秒内启动发送，检查交叉线与共地 |
| 未观察到 CTS 阻塞 | 检查 UART1 的 `auto-flow-control`、四线引脚组及 RTS↔CTS 交叉连接 |
| RUART0 无控制台输出 | 检查排针29/32、共地、`serial0`/`stdout-path` 以及 RUART0 的 3.3V 声明 |
