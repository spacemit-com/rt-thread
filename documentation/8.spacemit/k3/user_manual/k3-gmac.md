# K3 RT-Smart GMAC

介绍 K3 AMP 系统中 RT-Smart 端 GMAC 驱动的功能、配置和测试方法。

## 模块介绍

K3 GMAC 基于 DesignWare EQoS 控制器实现（版本 5.40a），驱动由通用 EQoS 核心、K3 平台适配层和通用 PHY 接口代码组成。

### 软件框架

```text
                 ┌─────────────────────────────────────┐
                 │              应用层                  │
                 └─────────────────────────────────────┘
                         │                    │
                  MSH / macctl          SOEM EtherCAT Master
                         │                    │
                  RT-Device 模式           SOEM 模式
                         │                    │
             rt_device_open/read/      soem_nic_open()
             write/control/close       soem_nic_send()
                         │             soem_nic_recv()
                         ▼             soem_nic_close()
               RT-Thread 设备层               │
               (RT_Device_Class_NetIf)        ▼
                         │              SOEM NIC 接口
                         │              (soem_nic_port.h)
                         │                    │
                         └─────────┬──────────┘
                                   ▼
                        DWC EQoS 通用驱动（dwc_eth_qos.c）
                         ├─ MAC / MTL / DMA 初始化
                         ├─ TX / RX DMA 描述符环
                         ├─ MDIO 总线读写
                         └─ 以太网帧收发
                                   │
                                   ▼
                        K3 平台适配层（dwc_eth_qos_spacemit.c）
                         ├─ OFW / platform：匹配设备树并获取资源
                         ├─ clk/reset：通过 CRU Proxy 管理时钟和复位
                         ├─ GPIO：控制 PHY Reset
                         └─ TX/RX 相位调整
                                   │
                                   ▼
                                 RGMII
                                   │
                                   ▼
                                  PHY
```

主要工作过程：

- **初始化**：platform 总线根据设备树 `compatible = "spacemit,k3-gmac"` 匹配驱动并调用 probe。驱动配置控制器寄存器、配置 pinctrl、分配 DMA 描述符和缓冲区，获取时钟及复位资源，执行 PHY 复位并初始化 MDIO 等。最后根据编译模式完成上层接口初始化：RT-Device 模式注册 `RT_Device_Class_NetIf` 设备；SOEM 模式不注册 RT-Thread 网络设备，而是将 GMAC 加入内部设备链表，供 SOEM NIC 接口调用。

- **启动**：RT-Device 模式通过 `rt_device_open()` 启动 GMAC；SOEM 模式通过 `soem_nic_open()` 启动 GMAC。两种模式最终共用 `eqos_start()`，完成 MAC 复位释放、PHY 连接及自动协商、MAC/MTL/DMA 初始化和 TX/RX 描述符环配置，并启动 PHY 链路监控。

- **发送**：RT-Device 模式通过 `rt_device_write()` 发送以太网帧；SOEM 模式通过 `soem_nic_send()` 发送 EtherCAT 帧。两者最终调用底层 `eqos_send()`，将数据写入 TX DMA 缓冲区并填写 TX DMA 描述符启动发送。

- **接收**：RT-Device 模式通过 `rt_device_read()` 接收数据；SOEM 模式通过 `soem_nic_recv()` 获取数据。两者最终调用底层 `eqos_recv()`，轮询 RX DMA 描述符，读取已接收的数据帧并交给上层。

- **关闭**：RT-Device 模式通过 `rt_device_close()` 关闭设备；SOEM 模式通过 `soem_nic_close()` 停止 GMAC。两者最终共用 `eqos_stop()`，停止 DMA、MAC 和 PHY 链路监控。

当前 GMAC 数据收发均通过轮询完成，没有配置收发中断。CRU Proxy 的时钟、复位请求由 Linux 侧服务处理；以太网帧由 GMAC DMA 和 PHY 直接收发，不通过 RPMsg 传输。

## 源码结构

以下路径相对于 `rt-thread` 仓库：

```text
bsp/spacemit/driver/gmac/
├── dwc_eth_qos.c             # EQoS 通用驱动、MAC/DMA、设备接口
├── dwc_eth_qos.h             # 寄存器、描述符及驱动定义
├── dwc_eth_qos_spacemit.c    # K3 平台适配、时钟复位、PHY Reset、RGMII
├── genphy.c                  # 通用 PHY 管理
├── genphy.h                  # PHY / MDIO 接口定义
├── dwc_eth_qos_tool.c        # 可选 macctl 调试及测试工具
└── SConscript                # 驱动和测试工具编译控制
```

## 关键特性

| 特性 | 特性说明 |
|---|---|
| PHY 接口 | 支持 RGMII / RMII / MII 接口类型 |
| 链路速率 | 支持 10/100/1000 Mbps |
| 自动协商 | PHY 端支持速率及双工模式自动协商 |
| 回环测试 | 支持 PHY 回环测试 |
| 数据传输模式 | 仅支持轮询模式传输数据，数据收发需由上层主动轮询触发 |

## 配置介绍

### Kconfig 配置

`SpacemiT K3 BSP drivers` 菜单提供以下配置：

| 选项 | 默认值 | 作用 |
|---|---|---|
| `BSP_USING_GMAC` | 普通模式默认关闭；SOEM/IGH 模式下默认开启 | 编译 K3 EQoS GMAC 驱动 |
| `BSP_USING_MACCTL_TOOL` | 默认关闭 | 编译 `macctl` 调试工具 |

`BSP_USING_GMAC` 依赖 `RT_USING_OFW`，并选择以下配置：

- `RT_USING_CLK`
- `RT_USING_RESET`
- `BSP_USING_SPACEMIT_CRU_PROXY`
- `BSP_USING_PINCTRL`
- `BSP_USING_GPIO`

`BSP_USING_MACCTL_TOOL` 依赖 `RT_USING_FINSH`、`FINSH_USING_MSH`，且不能与 SOEM 或 IGH EtherCAT 模式同时启用。

普通 RT-Device 调试模式在 `bsp/spacemit/.config` 中配置：

```ini
CONFIG_BSP_USING_GMAC=y
CONFIG_BSP_USING_MACCTL_TOOL=y
```

### DTS 配置

以 CoM260 的 GMAC1 节点为例，其位于 `k3-rtthread.dts`，配置如下：

```dts
eth1: ethernet@cac82000 {
    compatible = "spacemit,k3-gmac";
    reg = <0x0 0xcac82000 0x0 0x2000>;

    clocks = <&proxy_apmu CLK_APMU_EMAC1_BUS>;
    clock-names = "master_bus_clk";
    resets = <&proxy_apmu RESET_APMU_EMAC1>;
    reset-names = "mac_reset";

    pinctrl-names = "default";
    pinctrl-0 = <&gmac1_cfg>;

    local-mac-address = [00 00 00 00 00 00];

    phy-mode = "rgmii";
    max-speed = <1000>;
    phy-reset-pin = <37>;
    spacemit,phy-reset-delays-ms = <0 20 100>;
    phy-handle = <&gmac1_phy>;

    ctrl-reg = <0xd4282bec>;
    dline-reg = <0xd4282bf0>;
    clk-tuning-enable;
    clk-tuning-by-delayline;
    tx-phase = <47>;
    rx-phase = <53>;

    status = "okay";

    mdio {
        #address-cells = <1>;
        #size-cells = <0>;

        gmac1_phy: phy@1 {
            reg = <1>;
        };
    };
};
```

主要配置说明：

- `reg`：GMAC1 寄存器基地址 `0xcac82000`，长度 `0x2000`。
- `clocks` / `resets`：通过 APMU CRU Proxy 获取总线时钟和 MAC 复位。
- `pinctrl-0`：应用 `gmac1_cfg` 引脚组。
- `phy-mode`：使用 RGMII。
- `phy-handle`：关联 MDIO 地址为 1 的 PHY。
- `phy-reset-pin`：GPIO37，低电平复位。
- `spacemit,phy-reset-delays-ms`：复位前等待、低电平脉宽、复位释放后等待，分别为 0、20、100 ms。
- `clk-tuning-by-delayline`：通过 delayline 配置 TX/RX 时钟相位。

### Pinctrl 配置

CoM260 使用 GMAC1 的 RGMII 引脚组：

```dts
gmac1_cfg: gmac1-cfg {
	/* Base pins: - Used by RMII directly */
	gmac1_base_pins: gmac1-0-pins {
		pinmux = <K3_PADCONF(21, 1)>,	/* gmac1: MII=rxdv | RMII=crs_dv | RGMII=rx_ctl */
			 <K3_PADCONF(22, 1)>,	/* gmac1 rx d0 */
			 <K3_PADCONF(23, 1)>,	/* gmac1 rx d1 */
			 <K3_PADCONF(24, 1)>,	/* gmac1: MII=rxc | RMII=ref_clk | RGMII=rxc */
			 <K3_PADCONF(27, 1)>,	/* gmac1 tx d0 */
			 <K3_PADCONF(28, 1)>,	/* gmac1 tx d1 */
			 <K3_PADCONF(32, 1)>,	/* gmac1: MII=tx_en | RMII=tx_en | RGMII=tx_ctl */
			 <K3_PADCONF(33, 1)>,	/* gmac1 mdc */
			 <K3_PADCONF(34, 1)>;	/* gmac1 mdio */

		bias-disable;			/* normal bias disable */
		drive-strength = <9>;		/* DS4 */
	};

	/* RGMII extra pins: add on top of base pins */
	gmac1_rgmii_add_pins: gmac1-1-pins {
		pinmux = <K3_PADCONF(25, 1)>,	/* gmac1 rx d2 */
			 <K3_PADCONF(26, 1)>,	/* gmac1 rx d3 */
			 <K3_PADCONF(29, 1)>,	/* gmac1 tx clk */
			 <K3_PADCONF(30, 1)>,	/* gmac1 tx d2 */
			 <K3_PADCONF(31, 1)>;	/* gmac1 tx d3 */

		bias-disable;			/* normal bias disable */
		drive-strength = <9>;		/* DS4 */
	};

	/* MII extra pins: add on top of (base + rgmii extra pins) */
	gmac1_mii_add_pins: gmac1-2-pins {
		pinmux = <K3_PADCONF(37, 1)>,	/* gmac1 rxer */
			 <K3_PADCONF(38, 1)>,	/* gmac1 txer */
			 <K3_PADCONF(39, 1)>,	/* gmac1 crs */
			 <K3_PADCONF(40, 1)>;	/* gmac1 col */

		bias-disable;			/* normal bias disable */
		drive-strength = <9>;		/* DS4 */
	};

	/* Optional int pins */
	gmac1_int_pins: gmac1-3-pins {
		pinmux = <K3_PADCONF(35, 1)>;	/* gmac1 int (from phy) */

		bias-disable;			/* normal bias disable */
		drive-strength = <9>;		/* DS4 */
	};

	/* Optional pps pins */
	gmac1_pps_pins: gmac1-4-pins {
		pinmux = <K3_PADCONF(41, 1)>;	/* gmac1 pps (tsn/1588) */

		bias-disable;			/* normal bias disable */
		drive-strength = <9>;		/* DS4 */
	};

	/* Optional reference clock output */
	gmac1_refclk_pins: gmac1-5-pins {
		pinmux = <K3_PADCONF(36, 1)>;	/* gmac1 clk ref */

		bias-disable;			/* normal bias disable */
		drive-strength = <9>;		/* DS4 */
	};
};
```

在 CoM260 板级覆盖配置，删除未用到的 pin 组：

```dts
&pinctrl {
    gmac1-cfg {
        /delete-node/ gmac1-2-pins;
        /delete-node/ gmac1-3-pins;
        /delete-node/ gmac1-4-pins;
        /delete-node/ gmac1-5-pins;

        gmac1-0-pins {
            power-source = <1800>;
        };

        gmac1-1-pins {
            power-source = <1800>;
        };

        gmac1-phy-reset-pins {
            pinmux = <K3_PADCONF(37, 0)>;
            bias-disable;
            drive-strength = <25>;
        };
    };
};
```

GMAC1 RGMII IO 电压配置为 1.8 V；GPIO37 配置为 PHY 复位引脚。电压值需与板上 IO 供电一致，其他板型应核对原理图。

### RGMII 时钟调整

当前使用 delayline 方式：

| 项目 | 配置 |
|---|---|
| Delayline 寄存器 | `0xd4282bf0` |
| 调整方式 | Delayline |
| TX Phase | 47 |
| RX Phase | 53 |

驱动初始化时使能 TX/RX delayline，再根据 `tx-phase`、`rx-phase` 配置相位。当前数值为 CoM260 板级配置，若出现链路不稳定或收发错误，应结合硬件时序重新验证。


## 调试与测试

以下命令在 RT-Smart 的 `msh />` 中执行。

### 设备检查

```sh
list device
macctl help
```

DTS 节点标签是 `eth1`，但驱动注册 RT-Thread 设备时使用 `eqos%d` 自动编号。若当前只有 GMAC1 一个控制器，通常注册为 `eqos0`。如果启用了其他 GMAC，编号可能随 probe 顺序变化；以下命令以 `eqos0` 为例，应替换为 `list device` 中的实际名称。

### 基础启动和状态检查

```sh
macctl eqos0 up
macctl eqos0 get-mac
macctl eqos0 link-status
macctl eqos0 phy-regs
```

- `up`：打开设备，执行 MAC、DMA 和 PHY 初始化。
- `get-mac`：读取当前 MAC 地址。
- `link-status`：查看链路状态、速率和双工模式。
- `phy-regs`：读取并打印 PHY 寄存器。

正常建立链路后，驱动会打印类似信息：

```text
eqos0: link is Up - 1000Mbps/full
```

链路未建立时，先检查网线、PHY 供电、复位、MDIO 地址及 RGMII 引脚配置。

### MAC 寄存器检查

```sh
macctl eqos0 test reg-access
```

检查 EQoS 版本寄存器，当前工具期望：

- SNPS Version：`0x54`
- User Version：`0x10`

输出 `reg-access test passed.` 表示版本寄存器检查通过，不代表 PHY 链路和数据收发已经通过。

### PHY Loopback 测试

先确保网线连接、PHY 链路已建立，再执行：

```sh
macctl eqos0 test phy-loopback
```

测试工具使能 PHY 内部回环，发送测试帧并检查接收帧中的标记数据，结束时关闭 PHY Loopback。

也可以手动控制 PHY 回环：

```sh
macctl eqos0 phy-loopback on
macctl eqos0 phy-loopback off
```

手动开启后应及时关闭，避免影响正常链路通信。

### Polling 收发测试

```sh
# 默认 512 轮
macctl eqos0 test polling

# 指定 100000 轮
macctl eqos0 test polling -c 100000
```

Polling 测试要求链路已建立。工具使用 PHY Loopback，每轮发送 64 字节测试帧并检查接收数据，默认 512 轮。`-c` 用于指定测试轮数。

### Up/Down 压力测试

```sh
# 先打开设备，再启动测试
macctl eqos0 up
macctl eqos0 test updown -c 1024
```

测试工具会反复执行设备打开、等待链路、PHY Loopback 收发检查和关闭操作。每轮等待链路 5 秒；默认轮数为 512，建议先使用较小轮数验证。

### 原始帧收发

```sh
# 发送一个测试以太网帧
macctl eqos0 send

# 读取最多 5 个接收帧
macctl eqos0 recv -c 5
```

`send` 发送 64 字节广播测试帧；`recv` 读取 RX 描述符中已收到的帧，默认读取 1 帧，`-c` 范围为 1～127。接收命令为轮询读取，不会持续阻塞等待数据。外部收发测试需要对端配合发送原始以太网帧。

### PHY Loopback 延时测试

```sh
macctl eqos0 send-recv -b 1514
```

通过 PHY 内部回环发送并接收测试帧，打印往返耗时。数据长度范围为 64～1514 字节。

### MAC Loopback 说明

当前工具帮助信息中列出了 `mac-loopback`，但驱动的 `CMD_ENABLE_MAC_LOOPBACK` 和 `CMD_DISABLE_MAC_LOOPBACK` 明确返回 `-RT_ENOSYS`，因此 MAC Loopback 当前不支持，不应将其作为有效测试项。

### 关闭设备

```sh
macctl eqos0 down
```

## FAQ

主要通过 `macctl` 工具进行调试。

### 网卡激活失败

当运行 `macctl eqos0 up` 命令时遇到失败，常见原因有四种：

**1. PHY 设备未正常 work**

此时若 RJ45 口灯不闪烁，需检查 PHY 的输入信号如工作时钟、工作电压等是否符合要求。如 RJ45 LED 无明显异常，可以通过下述命令查看 PHY 寄存器进一步确认 PHY 是否正常。

```sh
macctl eqos0 phy-regs    # 查看 PHY 通用寄存器
```

**2. RGMAC RXC 无稳定时钟信号输入**

先检查 PHY RXC 端是否输出正常时钟；若该时钟正常，再重点检查板级走线及相关连接的连通性。

**3. PHY 复位时间配置不当**

阅读手册设置合适复位时间。

**4. 识别不到 PHY 设备**

检查 PHY address 是否配置正确。

### 设备收发包存在误码

该现象可能与 TX/RX phase 配置不当有关，建议尝试不同的 phase 参数组合，并结合下述命令确认合适的配置值。

```sh
macctl eqos0 send    # 本地手动发送一个特定包，同时在对端抓包，看当前 phase 设置下包是否正常
macctl eqos0 recv    # 对端发包，本地手动收包，看当前 phase 设置下收包是否正常
```

### 设备收不到数据包

可先进行 `mac loopback` 测试排除控制器本身故障：

```sh
macctl eqos0 mac-loopback on

macctl eqos0 send

macctl eqos0 recv    # 应当收到带 0x20211102 magic number 的包
```

若 `mac loopback` 测试成功，则重点检查 MAC 与 PHY 之间 RXD 信号的连通性，以及采样时序是否满足接口的 setup/hold 约束。

> **当前驱动注意事项：** 当前驱动考虑并发安全关闭了 `mac-loopback` 命令，调试时需修改代码手动打开。