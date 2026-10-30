# K3 FlexCAN 驱动使用说明与测试文档

K3 SoC 集成 NXP/Freescale FlexCAN IP（CAN 2.0 + CAN-FD）。本目录提供 RT-Thread CAN 设备框架下的 K3 FlexCAN 驱动与 MSH 测试命令。

- 驱动：`bsp/spacemit/driver/can/can-k3.c` + `can-k3.h`
- 测试：`bsp/spacemit/driver/can/cantest.c`（MSH 命令 `cantest`）
- 特性：mailbox 模式 RX、CAN-FD、ECC RAM 初始化（移植自 Linux `flexcan-core.c`）

---

## 一、启用驱动（要做的几件事）

CAN 驱动和测试命令默认都是**关闭**的，接手后按顺序做三件事：开配置 → 改 DTS → 编译。

### 1. 打开配置开关

需要打开两个配置项（都在 `SpacemiT K3 BSP drivers` 菜单下）：

| 配置项 | 作用 | 依赖 |
|--------|------|------|
| `BSP_USING_CAN` | 编译 CAN 驱动（自动 select `RT_USING_CAN`） | — |
| `BSP_CAN_TEST` | 编译 `cantest` 测试命令 | `BSP_USING_CAN` + `RT_USING_FINSH` + `FINSH_USING_MSH` |

`RT_USING_CAN` / `RT_CAN_USING_CANFD` 在 `k3_defconfig` 里已默认打开，无需再动。

**方式一：menuconfig（推荐）**

```bash
cd ~/WorkSpace/amp/k3-amp/rt-thread
./build.sh menuconfig
```

进入 `SpacemiT K3 BSP drivers`，勾选：

- `Enable FlexCAN (CAN-FD) drivers`（即 `BSP_USING_CAN`）
- `Enable FlexCAN (CAN-FD) drivers test`（即 `BSP_CAN_TEST`）

保存退出。

**方式二：直接改 defconfig**

在 `bsp/spacemit/board/k3/k3_defconfig` 末尾追加：

```
CONFIG_BSP_USING_CAN=y
CONFIG_BSP_CAN_TEST=y
```

### 2. 修改 DTS：使能 flexcan2 节点

提交的 DTS 里 flexcan2 节点默认 `status = "disabled"`，需改成 `"okay"`。

文件：`bsp/spacemit/board/k3/k3-rtthread.dts`

```dts
flexcan2: fdcan@d4034000 {
    compatible = "spacemit,k3-flexcan";
    reg = <0x0 0xd4034000 0x0 0x4000>;
    interrupt-parent = <&saplic>;
    interrupts = <165 4>;  /* 4 = IRQ_TYPE_LEVEL_HIGH */
    clocks = <&proxy_apbc CLK_APBC_CAN2>,
             <&proxy_apbc CLK_APBC_CAN2_BUS>;
    clock-names = "per", "ipg";
    resets = <&proxy_apbc RESET_APBC_CAN2>;
    clock-frequency = <80000000>;
    pinctrl-names = "default";
    pinctrl-0 = <&can2_1_cfg>;
    status = "okay";        /* ← 改这里 */
};
```

### 3. 引脚（如需切换）

flexcan2 默认用 `can2_1_cfg`：引脚 86 = TX、87 = RX，功能 4（已在 `k3-pinctrl.dtsi` 定义）。

若要改用 `can2_0_cfg`（引脚 50 = TX、51 = RX，功能 3），把上面的 `pinctrl-0` 改成 `<&can2_0_cfg>` 即可。

---

## 二、编译

三种方式等价，产物相同。**只改 CAN 驱动时用方式三最快。**

```bash
# 方式一：顶层 make（自动处理工具链和 .build.config）
cd ~/WorkSpace/amp/k3-amp
make rtthread

# 方式二：rt-thread 自带脚本
cd ~/WorkSpace/amp/k3-amp/rt-thread
./build.sh

# 方式三：直接 scons（最快）
cd ~/WorkSpace/amp/k3-amp/rt-thread/bsp/spacemit
env -u PYTHONPATH scons --useconfig=.config
env -u PYTHONPATH scons -j$(nproc)
```

产物位于 `rt-thread/bsp/spacemit/`：`rtthread.bin`、`rtthread.elf`、`rtthread.map`。

> ⚠️ `env -u PYTHONPATH` 必须保留：否则 scons 会误导入 Hermes 环境里的 `utils.py` 导致编译失败。

---

## 三、烧录 / 运行

K3 跑 AMP 异构系统：U-Boot + OpenSBI 并行启动 Linux（cpu4-7）和 RT-Thread（cpu0-3）。RT-Thread 启动后通过串口进入 MSH 命令行。

烧录与 AMP 启动的完整流程见仓库根目录 `README.rtthread.md`（第「AMP 启动流程」节）。这里只列关键点：

1. 编译产物是 `rtthread.bin`（RT-Thread 镜像，跑在 cpu0-3 小核）。
2. 通过既有的 AMP 启动链路（U-Boot 加载 rtthread.bin + Linux）把系统跑起来。
3. 串口进入 RT-Thread 侧，看到 MSH 提示符 `msh />` 即就绪。

---

## 四、测试命令 `cantest`

驱动 probe 成功后，设备以 OFW 节点名注册：**`d4034000.fdcan`**（flexcan2）。

在 MSH 里执行：

```
cantest lb [fd]                            loopback 自测（fd = CAN-FD）
cantest send <id> [len] [baud]             发送 classic 帧（len ≤ 8）
cantest sendfd <id> [len] [baud] [dbitrate] [brs]
                                           发送 CAN-FD 帧
cantest recv [timeout_ms] [baud] [dbitrate]
                                           接收（默认 5s，0 = 永久）
cantest status                             打印 ESR/ECR/MCR/CTRL 状态
```

参数说明：

| 参数 | 含义 | 默认值 |
|------|------|--------|
| `id` | 帧 ID（支持 `0x` 前缀十六进制） | 0x123 |
| `len` | 数据长度（classic ≤ 8，FD ≤ 64） | 8 / 64 |
| `baud` | 仲裁段波特率 Hz（1M / 500k / 250k / 125k…） | 0 = 保持默认 1M |
| `dbitrate` | FD 数据段波特率 Hz（如 2000000=2M、5000000=5M） | 0 = 不启用 FD |
| `brs` | 字面量 `brs`，开启位速率切换（BRS=1） | 关 |

### 4.1 loopback 自测（单板，无需外部接线）

```bash
msh />cantest lb
# 预期输出：
# loopback PASS id=0x123 std len=8 data: 00 01 02 03 04 05 06 07
```

CAN-FD 回环（64 字节）：

```bash
msh />cantest lb fd
```

`lb` 会打开设备（INT_RX|INT_TX）、切到 loopback 模式、发一帧、读回逐字节比对。PASS 即驱动收发链路正常。

### 4.2 发送 / 接收（需两块板或外部 CAN 工具）

发送一帧 classic（ID 0x100，8 字节，1M）：

```bash
msh />cantest send 0x100 8 1000000
# 预期输出：sent id=0x100 std len=8 data: 00 01 02 03 04 05 06 07
```

发送 CAN-FD（ID 0x100，64 字节，仲裁 1M + 数据段 2M，开 BRS）：

```bash
msh />cantest sendfd 0x100 64 1000000 2000000 brs
```

接收（超时 5 秒）：

```bash
msh />cantest recv 5000
# 收到后逐帧打印：recv id=... std len=... data: ...
```

> 两块板对接时，需按 `can2_1_cfg`（86=TX / 87=RX）交叉接线，两侧波特率一致。

### 4.3 状态查询

```bash
msh />cantest status
# 打印 ESR/ECR/MCR/CTRL 及错误计数、故障状态（ACTIVE/PASSIVE/BUS-OFF）
```

---

## 附录 A：配置项一览

| 配置项 | 文件 | 说明 |
|--------|------|------|
| `RT_USING_CAN` | defconfig 默认 y | CAN 设备框架 |
| `RT_CAN_USING_CANFD` | defconfig 默认 y | CAN-FD 支持 |
| `BSP_USING_CAN` | 需手动开 | K3 FlexCAN 驱动 |
| `BSP_CAN_TEST` | 需手动开 | `cantest` 测试命令 |

## 附录 B：文件清单

| 文件 | 说明 |
|------|------|
| `bsp/spacemit/driver/can/can-k3.c` | FlexCAN 驱动主体（寄存器布局 / mailbox 方案 / 初始化，移植自 Linux flexcan-core.c） |
| `bsp/spacemit/driver/can/can-k3.h` | 寄存器定义、mailbox 常量、`struct k3_can` |
| `bsp/spacemit/driver/can/cantest.c` | `cantest` MSH 测试命令 |
| `bsp/spacemit/driver/can/SConscript` | 构建脚本（`BSP_USING_CAN` 编译驱动，`BSP_CAN_TEST` 追加测试） |
| `bsp/spacemit/driver/Kconfig` | `BSP_USING_CAN` / `BSP_CAN_TEST` 配置项 |
| `components/drivers/can/dev_can.c` | 修复 `tmpname[16]` 溢出（长设备名导致栈相邻变量被破坏） |

## 附录 C：注意事项

- 设备名 `d4034000.fdcan` 由 OFW 节点 `fdcan@d4034000` 自动生成，`cantest` 里硬编码此名。若启用其他 CAN 节点（flexcan0/1/3/4），需同步改 `cantest.c` 里的 `devname`。
- 驱动用 mailbox（非 FIFO）RX，单 TX mailbox（最后一个 MB），MB0 按 errata ERR005829 保留为 INACTIVE。
- 时钟/复位走 cru-proxy（Linux 侧 rpmsg 服务），故依赖 `BSP_USING_SPACEMIT_CRU_PROXY` 与 `BSP_USING_OPENAMP` 就绪。probe 会主动把 per 时钟 `set_rate` 到 DT 声明的 `clock-frequency`（80 MHz）：cru-proxy 默认给 20 MHz（pll6_20），而对端 flexcan2 用 80 MHz，两端时钟源不一致会导致 bit timing 失配、互相不 ACK。因此 `clock-frequency = <80000000>` 这个值不能随意改。
- `cantest recv` 会进入监听循环，`timeout_ms=0` 表示永久阻塞，需 Ctrl+C 或复位退出。
