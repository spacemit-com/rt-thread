# K3 RT-Smart PWM

介绍 K3 AMP 系统中 RT-Smart 端普通 PWM 控制器的配置、使用和测试方法。当前驱动支持 AP 域 PWM0～19，设备名与硬件编号一致；R 域 RPWM 不在当前设备树中。

## 模块介绍

PWM 通过改变周期内高电平的持续时间调节占空比：

- 周期 `period`：一个完整波形的时间，单位 ns。
- 脉宽 `pulse`：一个周期内高电平的时间，单位 ns。
- 频率：`1,000,000,000 / period` Hz。
- 占空比：`pulse / period × 100%`。

例如 `period=1000000`、`pulse=250000` 表示 1 kHz、25% 占空比。

### 功能介绍

```text
应用 / MSH pwm 命令
       │ rt_pwm_set / rt_pwm_enable / rt_pwm_disable
       ▼
RT-Thread PWM 框架
       │ 驱动 control 回调
       ▼
K3 PWM 驱动 drv_pwm.c
       ├─ pinctrl：选择输出引脚及复用功能
       ├─ CRU 代理 → RPMsg → Linux 时钟/复位框架
       └─ PWM 寄存器：设置分频、周期和脉宽 → 引脚输出
```

RPMsg 用于时钟、复位管理，波形由 PWM 硬件持续生成，不依赖逐周期发送消息。

每个控制器注册为一个 `rt_device_pwm`，只提供正向通道 **1**。`pwm18` 表示控制器编号 18；命令中的 `1` 表示该设备的框架通道，不能写成 18。

### 源码结构介绍

路径相对于 RT-Thread 仓库根目录，注意本 BSP 使用 `driver`，不是 `drivers`。

```text
bsp/spacemit/driver/pwm/
├── drv_pwm.c          # 控制器驱动
└── SConscript         # 编译接入

bsp/spacemit/driver/Kconfig                  # BSP_USING_PWM 配置
bsp/spacemit/board/k3/k3_defconfig            # 默认构建配置
bsp/spacemit/board/k3/k3-rtthread.dts          # 控制器节点及板级配置
bsp/spacemit/board/k3/k3-pinctrl.dtsi          # 引脚复用定义
bsp/spacemit/driver/cru_proxy/                # 时钟/复位代理
components/drivers/misc/rt_drv_pwm.c          # PWM 框架及 MSH 命令
```

## 关键特性

| 项目 | 当前实现 |
| --- | --- |
| 控制器 | 普通 PWM0～19，设备树默认全部 `disabled` |
| 框架通道 | 每个控制器只有通道 1 |
| 操作 | 设置周期/脉宽、单独更新周期或脉宽、启用、关闭、配置读回 |
| 占空比 | 支持 0%～100%，受计数精度影响 |
| 时钟与复位 | 通过 CRU 代理交给 Linux 管理 |
| 并发保护 | 每个 PWM 设备使用独立 mutex |
| 未实现 | 互补输出、相位、死区、热卸载 |
| 更新行为 | 更新计数前清零脉宽，不能保证无毛刺切换 |

### 性能参数

周期由输入时钟、1～64 的分频和最多 1024 个周期计数组成。驱动要求：

```text
1 <= floor(input_rate × period_ns / 1,000,000,000) <= 65536
```

实际频率范围取决于输入时钟，不能把某一次测试频率当成固定硬件上限。此前普通 PWM 测试读到的输入时钟为 12.8 MHz，1 kHz 请求量化后的周期约为 999375 ns。

`k3,pwm-disable-fd` 禁止使用 force-duty 位。100% 占空比遇到 1024 计数边界时，驱动将周期计数调整为 1023，因此周期也可能略有变化。

`pwm get` 返回驱动记录的量化配置，不是示波器测量值；整数百分比显示可能向下截断，例如约 49.9999% 显示为 49%。

## 配置介绍

### CONFIG 配置

`BSP_USING_PWM` 位于 `SpacemiT K3 BSP drivers` 菜单，选择后自动选中 `RT_USING_PWM` 和 `BSP_USING_PINCTRL`。依赖 OFW、OpenAMP 和 CRU 代理。

```ini
CONFIG_RT_USING_OFW=y
CONFIG_BSP_USING_OPENAMP=y
CONFIG_BSP_USING_SPACEMIT_CRU_PROXY=y
CONFIG_BSP_USING_PWM=y
CONFIG_RT_USING_PWM=y
CONFIG_BSP_USING_PINCTRL=y
```

通过配置工具或板级默认配置生成 `.config` 和 `rtconfig.h`，不要手动修改生成头文件。测试直接使用框架自带的 MSH 命令，不需要额外测试文件或测试宏。

### DTS 配置

#### 控制器节点

普通 PWM18 的资源示例已存在于 `k3-rtthread.dts`：

```dts
pwm18: pwm@d4022800 {
    compatible = "spacemit,k3-pwm";
    reg = <0x0 0xd4022800 0x0 0x10>;
    clocks = <&proxy_apbc CLK_APBC_PWM18>,
             <&proxy_apbc CLK_APBC_PWM18_BUS>;
    clock-names = "func", "bus";
    resets = <&proxy_apbc RESET_APBC_PWM18>;
    #pwm-cells = <3>;
    k3,pwm-disable-fd;
    status = "disabled";
};
```

别名必须与设备对应：`pwm18 = &pwm18;`。驱动根据 `pwm` 别名编号注册设备。`reg` 来自 Linux K3 设备树中的同一个控制器，不是任意分配的地址。

普通 PWM8 位于 `0xd4020000`；R 域 RPWM8 位于 `0xc088d900`。两者不是同一个设备，不能用旧 RPWM 测试地址检查普通 PWM8。

#### pinctrl 与双路测试示例

在 `k3-rtthread.dts` 末尾、已有 `#include "k3-pinctrl.dtsi"` 之后添加以下板级覆盖；不要重复添加控制器节点。

```dts
/* COM260 排针 37：GPIO60，function 6，固定 1.8V IO。 */
&pwm18 {
    pinctrl-names = "default";
    pinctrl-0 = <&pwm18_1_cfg>;
    status = "okay";
};

/* COM260 排针 22：GPIO61，function 6，固定 1.8V IO。 */
&pwm19 {
    pinctrl-names = "default";
    pinctrl-0 = <&pwm19_1_cfg>;
    status = "okay";
};
```

测试的控制器和引脚应交由 RT-Smart 使用，确认 Linux 没有同时占用。启用节点会在 probe 时应用 pinctrl，但不会自动设置 PWM 周期或开启波形。

外部 IO 电源组需要按原理图声明 `power-source`，否则设置 `drive-strength` 时可能报错。例如 COM260 的 GPIO0 所在 IO 组使用 3.3V，可在板级覆盖中声明：

```dts
&pwm0_0_cfg {
    pwm0-0-pins {
        power-source = <3300>;
    };
};
```

不要对所有引脚统一填写 3300；GPIO60/61 属于固定 1.8V IO，不需要上述覆盖。

#### 排针可选映射

以下映射依据 COM260 排针图与当前 `k3-pinctrl.dtsi`，不能替代其他板型原理图。

| 普通 PWM | 排针 | GPIO | 复用组 | 功能号 |
| --- | --- | --- | --- | --- |
| PWM0 | 28 | 0 | `pwm0_0_cfg` | 3 |
| PWM1 | 27 | 1 | `pwm1_0_cfg` | 3 |
| PWM17 | 21 | 105 | `pwm17_2_cfg` | 6 |
| PWM18 | 37 | 60 | `pwm18_1_cfg` | 6 |
| PWM18 | 23 | 106 | `pwm18_2_cfg` | 6 |
| PWM19 | 22 | 61 | `pwm19_1_cfg` | 6 |
| PWM19 | 24 | 107 | `pwm19_2_cfg` | 6 |

同一路的不同复用组是输出位置选择，不是独立通道。此前排针 12/35 上的 R.PWM8/R.PWM9 属于 R 域，已从当前测试节点中移除。

### 编译与加载

在 SDK 根目录执行：

```bash
make rtthread && make uboot
```

`make rtthread` 编译 `rt-thread/`，生成 `bsp/spacemit/rtthread.elf`、`rtthread.bin`、`rtthread.map`；`make uboot` 将 RT-Smart 等组件打包到 SDK `output/u-boot-opensbi.itb`。

Linux 仍需使用配套 AMP 的 `Image.itb`，其设备树应保留共享内存、OpenAMP、时钟/复位代理配置。修改 RT PWM 不要求重新编译没有变化的 Linux。

已有开发环境可在连接开发板的 PC 上执行：

```bash
cd ~/k3
./flash.sh amp
```

运行前确认目标板已进入 Fastboot、仅有目标下载设备，并核对脚本引用的 FSBL、U-Boot/OpenSBI 和 Linux Image 是本次 SDK 产物。

## 示例使用

### API 介绍

应用调用框架 API，由框架调用 K3 驱动。返回值为 `RT_EOK` 表示成功，应用需要检查每一步错误。

```c
#include <rtthread.h>
#include <rtdevice.h>

static rt_err_t pwm18_start(void)
{
    struct rt_device_pwm *dev;
    rt_err_t err;

    dev = (struct rt_device_pwm *)rt_device_find("pwm18");
    if (!dev)
        return -RT_ENOSYS;

    err = rt_pwm_set(dev, 1, 1000000, 500000);
    if (err != RT_EOK)
        return err;

    return rt_pwm_enable(dev, 1);
}
/* 停止：rt_pwm_disable(dev, 1); */
```

### MSH 使用

```text
list device
pwm probe pwm18
pwm set 1 1000000 500000
pwm enable 1
pwm get 1
pwm disable 1
```

依次表示：列设备、选择控制器、配置 1 kHz/50%、开启、读回、关闭。使用另一个控制器前重新 `pwm probe pwm19`。`pwm set` 设置已停止的设备时不会自动启动输出。

`pwm` 是 RT-Thread 框架自带命令。当前 BSP 查看设备的命令为 `list device`。

## 应用开发

初始化阶段只获取资源、配置引脚并注册设备。首次设置/开启时检查 Linux 代理服务、开启时钟并释放复位，再写 PWM 寄存器。服务尚未就绪时返回 `-RT_EBUSY`，应用应等待后重试。

`k3_pwm_apply()` 负责配置和开启；独立 DISABLE 路径直接清零脉宽、释放时钟引用、更新状态，不依赖重新计算周期成功。`was_enabled` 保存调用前状态，保证配置失败时只撤销本次取得的时钟引用。

`GET` 的周期与脉宽有计数量化；不要把显示整数百分比作为精度判据。频率和占空比的最终验收应使用示波器。

## Debug 介绍

RT-Smart 端：

```text
list device
pinctrl_dump 60 2
cru_proxy service
cru_proxy clk state 2 40
cru_proxy clk state 2 60
```

后两条分别查看 PWM18 的功能时钟和总线时钟。APBC 代理 provider 为 2；PWMn 的功能时钟 ID 为 `22+n`，总线时钟 ID 为 `42+n`，来自 `spacemit,k3-syscon.h`。

Linux 端可检查：

```sh
ls /sys/bus/rpmsg/devices
cat /sys/kernel/debug/clk/clk_summary | grep -E 'pwm18|pwm19'
```

启用 PWM 后，代理通过 Linux `clk_prepare/clk_enable` 取得引用。Linux 的未使用时钟清理会跳过 `enable_count` 非零的时钟。不要绕过代理直接修改门控寄存器。

## 测试介绍

使用 RT-Thread 框架自带的 `pwm` 命令，在 RT-Smart 串口中调节占空比，并用示波器验证。测试档位为 **15%、50%、75%**，下文以 PWM18、目标频率 1 kHz 为例。测试 PWM19 时，将设备选择改成 `pwm probe pwm19`，并把探头移到对应引脚；通道参数仍为 1。

### 测试准备

1. 按前面的 DTS 示例启用控制器并配置输出引脚，重新编译加载固件。默认禁用的节点不会注册设备。
2. 等待 Linux 启动、时钟和复位代理服务就绪，进入 RT-Smart 的 MSH。
3. 按示例配置，PWM18 探头接排针 37（GPIO60），PWM19 接排针 22（GPIO61）；地线就近接 GND。这两组引脚为固定 1.8V IO。
4. 探头和示波器的倍率保持一致，使用直流耦合；信号线和地线尽量短。此前长接线造成边沿尖峰，缩短后波形恢复正常。

以下命令均在 **RT-Smart 串口**中执行，不是在 Linux shell 或 PC 终端中执行。

### 检查设备注册和引脚复用

```text
list device
pinctrl_dump 60 2
pwm probe pwm18
pwm disable 1
```

设备列表应出现已启用的 `pwm18` / `pwm19`，并显示为 `PWM Device`；按本文双路配置，GPIO60/61 的 FUNC 应为 6。选择 PWM18 后先关闭输出，再开始测试。

测试固件曾验证 PWM0～19 共 20 个普通 PWM 全部注册成功。该结果属于全节点启用的测试配置，当前默认禁用节点的配置不应直接期待 20 个设备。

### 15% 占空比

```text
pwm set 1 1000000 150000
pwm enable 1
pwm get 1
```

目标周期为 1 ms，高电平为 150 μs，低电平为 850 μs。观察示波器的频率、正占空比和高低电平，并保存照片。

> **照片预留 1：15% 占空比示波器波形**
>
> 在此插入已拍摄的 15% 波形照片。注明实际测试设备、排针及示波器读数。
>
> 设备／排针：________；实测频率：________；实测占空比：________。

<!-- 在此插入 15% 占空比测试照片 -->

### 50% 占空比

保持设备选中及输出开启，修改脉宽：

```text
pwm set 1 1000000 500000
pwm get 1
```

目标周期仍为 1 ms，高、低电平各为 500 μs。此时应呈现约 50% 占空比的方波。

### 75% 占空比

```text
pwm set 1 1000000 750000
pwm get 1
```

目标周期仍为 1 ms，高电平为 750 μs，低电平为 250 μs。

### 结果记录和结束测试

| 目标占空比 | period 参数（ns） | pulse 参数（ns） | 理想高电平时间 |
| --- | --- | --- | --- |
| 15% | 1000000 | 150000 | 150 μs |
| 50% | 1000000 | 500000 | 500 μs |
| 75% | 1000000 | 750000 | 750 μs |

三个档位应保持频率约 1 kHz，高电平宽度依次增加。上述时间为请求值，硬件计数存在量化误差；`pwm get` 的读回参数和示波器实测值需分别记录，不要只看命令显示的整数百分比。

测试结束，关闭当前选中的设备：

```text
pwm disable 1
```

若同时测过两路，分别选中并关闭：

```text
pwm probe pwm18
pwm disable 1
pwm probe pwm19
pwm disable 1
```

## FAQ

**节点启用后为什么找不到设备？** 检查别名、`compatible`、框架/驱动配置和启动日志。pinctrl 应用失败会导致 probe 失败，尤其注意外部 IO 组的 `power-source`。

**为什么能注册却不能设置？** 注册不需要开启功能时钟；设置需要 Linux 时钟和复位 RPMsg 服务已就绪。

**为什么 50% 显示为 49%？** 计数与纳秒读回的取整，加上命令百分比向下截断。查看 period/pulse 或示波器。

**为什么不把 disable 直接写成 apply(false)？** apply 还要检查参数和计算计数；关闭操作只需停输出、关时钟。关闭路径不应被配置检查阻断。

**如何判断是普通 PWM 还是 RPWM？** 看设备树标签、寄存器和时钟 provider，不根据数字相同判断。当前驱动节点命名 `pwm0～19` 对应普通 AP PWM。
