# K3 pinctrl 使用说明

K3 pinctrl 驱动负责配置 MFPR 寄存器中的 pinmux、上下拉、驱动能力和 IO 电源电压。外设节点通过 `pinctrl-names` 和 `pinctrl-N` 引用 pinctrl 配置组。

驱动文件：`bsp/spacemit/driver/pinctrl/pinctrl-k3.c`

## 配置项

启用 `bsp/spacemit/driver/Kconfig` 中的配置项：

```kconfig
CONFIG_BSP_USING_PINCTRL=y
```

该配置会启用 RT-Thread pinctrl 框架和 syscon 支持。

设备树中的 provider 节点使用以下 compatible：

```dts
pinctrl: pinctrl@d401e000 {
    compatible = "spacemit,k3-pinctrl";
    reg = <0x0 0xd401e000 0x0 0x400>,
          <0x0 0xd401e800 0x0 0x34>;
    spacemit,apbc = <&syscon_apbc 0x50>;
    hwlocks = <&hwspinlock 0>, <&hwspinlock 1>;
};
```

两个 `reg` 区域分别对应 MFPR 寄存器和 IO power domain 寄存器。`spacemit,apbc` 和 `hwlocks` 用于 IO 电源域配置时的访问控制。

## pinmux 编码

K3 使用以下宏编码一个 pin：

```dts
#define K3_PADCONF(pin, func) (((pin) << 16) | (func))
```

- `pin`：K3 pad 编号，范围为 `0..163`。
- `func`：MFPR mux 功能值，范围为 `0..7`。
- `pinmux`：一个或多个编码后的 32-bit cell。

例如，UART0 使用 pad 149 和 150 的 function 2：

```dts
uart0_0_cfg: uart0-0-cfg {
    uart0-0-pins {
        pinmux = <K3_PADCONF(149, 2)>,
                 <K3_PADCONF(150, 2)>;
        bias-pull-up;
        drive-strength = <25>;
    };
};
```

pinmux 配置组由外设节点引用：

```dts
uart0: serial@d4017000 {
    compatible = "spacemit,k3-uart";
    pinctrl-names = "default";
    pinctrl-0 = <&uart0_0_cfg>;
    status = "okay";
};
```

`pinctrl-names` 中的字符串与 `pinctrl-N` 的序号对应。DTS 只描述配置组，写入 MFPR 需要由 platform probe 或外设驱动调用 pinctrl apply 接口。通用 platform probe 会尝试应用 `default` 配置，但会忽略失败返回值；需要保证 pinmux 已应用的外设驱动应自行调用接口并检查返回值。

驱动可以在 probe 或资源初始化阶段应用 `default` 配置：

```c
static rt_err_t k3_device_init_resources(struct rt_device *dev)
{
    rt_err_t err;

    err = rt_pin_ctrl_confs_apply_by_name(dev, "default");
    if (err)
    {
        return err;
    }

    return RT_EOK;
}
```

接口声明位于 `components/drivers/include/drivers/dev_pin.h`。传入 `RT_NULL` 时，`rt_pin_ctrl_confs_apply_by_name()` 使用名称 `default`。也可以通过序号调用 `rt_pin_ctrl_confs_apply(dev, 0)`。

## 配置属性

### `bias-pull-up`

启用上拉。属性可以不带值，也可以带值 `1`：

```dts
bias-pull-up;
```

驱动默认启用 strong pull。带值 `0` 时只启用普通上拉。

### `bias-pull-down`

启用下拉：

```dts
bias-pull-down;
```

### `bias-disable`

关闭上下拉：

```dts
bias-disable;
```

同一个 pin 节点只能配置 `bias-pull-up`、`bias-pull-down`、`bias-disable` 中的一项。多个属性同时存在时，配置会失败。

### `drive-strength`

以 mA 为单位设置驱动能力：

```dts
drive-strength = <25>;
```

驱动根据 pad 的 IO rail 选择 1.8 V 或 3.3 V 的离散档位，并选择不低于请求值的档位。请求值超过最大档位时使用最大档位。

### `power-source`

声明外部 IO rail 电压，单位为 mV：

```dts
power-source = <3300>;
```

支持的值为 `1800` 和 `3300`。GPIO、MMC、QSPI 等使用外部 IO rail 的 pad，在同时配置 `drive-strength` 时必须提供 `power-source`。固定 1.8 V 的 pad 不需要配置该属性。

示例：

```dts
&ruart0_3_cfg {
    ruart0-0-pins {
        power-source = <3300>;
    };
};
```

## GPIO 复用示例

pad 26 配置为 GPIO function 0，并启用上拉：

```dts
touchpad_int_cfg: touchpad-int-cfg {
    touchpad-int-pins {
        pinmux = <K3_PADCONF(26, 0)>;
        bias-pull-up;
        power-source = <3300>;
    };
};
```

外设节点引用该配置组：

```dts
touchpad: touchpad@0 {
    pinctrl-names = "default";
    pinctrl-0 = <&touchpad_int_cfg>;
};
```

## 查看运行时配置

启用 FinSH MSH 后，可以使用 `pinctrl_dump` 读取 MFPR 当前状态：

```text
pinctrl_dump
pinctrl_dump 26
pinctrl_dump 26 1
```

参数含义：

| 命令 | 含义 |
|---|---|
| `pinctrl_dump` | 输出所有有效 pad |
| `pinctrl_dump <first>` | 从指定 pad 开始输出到 pad 163 |
| `pinctrl_dump <first> <count>` | 输出指定数量的 pad |

该命令只读 MFPR 状态，不修改 pinmux、bias、drive、IO rail 或 GPIO IRQ 配置。

## 注意

- `pinmux` 缺失、长度不是 32-bit cell 的整数倍、pad 超出 `0..163` 或 mux 超出 `0..7` 时，配置组应用失败。
- 外部 IO rail 配置 `drive-strength` 时缺少 `power-source`，配置组应用失败。
- `drive-strength = <0>` 不受支持。
- pinctrl 只配置 pad 属性。GPIO 的输入、输出和中断由 K3 GPIO 驱动及 RT-Thread pin API 完成。

## 参考

- `bsp/spacemit/driver/pinctrl/pinctrl-k3.c`
- `bsp/spacemit/board/k3/k3-pinctrl.dtsi`
- `bsp/spacemit/board/k3/k3-rtthread.dts`
- `components/drivers/pinctrl/pinctrl.c`
