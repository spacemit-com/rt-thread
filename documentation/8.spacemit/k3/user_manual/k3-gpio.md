# K3 GPIO 使用说明

K3 GPIO 驱动通过 RT-Thread pin API 提供 4 个 bank、共 128 条 GPIO line。GPIO line 编号为 `0..127`，每个 bank 包含 32 条 line。

驱动文件：`bsp/spacemit/driver/gpio/gpio-k3.c`

## 配置项

启用 `bsp/spacemit/driver/Kconfig` 中的配置项：

```kconfig
CONFIG_BSP_USING_GPIO=y
```

设备树中的 GPIO provider 节点使用以下配置：

```dts
gpio: gpio@d4019000 {
    compatible = "spacemit,k3-gpio";
    reg = <0x0 0xd4019000 0x0 0x800>;
    #address-cells = <0>;
    #interrupt-cells = <2>;
    interrupt-controller;
    gpio-controller;
    #gpio-cells = <2>;
    status = "okay";
};
```

`#gpio-cells = <2>` 表示 GPIO 引用包含两个 cell：line 编号和 flags。flags 使用通用 GPIO binding 定义的 active level、pull 和 open-drain 标志。

K3 设备树默认带有：

```dts
spacemit,m-mode-gpio-dispatcher;
```

该属性启用 M-mode GPIO 中断 relay。使用该模式时，OpenSBI 必须提供对应的 vendor SBI GPIO route extension。未配置该属性时，驱动使用 GPIO controller 的聚合中断。

## GPIO line 编号

GPIO line 按 bank 顺序编号：

| Bank | line 范围 | bit 范围 |
|---|---:|---:|
| GPIO bank 0 | 0–31 | 0–31 |
| GPIO bank 1 | 32–63 | 0–31 |
| GPIO bank 2 | 64–95 | 0–31 |
| GPIO bank 3 | 96–127 | 0–31 |

例如，line 26 属于 bank 0 的 bit 26，line 70 属于 bank 2 的 bit 6。

GPIO line 必须同时配置为 GPIO function。pinctrl 配置示例：

```dts
gpio26_cfg: gpio26-cfg {
    gpio26-pins {
        pinmux = <K3_PADCONF(26, 0)>;
        bias-pull-up;
        power-source = <3300>;
    };
};
```

## RT-Thread pin API

K3 GPIO 通过 RT-Thread 全局 pin API 使用：

```c
#include <rtdevice.h>

#define GPIO_LINE 26

static void gpio_example(void)
{
    rt_pin_mode(GPIO_LINE, PIN_MODE_OUTPUT);
    rt_pin_write(GPIO_LINE, PIN_HIGH);

    rt_pin_write(GPIO_LINE, PIN_LOW);
    rt_pin_mode(GPIO_LINE, PIN_MODE_INPUT);

    if (rt_pin_read(GPIO_LINE) == PIN_HIGH)
    {
        /* input is high */
    }
}
```

支持的模式：

| API 参数 | 行为 |
|---|---|
| `PIN_MODE_OUTPUT` | 输出 |
| `PIN_MODE_OUTPUT_OD` | 开漏输出；K3 GPIO 驱动设置输出方向，电气上下拉由 pinctrl 配置 |
| `PIN_MODE_INPUT` | 输入 |
| `PIN_MODE_INPUT_PULLUP` | 输入；方向由 GPIO 驱动设置，上拉由 pinctrl 配置 |
| `PIN_MODE_INPUT_PULLDOWN` | 输入；方向由 GPIO 驱动设置，下拉由 pinctrl 配置 |

`rt_pin_write()` 使用 GPIO 的 set/clear 寄存器，只修改目标 line。`rt_pin_read()` 读取 GPIO level 寄存器。

## 设备树 GPIO 引用

设备驱动可以通过 `gpios` 或带功能名的 `<name>-gpios` 属性引用 GPIO：

```dts
reset-gpios = <&gpio 26 GPIO_ACTIVE_LOW>;
irq-gpios = <&gpio 27 GPIO_ACTIVE_HIGH>;
```

RT-Thread OFW pin 框架使用第一个 cell 作为 GPIO line，并将其转换为 RT-Thread pin 编号。GPIO 引用的使用方式取决于消费方驱动。

GPIO 引用的常用属性名包括 `reset-gpios`、`enable-gpios` 和 `irq-gpios`。GPIO 的 mode、active value 和 pull 配置需要由消费方驱动处理；pinctrl 属性不由 `rt_pin_mode()` 自动修改。

## GPIO 中断

K3 GPIO 只支持边沿中断：

```c
static void gpio_irq_callback(void *args)
{
    /* handle GPIO edge */
}

static void gpio_irq_example(void)
{
    rt_pin_mode(GPIO_LINE, PIN_MODE_INPUT);
    rt_pin_attach_irq(GPIO_LINE, PIN_IRQ_MODE_RISING,
                      gpio_irq_callback, RT_NULL);
    rt_pin_irq_enable(GPIO_LINE, PIN_IRQ_ENABLE);

    /* Disable when the interrupt is no longer needed. */
    rt_pin_irq_enable(GPIO_LINE, PIN_IRQ_DISABLE);
    rt_pin_detach_irq(GPIO_LINE);
}
```

支持的中断模式：

| 模式 | 触发条件 |
|---|---|
| `PIN_IRQ_MODE_RISING` | 上升沿 |
| `PIN_IRQ_MODE_FALLING` | 下降沿 |
| `PIN_IRQ_MODE_RISING_FALLING` | 上升沿和下降沿 |

`PIN_IRQ_MODE_HIGH_LEVEL` 和 `PIN_IRQ_MODE_LOW_LEVEL` 不受 K3 GPIO 驱动支持。

调用顺序为：先设置 `rt_pin_attach_irq()`，再调用 `rt_pin_irq_enable()`。启用中断前没有设置边沿模式时，驱动返回错误。

## 两种中断路径

### M-mode relay

设备树包含 `spacemit,m-mode-gpio-dispatcher` 时：

- GPIO edge 状态和 route 由 M-mode firmware 管理。
- RT-Thread 为每条启用的 GPIO line 分配一个 IMSIC EIID。
- `rt_pin_irq_enable()` 注册 GPIO line 到当前 hart 的 route。
- 修改已注册 line 的边沿模式会返回 `-RT_EBUSY`，需先禁用并重新配置。
- 执行 `gpio_relay` 可查看已注册 route。

```text
gpio_relay
```

### 聚合中断

不包含 `spacemit,m-mode-gpio-dispatcher` 时：

- GPIO provider 必须提供一个父中断。
- 四个 bank 共用该 controller 中断。
- 驱动根据 `GEDR` 找到 pending line，并调用对应回调。
- 第一条 GPIO line 启用时打开父中断，最后一条 line 禁用时关闭父中断。

## 注意

- GPIO line 范围为 `0..127`。超出范围的 mode、read、write 或 IRQ 操作会失败或被忽略。
- GPIO 方向由 GPIO 驱动设置；上下拉属于 MFPR pinctrl 配置，不由 `rt_pin_mode()` 修改。
- K3 GPIO 只接受 edge IRQ。level IRQ 配置会返回 `-RT_ENOSYS`。
- 启用 M-mode relay 时，如果 SBI extension 不存在，GPIO provider probe 失败。
- M-mode relay 路径下，同一 line 已注册 route 时不能直接切换 edge 类型。
- GPIO 功能复用和 IO rail 电压必须在 pinctrl 配置组中正确设置。

## 参考

- `bsp/spacemit/driver/gpio/gpio-k3.c`
- `bsp/spacemit/board/k3/k3-rtthread.dts`
- `bsp/spacemit/board/k3/k3-pinctrl.dtsi`
- `components/drivers/pin/dev_pin.c`
- `components/drivers/pin/dev_pin_dm.c`
- `components/drivers/include/drivers/dev_pin.h`
