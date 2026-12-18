// SPDX-License-Identifier: GPL-2.0
/*
 * GX Touch —— GT911 兼容电容触摸屏 I2C 驱动（Linux input 子系统，MT protocol B）
 *
 * 功能：
 *   - 16 位寄存器地址读写；上电复位时序（reset-gpios / irq-gpios 选择 I2C 地址）
 *   - 中断线程读取状态寄存器 0x814E 与最多 5 点坐标（0x814F 起每点 8 字节）
 *   - 通过 input_mt_slot / input_mt_report_slot_state 上报多点触摸
 *   - 支持设备树 touchscreen-size-x/y、touchscreen-swapped-x-y、inverted-x/y
 *
 * 设备树示例（挂在触摸所在的 I2C 总线，地址按硬件跳线/复位时序选择 0x5D 或 0x14）：
 *   &i2c1 {
 *       status = "okay";
 *       gx_touch: touch@5d {
 *           compatible = "edgecam,gx-touch";
 *           reg = <0x5d>;
 *           interrupt-parent = <&gpio0>;
 *           interrupts = <RK_PB0 IRQ_TYPE_LEVEL_LOW>;
 *           reset-gpios = <&gpio0 RK_PB1 GPIO_ACTIVE_LOW>;
 *           irq-gpios = <&gpio0 RK_PB0 GPIO_ACTIVE_HIGH>;   // 可选：复位期间驱动 INT 选地址
 *           touchscreen-size-x = <800>;
 *           touchscreen-size-y = <480>;
 *           touchscreen-swapped-x-y;                         // 按屏幕方向可选
 *           // touchscreen-inverted-x; touchscreen-inverted-y;
 *       };
 *   };
 *
 * 注：若内核已启用自带 goodix 驱动（CONFIG_TOUCHSCREEN_GOODIX），请将其关闭或确保
 * 设备树 compatible 不匹配 goodix，以免两个驱动抢同一个 I2C 设备。
 */
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/version.h>

#define GX_MAX_TOUCHES 5
#define GX_REG_STATUS 0x814E
#define GX_REG_POINT1 0x814F
#define GX_REG_PID 0x8140

struct gx_touch {
	struct i2c_client *client;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *irq_gpio;
	int max_x;
	int max_y;
	bool swap_xy;
	bool invert_x;
	bool invert_y;
};

static int gx_read(struct gx_touch *ts, u16 reg, u8 *buf, size_t len)
{
	struct i2c_client *client = ts->client;
	u8 addr[2] = { (u8)(reg >> 8), (u8)(reg & 0xff) };
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = sizeof(addr),
			.buf = addr,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret = i2c_transfer(client->adapter, msgs, 2);

	if (ret == 2)
		return 0;
	if (ret < 0)
		return ret;
	return -EIO;
}

static int gx_write_u8(struct gx_touch *ts, u16 reg, u8 val)
{
	u8 buf[3] = { (u8)(reg >> 8), (u8)(reg & 0xff), val };
	struct i2c_msg msg = {
		.addr = ts->client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret = i2c_transfer(ts->client->adapter, &msg, 1);

	if (ret == 1)
		return 0;
	if (ret < 0)
		return ret;
	return -EIO;
}

static int gx_reset(struct gx_touch *ts)
{
	/*
	 * GT911 在复位释放瞬间采样 INT 引脚电平决定 I2C 从地址：
	 *   INT 为低 -> 0x5D；INT 为高 -> 0x14（以实际芯片数据手册为准）。
	 * 若硬件已用电阻固定地址，可去掉 irq-gpios，仅保留复位时序。
	 */
	if (ts->irq_gpio) {
		bool want_high = (ts->client->addr == 0x14);
		int ret = gpiod_direction_output(ts->irq_gpio, want_high ? 1 : 0);
		if (ret)
			return ret;
	}
	if (ts->reset_gpio) {
		gpiod_set_value_cansleep(ts->reset_gpio, 1); /* 复位有效 */
		msleep(10);
		gpiod_set_value_cansleep(ts->reset_gpio, 0); /* 释放复位 */
		msleep(60);
	} else {
		msleep(20);
	}
	if (ts->irq_gpio) {
		int ret = gpiod_direction_input(ts->irq_gpio);
		if (ret)
			return ret;
	}
	return 0;
}

static irqreturn_t gx_irq_handler(int irq, void *dev_id)
{
	struct gx_touch *ts = dev_id;
	struct input_dev *input = ts->input;
	u8 status = 0;
	u8 data[GX_MAX_TOUCHES * 8];
	int count, i, ret;

	ret = gx_read(ts, GX_REG_STATUS, &status, 1);
	if (ret)
		return IRQ_HANDLED;
	/* bit7 = 1 表示坐标缓冲就绪；低 4 位为触摸点数 */
	if (!(status & 0x80))
		return IRQ_HANDLED;

	count = status & 0x0f;
	if (count > GX_MAX_TOUCHES)
		count = GX_MAX_TOUCHES;

	if (count > 0) {
		ret = gx_read(ts, GX_REG_POINT1, data, (size_t)count * 8);
		if (ret)
			count = 0;
	}

	for (i = 0; i < GX_MAX_TOUCHES; i++) {
		input_mt_slot(input, i);
		if (i < count) {
			const u8 *p = &data[i * 8];
			int x = p[1] | (p[2] << 8);
			int y = p[3] | (p[4] << 8);

			if (ts->swap_xy) {
				int tmp = x;
				x = y;
				y = tmp;
			}
			if (ts->invert_x)
				x = ts->max_x - x;
			if (ts->invert_y)
				y = ts->max_y - y;
			x = clamp(x, 0, ts->max_x);
			y = clamp(y, 0, ts->max_y);

			input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
			input_report_abs(input, ABS_MT_POSITION_X, x);
			input_report_abs(input, ABS_MT_POSITION_Y, y);
			input_report_abs(input, ABS_MT_TOUCH_MAJOR, 8);
		} else {
			input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
		}
	}
	input_mt_sync_frame(input);
	input_sync(input);

	/* 清状态寄存器，允许 GT911 写入下一帧坐标 */
	gx_write_u8(ts, GX_REG_STATUS, 0x00);
	return IRQ_HANDLED;
}

static void gx_input_unregister(void *data)
{
	input_unregister_device(data);
}

static int gx_touch_probe_common(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gx_touch *ts;
	struct input_dev *input;
	u8 pid[5] = { 0 };
	u32 max_x = 0, max_y = 0;
	int error;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;
	i2c_set_clientdata(client, ts);

	ts->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio)) {
		dev_err(dev, "获取 reset-gpios 失败: %ld\n", PTR_ERR(ts->reset_gpio));
		return PTR_ERR(ts->reset_gpio);
	}
	ts->irq_gpio = devm_gpiod_get_optional(dev, "irq", GPIOD_OUT_LOW);
	if (IS_ERR(ts->irq_gpio)) {
		dev_err(dev, "获取 irq-gpios 失败: %ld\n", PTR_ERR(ts->irq_gpio));
		return PTR_ERR(ts->irq_gpio);
	}

	/* 上电复位并选择 I2C 地址 */
	error = gx_reset(ts);
	if (error) {
		dev_err(dev, "触摸复位时序失败: %d\n", error);
		return error;
	}

	/* 读 Product ID（0x8140..0x8144），用于确认 I2C 通信与芯片型号 */
	error = gx_read(ts, GX_REG_PID, pid, 4);
	if (error) {
		dev_err(dev, "读取触摸芯片 ID 失败 @0x%02x: %d（检查 I2C 地址/复位/上拉）\n",
			client->addr, error);
		return error;
	}
	pid[4] = '\0';
	if (pid[0] != '9')
		dev_warn(dev, "未识别到 GT911 前缀，Product ID=\"%s\"（继续尝试）\n", pid);
	else
		dev_info(dev, "触摸芯片 Product ID: %s\n", pid);

	if (of_property_read_u32(dev->of_node, "touchscreen-size-x", &max_x) ||
	    of_property_read_u32(dev->of_node, "touchscreen-size-y", &max_y)) {
		dev_err(dev, "设备树缺少 touchscreen-size-x / touchscreen-size-y\n");
		return -EINVAL;
	}
	ts->max_x = (int)max_x;
	ts->max_y = (int)max_y;
	ts->swap_xy = device_property_read_bool(dev, "touchscreen-swapped-x-y");
	ts->invert_x = device_property_read_bool(dev, "touchscreen-inverted-x");
	ts->invert_y = device_property_read_bool(dev, "touchscreen-inverted-y");

	if (client->irq <= 0) {
		dev_err(dev, "缺少中断号（请在设备树 interrupts 中描述触摸 INT）\n");
		return -EINVAL;
	}

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = "gx-touch";
	input->id.bustype = BUS_I2C;
	input->dev.parent = dev;

	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	error = input_mt_init_slots(input, GX_MAX_TOUCHES, INPUT_MT_DIRECT);
	if (error) {
		dev_err(dev, "input_mt_init_slots 失败: %d\n", error);
		return error;
	}

	error = devm_request_threaded_irq(dev, client->irq, NULL, gx_irq_handler,
					  IRQF_ONESHOT, dev_name(dev), ts);
	if (error) {
		dev_err(dev, "申请触摸中断失败: %d\n", error);
		return error;
	}

	error = input_register_device(input);
	if (error) {
		dev_err(dev, "注册 input 设备失败: %d\n", error);
		return error;
	}
	error = devm_add_action_or_reset(dev, gx_input_unregister, input);
	if (error)
		return error;

	dev_info(dev, "GX touch ready @0x%02x: %dx%d, irq=%d\n",
		 client->addr, ts->max_x, ts->max_y, client->irq);
	return 0;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 3, 0)
static int gx_touch_probe(struct i2c_client *client)
{
	return gx_touch_probe_common(client);
}
#else
static int gx_touch_probe(struct i2c_client *client,
			  const struct i2c_device_id *id)
{
	(void)id;
	return gx_touch_probe_common(client);
}
#endif

static const struct i2c_device_id gx_touch_id[] = {
	{ "gx-touch", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, gx_touch_id);

static const struct of_device_id gx_touch_of_match[] = {
	{ .compatible = "edgecam,gx-touch" },
	{ }
};
MODULE_DEVICE_TABLE(of, gx_touch_of_match);

static struct i2c_driver gx_touch_driver = {
	.driver = {
		.name = "gx-touch",
		.of_match_table = gx_touch_of_match,
	},
	.probe = gx_touch_probe,
	.id_table = gx_touch_id,
};
module_i2c_driver(gx_touch_driver);

MODULE_DESCRIPTION("GT911-compatible I2C capacitive touchscreen driver (MT protocol B)");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("i2c:gx-touch");
