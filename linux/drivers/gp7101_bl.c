// SPDX-License-Identifier: GPL-2.0
/*
 * GP7101 I2C 转 PWM 背光控制器驱动（Linux backlight 子系统）
 *
 * 硬件连接：GP7101 挂在 MIPI 屏同一路 I2C 总线上，7 位地址 0x58。
 * 寄存器（按数据手册）：
 *   0x03  8 位 PWM 占空比，写 1 字节（0x00~0xFF），亮度线性变化
 *   0x02  16 位 PWM 模式（本驱动未用）
 *
 * 设备树示例：
 *   &i2c1 {
 *       status = "okay";
 *       gp7101_backlight: backlight@58 {
 *           compatible = "gp7101-backlight";
 *           reg = <0x58>;
 *           max-brightness-levels = <255>;
 *           default-brightness-level = <128>;
 *       };
 *   };
 *   // 屏幕面板节点中：backlight = <&gp7101_backlight>;
 *
 * 说明：本驱动编译为可加载模块（out-of-tree），不修改内核自带 pwm-backlight。
 * 若板卡同时保留 pwm-backlight 节点，请确认不会有两个背光设备争用 /sys/class/backlight。
 */
#include <linux/backlight.h>
#include <linux/err.h>
#include <linux/fb.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/version.h>

#define GP7101_REG_PWM_8BIT 0x03

struct gp7101_bl {
	struct i2c_client *client;
};

/* 单次 2 字节 I2C 写事务：[寄存器 0x03][PWM 值] */
static int gp7101_write_pwm(struct gp7101_bl *priv, u8 pwm)
{
	u8 buf[2] = { GP7101_REG_PWM_8BIT, pwm };
	struct i2c_msg msg = {
		.addr = priv->client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret = i2c_transfer(priv->client->adapter, &msg, 1);

	if (ret == 1)
		return 0;
	if (ret < 0)
		return ret;
	return -EIO;
}

static int gp7101_bl_update_status(struct backlight_device *bl)
{
	struct gp7101_bl *priv = bl_get_data(bl);
	int brightness = bl->props.brightness;
	int max = bl->props.max_brightness > 0 ? bl->props.max_brightness : 255;
	u8 pwm;

	/* 息屏 / 挂起时关背光 */
	if (bl->props.power != FB_BLANK_UNBLANK ||
	    bl->props.fb_blank != FB_BLANK_UNBLANK ||
	    (bl->props.state & (BL_CORE_SUSPENDED | BL_CORE_FBBLANK)))
		brightness = 0;

	if (brightness < 0)
		brightness = 0;
	if (brightness > max)
		brightness = max;

	/* 把 0..max_brightness 线性映射到 0..255 的 8 位 PWM */
	pwm = (u8)((brightness * 255 + max / 2) / max);
	return gp7101_write_pwm(priv, pwm);
}

static const struct backlight_ops gp7101_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = gp7101_bl_update_status,
};

static int gp7101_bl_probe_common(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct backlight_properties props;
	struct backlight_device *bl;
	struct gp7101_bl *priv;
	u32 max_level = 255;
	u32 def_level = 128;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(dev, "I2C adapter 不支持 I2C 传输\n");
		return -EOPNOTSUPP;
	}

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->client = client;
	i2c_set_clientdata(client, priv);

	/* 兼容厂商常见的 max-brightness-levels 与标准 max-brightness 两种写法 */
	if (of_property_read_u32(dev->of_node, "max-brightness-levels", &max_level) &&
	    of_property_read_u32(dev->of_node, "max-brightness", &max_level))
		max_level = 255;
	of_property_read_u32(dev->of_node, "default-brightness-level", &def_level);
	if (max_level == 0 || max_level > 255)
		max_level = 255;
	if (def_level > max_level)
		def_level = max_level;

	memset(&props, 0, sizeof(props));
	props.type = BACKLIGHT_RAW;
	props.max_brightness = max_level;
	props.brightness = def_level;

	bl = devm_backlight_device_register(dev, "gp7101-backlight", dev, priv,
					    &gp7101_bl_ops, &props);
	if (IS_ERR(bl)) {
		dev_err(dev, "注册 backlight 设备失败: %ld\n", PTR_ERR(bl));
		return PTR_ERR(bl);
	}

	/* 上电立即按 default-brightness-level 点亮背光 */
	backlight_update_status(bl);
	dev_info(dev, "GP7101 backlight @0x%02x: max=%u default=%u\n",
		 client->addr, max_level, def_level);
	return 0;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 3, 0)
static int gp7101_bl_probe(struct i2c_client *client)
{
	return gp7101_bl_probe_common(client);
}
#else
static int gp7101_bl_probe(struct i2c_client *client,
			   const struct i2c_device_id *id)
{
	(void)id;
	return gp7101_bl_probe_common(client);
}
#endif

static const struct i2c_device_id gp7101_bl_id[] = {
	{ "gp7101-backlight", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, gp7101_bl_id);

static const struct of_device_id gp7101_bl_of_match[] = {
	{ .compatible = "gp7101-backlight" },
	{ }
};
MODULE_DEVICE_TABLE(of, gp7101_bl_of_match);

static struct i2c_driver gp7101_bl_driver = {
	.driver = {
		.name = "gp7101-backlight",
		.of_match_table = gp7101_bl_of_match,
	},
	.probe = gp7101_bl_probe,
	.id_table = gp7101_bl_id,
};
module_i2c_driver(gp7101_bl_driver);

MODULE_DESCRIPTION("GP7101 I2C PWM backlight driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("i2c:gp7101-backlight");
