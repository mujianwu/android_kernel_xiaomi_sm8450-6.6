// SPDX-License-Identifier: GPL-2.0-only
/*
 * Backlight driver for the Kinetic KTZ8866
 *
 * Copyright (C) 2022, 2023 Jianhua Lu <lujianhua000@gmail.com>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define DEFAULT_BRIGHTNESS 1500
#define MAX_BRIGHTNESS 2047
#define REG_MAX 0x15

/* reg */
#define DEVICE_ID 0x01
#define BL_CFG1 0x02
#define BL_CFG2 0x03
#define BL_BRT_LSB 0x04
#define BL_BRT_MSB 0x05
#define BL_EN 0x08
#define LCD_BIAS_CFG1 0x09
#define LCD_BIAS_CFG2 0x0A
#define LCD_BIAS_CFG3 0x0B
#define LCD_BOOST_CFG 0x0C
#define OUTP_CFG 0x0D
#define OUTN_CFG 0x0E
#define FLAG 0x0F
#define BL_OPTION1 0x10
#define BL_OPTION2 0x11
#define PWM2DIG_LSBs 0x12
#define PWM2DIG_MSBs 0x13
#define BL_DIMMING 0x14
#define PWM_RAMP_TIME 0x15

/* definition */
#define BL_EN_BIT BIT(6)
#define LCD_BIAS_EN 0x9F
#define PWM_HYST 0x5

struct ktz8866 {
	struct i2c_client *client;
	struct regmap *regmap;
	bool led_on;
	u32 off_delay_ms;
	struct regulator_bulk_data supplies[2];
	bool supplies_on;
	u32 *levels;
	struct gpio_desc *enable_gpio;
};

static const struct regmap_config ktz8866_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = REG_MAX,
};

static int ktz8866_write(struct ktz8866 *ktz, unsigned int reg,
			 unsigned int val)
{
	return regmap_write(ktz->regmap, reg, val);
}

static int ktz8866_update_bits(struct ktz8866 *ktz, unsigned int reg,
			       unsigned int mask, unsigned int val)
{
	return regmap_update_bits(ktz->regmap, reg, mask, val);
}

static int ktz8866_backlight_update_status(struct backlight_device *backlight_dev)
{
	struct ktz8866 *ktz = bl_get_data(backlight_dev);
	unsigned int brightness = backlight_get_brightness(backlight_dev);

	bool power_on;
	int ret;

	if (ktz->levels)
		brightness = ktz->levels[brightness];
	power_on = brightness && !ktz->supplies_on;

	if (power_on) {
		ret = regulator_bulk_enable(ARRAY_SIZE(ktz->supplies), ktz->supplies);
		if (ret)
			return ret;
		ktz->supplies_on = true;
	}

	if (!brightness) {
		ret = ktz8866_update_bits(ktz, BL_EN, BL_EN_BIT, 0);
		if (ret)
			goto error;
		if (ktz->led_on && ktz->off_delay_ms)
			msleep(ktz->off_delay_ms);
	}

	ret = ktz8866_write(ktz, BL_BRT_LSB, brightness & 0x7);
	if (ret)
		goto error;
	ret = ktz8866_write(ktz, BL_BRT_MSB, (brightness >> 3) & 0xFF);
	if (ret)
		goto error;

	if (brightness) {
		ret = ktz8866_update_bits(ktz, BL_EN, BL_EN_BIT, BL_EN_BIT);
		if (ret)
			goto error;
	}
	ktz->led_on = brightness > 0;
	if (!brightness && ktz->supplies_on) {
		ret = regulator_bulk_disable(ARRAY_SIZE(ktz->supplies), ktz->supplies);
		if (ret)
			return ret;
		ktz->supplies_on = false;
	}

	return 0;
error:
	if (power_on && !regulator_bulk_disable(ARRAY_SIZE(ktz->supplies), ktz->supplies))
		ktz->supplies_on = false;
	return ret;
}

static const struct backlight_ops ktz8866_backlight_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = ktz8866_backlight_update_status,
};

static int ktz8866_init(struct ktz8866 *ktz)
{
	struct device_node *np = ktz->client->dev.of_node;
	unsigned int val;
	int ret;

	if (of_property_read_u32(np, "current-num-sinks", &val))
		val = 6;
	if (val < 1 || val > 6)
		return -EINVAL;
	ret = ktz8866_write(ktz, BL_EN, BIT(val) - 1);
	if (ret)
		return ret;

	if (!of_property_read_u32(np, "kinetic,current-ramp-delay-ms", &val)) {
		if (!val || val > 640)
			return -EINVAL;
		if (val <= 128)
			val = BIT(7) | (ilog2(val) << 3) | PWM_HYST;
		else
			val = BIT(7) | ((5 + val / 64) << 3) | PWM_HYST;
		ret = ktz8866_write(ktz, BL_CFG2, val);
		if (ret)
			return ret;
	}

	if (!of_property_read_u32(np, "kinetic,led-enable-ramp-delay-ms", &val)) {
		if (val > 16384)
			return -EINVAL;
		val = val ? ((ilog2(val) + 1) << 4) | (ilog2(val) + 1) : 0;
		ret = ktz8866_write(ktz, BL_DIMMING, val);
		if (ret)
			return ret;
	}

	if (of_property_read_bool(np, "kinetic,enable-lcd-bias"))
		return ktz8866_write(ktz, LCD_BIAS_CFG1, LCD_BIAS_EN);

	return 0;
}

static int ktz8866_probe(struct i2c_client *client)
{
	struct backlight_device *backlight_dev;
	struct backlight_properties props;
	struct ktz8866 *ktz;
	int ret = 0;
	int count, i;
	u32 default_brightness;

	ktz = devm_kzalloc(&client->dev, sizeof(*ktz), GFP_KERNEL);
	if (!ktz)
		return -ENOMEM;

	of_property_read_u32(client->dev.of_node, "kinetic,led-off-delay-ms",
			     &ktz->off_delay_ms);

	ktz->client = client;
	ktz->regmap = devm_regmap_init_i2c(client, &ktz8866_regmap_config);
	if (IS_ERR(ktz->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(ktz->regmap), "failed to init regmap\n");

	ktz->supplies[0].supply = "vddpos";
	ktz->supplies[1].supply = "vddneg";
	ret = devm_regulator_bulk_get(&client->dev, ARRAY_SIZE(ktz->supplies),
				      ktz->supplies);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to get bias supplies\n");

	ktz->enable_gpio = devm_gpiod_get_optional(&client->dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(ktz->enable_gpio))
		return PTR_ERR(ktz->enable_gpio);

	memset(&props, 0, sizeof(props));
	props.type = BACKLIGHT_RAW;
	props.max_brightness = MAX_BRIGHTNESS;
	props.brightness = DEFAULT_BRIGHTNESS;
	props.scale = BACKLIGHT_SCALE_LINEAR;
	if (of_find_property(client->dev.of_node, "brightness-levels", NULL)) {
		count = of_property_count_u32_elems(client->dev.of_node, "brightness-levels");
		if (count < 2)
			return -EINVAL;
		ktz->levels = devm_kcalloc(&client->dev, count, sizeof(*ktz->levels), GFP_KERNEL);
		if (!ktz->levels)
			return -ENOMEM;
		ret = of_property_read_u32_array(client->dev.of_node, "brightness-levels",
						ktz->levels, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i++)
			if (ktz->levels[i] > MAX_BRIGHTNESS)
				return -EINVAL;
		if (ktz->levels[0])
			return -EINVAL;
		props.max_brightness = count - 1;
		props.brightness = props.max_brightness / 2;
		props.scale = BACKLIGHT_SCALE_NON_LINEAR;
	}
	if (!of_property_read_u32(client->dev.of_node, "default-brightness-level",
				  &default_brightness)) {
		if (default_brightness > props.max_brightness)
			return -EINVAL;
		props.brightness = default_brightness;
	}

	backlight_dev = devm_backlight_device_register(&client->dev, "ktz8866-backlight",
					&client->dev, ktz, &ktz8866_backlight_ops, &props);
	if (IS_ERR(backlight_dev))
		return dev_err_probe(&client->dev, PTR_ERR(backlight_dev),
				"failed to register backlight device\n");

	ret = ktz8866_init(ktz);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to initialize backlight\n");

	i2c_set_clientdata(client, backlight_dev);
	return backlight_update_status(backlight_dev);
}

static void ktz8866_remove(struct i2c_client *client)
{
	struct backlight_device *backlight_dev = i2c_get_clientdata(client);
	struct ktz8866 *ktz = bl_get_data(backlight_dev);

	backlight_dev->props.brightness = 0;
	backlight_update_status(backlight_dev);
	if (ktz->supplies_on)
		regulator_bulk_disable(ARRAY_SIZE(ktz->supplies), ktz->supplies);
}

static const struct i2c_device_id ktz8866_ids[] = {
	{ "ktz8866", 0 },
	{},
};
MODULE_DEVICE_TABLE(i2c, ktz8866_ids);

static const struct of_device_id ktz8866_match_table[] = {
	{
		.compatible = "kinetic,ktz8866",
	},
	{},
};

static struct i2c_driver ktz8866_driver = {
	.driver = {
		.name = "ktz8866",
		.of_match_table = ktz8866_match_table,
	},
	.probe = ktz8866_probe,
	.remove = ktz8866_remove,
	.id_table = ktz8866_ids,
};

module_i2c_driver(ktz8866_driver);

MODULE_DESCRIPTION("Kinetic KTZ8866 Backlight Driver");
MODULE_AUTHOR("Jianhua Lu <lujianhua000@gmail.com>");
MODULE_LICENSE("GPL");
