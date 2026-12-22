// SPDX-License-Identifier: GPL-2.0-only
/*
 * Avago ADBS-A320 optical finger navigation sensor on its two-wire
 * interface.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define A320_PRODUCT_ID		0x00
#define A320_MOTION		0x02
#define A320_DELTA_X		0x03
#define A320_DELTA_Y		0x04
#define A320_LED_CONTROL	0x1a
#define A320_OFN_ENGINE		0x60
#define A320_OFN_RESOLUTION	0x62
#define A320_OFN_SPEED_CONTROL	0x63
#define A320_OFN_SPEED_ST12	0x64
#define A320_OFN_SPEED_ST21	0x65
#define A320_OFN_SPEED_ST23	0x66
#define A320_OFN_SPEED_ST32	0x67
#define A320_OFN_SPEED_ST34	0x68
#define A320_OFN_SPEED_ST43	0x69
#define A320_OFN_SPEED_ST45	0x6a
#define A320_OFN_SPEED_ST54	0x6b
#define A320_OFN_AD_CTRL	0x6d
#define A320_OFN_AD_ATH_HIGH	0x6e
#define A320_OFN_AD_DTH_HIGH	0x6f
#define A320_OFN_AD_ATH_LOW	0x70
#define A320_OFN_AD_DTH_LOW	0x71
#define A320_OFN_FPD_CTRL	0x75
#define A320_OFN_ORIENTATION	0x77
#define  A320_ORIENTATION_XY_SWAP	BIT(7)
#define  A320_ORIENTATION_Y_INV		BIT(6)
#define  A320_ORIENTATION_X_INV		BIT(5)

#define A320_PRODUCT_ID_VALUE	0x83
#define A320_MOTION_MOT		BIT(7)

#define A320_SUPPLY_SETTLE_MS	100
#define A320_RESET_PULSE_US	20
#define A320_RESET_WAIT_MS	23
#define A320_WAKEUP_MS		100

/* Reading a full internal buffer out at 1000 cpi takes this many rounds. */
#define A320_MAX_READS		32

struct a320 {
	struct regmap *regmap;
	struct input_dev *input;
	struct gpio_desc *reset;
	struct gpio_desc *shutdown;
	u8 orientation;
};

/* The values the data sheet gives for power-up. */
static const struct reg_sequence a320_init[] = {
	{ A320_OFN_ENGINE, 0xe4 },
	{ A320_OFN_RESOLUTION, 0x12 },
	{ A320_OFN_SPEED_CONTROL, 0x0e },
	{ A320_OFN_SPEED_ST12, 0x08 },
	{ A320_OFN_SPEED_ST21, 0x06 },
	{ A320_OFN_SPEED_ST23, 0x40 },
	{ A320_OFN_SPEED_ST32, 0x08 },
	{ A320_OFN_SPEED_ST34, 0x48 },
	{ A320_OFN_SPEED_ST43, 0x0a },
	{ A320_OFN_SPEED_ST45, 0x50 },
	{ A320_OFN_SPEED_ST54, 0x48 },
	{ A320_OFN_AD_CTRL, 0xc4 },
	{ A320_OFN_AD_ATH_HIGH, 0x34 },
	{ A320_OFN_AD_DTH_HIGH, 0x3c },
	{ A320_OFN_AD_ATH_LOW, 0x18 },
	{ A320_OFN_AD_DTH_LOW, 0x20 },
	{ A320_OFN_FPD_CTRL, 0x50 },
};

static int a320_read_motion(struct a320 *a320, bool report)
{
	unsigned int motion, x, y;
	int ret;
	int i;

	for (i = 0; i < A320_MAX_READS; i++) {
		ret = regmap_read(a320->regmap, A320_MOTION, &motion);
		if (ret)
			return ret;

		if (i && !(motion & A320_MOTION_MOT))
			break;

		ret = regmap_read(a320->regmap, A320_DELTA_X, &x);
		if (ret)
			return ret;

		ret = regmap_read(a320->regmap, A320_DELTA_Y, &y);
		if (ret)
			return ret;

		if (!report || !(motion & A320_MOTION_MOT))
			break;

		input_report_rel(a320->input, REL_X, (s8)x);
		input_report_rel(a320->input, REL_Y, (s8)y);
		input_sync(a320->input);
	}

	return 0;
}

static irqreturn_t a320_irq(int irq, void *data)
{
	struct a320 *a320 = data;

	a320_read_motion(a320, true);

	return IRQ_HANDLED;
}

static int a320_power_up(struct a320 *a320)
{
	unsigned int id;
	int ret;

	gpiod_set_value_cansleep(a320->shutdown, 0);
	msleep(A320_SUPPLY_SETTLE_MS);

	/* The sensor has no power-on reset of its own. */
	gpiod_set_value_cansleep(a320->reset, 1);
	usleep_range(A320_RESET_PULSE_US, 2 * A320_RESET_PULSE_US);
	gpiod_set_value_cansleep(a320->reset, 0);
	msleep(A320_RESET_WAIT_MS);

	ret = regmap_read(a320->regmap, A320_PRODUCT_ID, &id);
	if (ret)
		return ret;

	if (id != A320_PRODUCT_ID_VALUE)
		return -ENODEV;

	ret = regmap_multi_reg_write(a320->regmap, a320_init,
				     ARRAY_SIZE(a320_init));
	if (ret)
		return ret;

	if (a320->orientation) {
		ret = regmap_write(a320->regmap, A320_OFN_ORIENTATION,
				   a320->orientation);
		if (ret)
			return ret;
	}

	ret = a320_read_motion(a320, false);
	if (ret)
		return ret;

	return regmap_write(a320->regmap, A320_LED_CONTROL, 0);
}

static const struct regmap_config a320_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = A320_OFN_ORIENTATION,
};

static int a320_probe(struct i2c_client *client)
{
	/* The analog supply has to be up before the core supply. */
	static const char * const supplies[] = { "vdda", "vddio", "dvdd" };
	struct device *dev = &client->dev;
	struct a320 *a320;
	int ret;
	int i;

	a320 = devm_kzalloc(dev, sizeof(*a320), GFP_KERNEL);
	if (!a320)
		return -ENOMEM;

	a320->regmap = devm_regmap_init_i2c(client, &a320_regmap_config);
	if (IS_ERR(a320->regmap))
		return PTR_ERR(a320->regmap);

	if (device_property_read_bool(dev, "touchscreen-inverted-x"))
		a320->orientation |= A320_ORIENTATION_X_INV;
	if (device_property_read_bool(dev, "touchscreen-inverted-y"))
		a320->orientation |= A320_ORIENTATION_Y_INV;
	if (device_property_read_bool(dev, "touchscreen-swapped-x-y"))
		a320->orientation |= A320_ORIENTATION_XY_SWAP;

	a320->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(a320->reset))
		return PTR_ERR(a320->reset);

	a320->shutdown = devm_gpiod_get_optional(dev, "shutdown",
						 GPIOD_OUT_HIGH);
	if (IS_ERR(a320->shutdown))
		return PTR_ERR(a320->shutdown);

	for (i = 0; i < ARRAY_SIZE(supplies); i++) {
		ret = devm_regulator_get_enable(dev, supplies[i]);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable %s\n",
					     supplies[i]);
	}

	ret = a320_power_up(a320);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the sensor\n");

	a320->input = devm_input_allocate_device(dev);
	if (!a320->input)
		return -ENOMEM;

	a320->input->name = "ADBS-A320 optical finger navigation";
	a320->input->id.bustype = BUS_I2C;
	input_set_capability(a320->input, EV_REL, REL_X);
	input_set_capability(a320->input, EV_REL, REL_Y);
	__set_bit(INPUT_PROP_POINTER, a320->input->propbit);

	ret = input_register_device(a320->input);
	if (ret)
		return ret;

	i2c_set_clientdata(client, a320);

	return devm_request_threaded_irq(dev, client->irq, NULL, a320_irq,
					 IRQF_ONESHOT, "adbs-a320", a320);
}

static int a320_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct a320 *a320 = i2c_get_clientdata(client);

	disable_irq(client->irq);
	gpiod_set_value_cansleep(a320->shutdown, 1);

	return 0;
}

static int a320_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct a320 *a320 = i2c_get_clientdata(client);

	if (a320->shutdown) {
		gpiod_set_value_cansleep(a320->shutdown, 0);
		msleep(A320_WAKEUP_MS);
		a320_read_motion(a320, false);
	}
	enable_irq(client->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(a320_pm_ops, a320_suspend, a320_resume);

static const struct of_device_id a320_of_match[] = {
	{ .compatible = "avago,adbs-a320" },
	{ }
};
MODULE_DEVICE_TABLE(of, a320_of_match);

static const struct i2c_device_id a320_id[] = {
	{ "adbs-a320" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, a320_id);

static struct i2c_driver a320_driver = {
	.probe = a320_probe,
	.id_table = a320_id,
	.driver = {
		.name = "adbs-a320",
		.of_match_table = a320_of_match,
		.pm = pm_sleep_ptr(&a320_pm_ops),
	},
};
module_i2c_driver(a320_driver);

MODULE_DESCRIPTION("Avago ADBS-A320 optical finger navigation sensor");
MODULE_LICENSE("GPL");
