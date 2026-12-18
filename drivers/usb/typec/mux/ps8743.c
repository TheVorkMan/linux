// SPDX-License-Identifier: GPL-2.0+
/*
 * Parade PS8743 USB Type-C crosspoint switch / DisplayPort mux driver
 *
 * The PS8743 is an I2C-controlled SuperSpeed and DisplayPort lane switch.
 * Register 0x00 selects USB 3.x, 2-lane DisplayPort + USB 3.x or 4-lane
 * DisplayPort, with bit 2 inverting the lane mapping for a flipped plug.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>

#define PS8743_REG_MODE			0x00
#define PS8743_MODE_USB3		0xba
#define PS8743_MODE_DP2_USB3		0xfb
#define PS8743_MODE_DP4			0xeb
#define PS8743_MODE_FLIPPED		BIT(2)

/* Vendor initialization values, written before the mode register. */
static const struct reg_sequence ps8743_init_seq[] = {
	{ 0x32, 0xa0 },
	{ 0x35, 0x40 },
	{ 0x3b, 0x80 },
	{ 0x3e, 0x40 },
};

struct ps8743 {
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	struct mutex lock; /* protects cached mode/orientation and register writes */
	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	unsigned long mode;
	enum typec_orientation orientation;
	bool enabled;
};

static void ps8743_power_on(struct ps8743 *ps)
{
	if (!ps->enable_gpio || ps->enabled)
		return;

	gpiod_set_value_cansleep(ps->enable_gpio, 1);
	/* Let the switch and its I2C interface come up before accessing it. */
	usleep_range(1000, 2000);
	ps->enabled = true;
}

static void ps8743_power_off(struct ps8743 *ps)
{
	if (!ps->enable_gpio || !ps->enabled)
		return;

	gpiod_set_value_cansleep(ps->enable_gpio, 0);
	ps->enabled = false;
}

static int ps8743_apply(struct ps8743 *ps)
{
	u8 mode;
	int ret;

	switch (ps->mode) {
	case TYPEC_STATE_SAFE:
	case TYPEC_MODE_USB2:
		ps8743_power_off(ps);
		return 0;
	case TYPEC_STATE_USB:
	case TYPEC_MODE_USB3:
		mode = PS8743_MODE_USB3;
		break;
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_E:
		mode = PS8743_MODE_DP4;
		break;
	case TYPEC_DP_STATE_D:
	case TYPEC_DP_STATE_F:
		mode = PS8743_MODE_DP2_USB3;
		break;
	default:
		return -EOPNOTSUPP;
	}

	if (ps->orientation == TYPEC_ORIENTATION_REVERSE)
		mode |= PS8743_MODE_FLIPPED;

	ps8743_power_on(ps);

	ret = regmap_multi_reg_write(ps->regmap, ps8743_init_seq,
				     ARRAY_SIZE(ps8743_init_seq));
	if (ret)
		return ret;

	return regmap_write(ps->regmap, PS8743_REG_MODE, mode);
}

static int ps8743_switch_set(struct typec_switch_dev *sw,
			     enum typec_orientation orientation)
{
	struct ps8743 *ps = typec_switch_get_drvdata(sw);
	int ret = 0;

	mutex_lock(&ps->lock);
	if (ps->orientation != orientation) {
		ps->orientation = orientation;
		ret = ps8743_apply(ps);
	}
	mutex_unlock(&ps->lock);

	return ret;
}

static int ps8743_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct ps8743 *ps = typec_mux_get_drvdata(mux);
	unsigned long mode = state->mode;
	int ret = 0;

	/*
	 * USB2/USB3 accessory modes do not have an alternate mode object.
	 * Any other modal state must be DisplayPort alternate mode.
	 */
	if (mode >= TYPEC_STATE_MODAL &&
	    mode != TYPEC_MODE_USB2 && mode != TYPEC_MODE_USB3 &&
	    (!state->alt || state->alt->svid != USB_TYPEC_DP_SID))
		return -EOPNOTSUPP;

	mutex_lock(&ps->lock);
	if (ps->mode != mode) {
		ps->mode = mode;
		ret = ps8743_apply(ps);
	}
	mutex_unlock(&ps->lock);

	return ret;
}

static const struct regmap_config ps8743_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x3e,
};

static int ps8743_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw_desc = { };
	struct typec_mux_desc mux_desc = { };
	struct ps8743 *ps;
	int ret;

	ps = devm_kzalloc(dev, sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return -ENOMEM;

	mutex_init(&ps->lock);

	ps->regmap = devm_regmap_init_i2c(client, &ps8743_regmap_config);
	if (IS_ERR(ps->regmap))
		return dev_err_probe(dev, PTR_ERR(ps->regmap),
				     "failed to initialize register map\n");

	ret = devm_regulator_get_enable_optional(dev, "vcc");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable VCC supply\n");

	ps->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ps->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ps->enable_gpio),
				     "failed to get enable GPIO\n");

	/* Keep plain USB 3.x mode until the Type-C controller says otherwise. */
	ps->mode = TYPEC_STATE_USB;
	ps->orientation = TYPEC_ORIENTATION_NORMAL;

	ret = ps8743_apply(ps);
	if (ret) {
		ps8743_power_off(ps);
		return dev_err_probe(dev, ret, "failed to initialize switch\n");
	}

	sw_desc.drvdata = ps;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = ps8743_switch_set;

	ps->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(ps->sw)) {
		ret = PTR_ERR(ps->sw);
		ps8743_power_off(ps);
		return dev_err_probe(dev, ret, "failed to register Type-C switch\n");
	}

	mux_desc.drvdata = ps;
	mux_desc.fwnode = dev_fwnode(dev);
	mux_desc.set = ps8743_mux_set;

	ps->mux = typec_mux_register(dev, &mux_desc);
	if (IS_ERR(ps->mux)) {
		ret = PTR_ERR(ps->mux);
		typec_switch_unregister(ps->sw);
		ps8743_power_off(ps);
		return dev_err_probe(dev, ret, "failed to register Type-C mux\n");
	}

	i2c_set_clientdata(client, ps);

	return 0;
}

static void ps8743_remove(struct i2c_client *client)
{
	struct ps8743 *ps = i2c_get_clientdata(client);

	typec_mux_unregister(ps->mux);
	typec_switch_unregister(ps->sw);

	mutex_lock(&ps->lock);
	ps8743_power_off(ps);
	mutex_unlock(&ps->lock);
	mutex_destroy(&ps->lock);
}

static const struct of_device_id ps8743_of_table[] = {
	{ .compatible = "parade,ps8743" },
	{ }
};
MODULE_DEVICE_TABLE(of, ps8743_of_table);

static const struct i2c_device_id ps8743_table[] = {
	{ .name = "ps8743" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ps8743_table);

static struct i2c_driver ps8743_driver = {
	.driver = {
		.name = "ps8743",
		.of_match_table = ps8743_of_table,
	},
	.probe = ps8743_probe,
	.remove = ps8743_remove,
	.id_table = ps8743_table,
};
module_i2c_driver(ps8743_driver);

MODULE_DESCRIPTION("Parade PS8743 Type-C crosspoint switch driver");
MODULE_LICENSE("GPL");
