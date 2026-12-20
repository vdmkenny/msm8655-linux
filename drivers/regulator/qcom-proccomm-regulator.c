// SPDX-License-Identifier: GPL-2.0-only
/*
 * PM8058 regulators on MSM7x30 / MSM8x55, which the modem controls on
 * behalf of the apps processor.
 *
 * Copyright (c) 2011, The Linux Foundation. All rights reserved.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/soc/qcom/proc_comm.h>

#define PCOM_VREG_ERR_PARAM	GENMASK(4, 0)
#define PCOM_VREG_ERR_UNSUP	BIT(8)

struct pcom_vreg {
	struct regulator_desc desc;
	int uV;
	bool enabled;
	bool negative;
};

/* The modem returns its own status in place of the regulator id. */
static int pcom_vreg_status(u32 status)
{
	if (status & PCOM_VREG_ERR_PARAM)
		return -EDOM;
	if (status & PCOM_VREG_ERR_UNSUP)
		return -EOPNOTSUPP;
	if (status)
		return -EINVAL;

	return 0;
}

static int pcom_vreg_switch(struct regulator_dev *rdev, bool on)
{
	struct pcom_vreg *vreg = rdev_get_drvdata(rdev);
	u32 id = rdev_get_id(rdev);
	u32 enable = on;
	int ret;

	ret = qcom_proc_comm(PCOM_VREG_SWITCH, &id, &enable);
	if (ret)
		return ret;

	ret = pcom_vreg_status(id);
	if (ret)
		return ret;

	vreg->enabled = on;

	return 0;
}

static int pcom_vreg_enable(struct regulator_dev *rdev)
{
	return pcom_vreg_switch(rdev, true);
}

static int pcom_vreg_disable(struct regulator_dev *rdev)
{
	return pcom_vreg_switch(rdev, false);
}

static int pcom_vreg_is_enabled(struct regulator_dev *rdev)
{
	struct pcom_vreg *vreg = rdev_get_drvdata(rdev);

	return vreg->enabled;
}

static int pcom_vreg_get_voltage(struct regulator_dev *rdev)
{
	struct pcom_vreg *vreg = rdev_get_drvdata(rdev);

	return vreg->uV ?: -ENOTRECOVERABLE;
}

static int pcom_vreg_set_voltage(struct regulator_dev *rdev, int min_uV,
				 int max_uV, unsigned int *selector)
{
	struct pcom_vreg *vreg = rdev_get_drvdata(rdev);
	int mV = DIV_ROUND_UP(min_uV, 1000);
	u32 id = rdev_get_id(rdev);
	u32 level = vreg->negative ? -mV : mV;
	int ret;

	if (mV * 1000 > max_uV)
		return -EINVAL;

	ret = qcom_proc_comm(PCOM_VREG_SET_LEVEL, &id, &level);
	if (ret)
		return ret;

	ret = pcom_vreg_status(id);
	if (ret)
		return ret;

	vreg->uV = mV * 1000;

	return 0;
}

static int pcom_vreg_set_pull_down(struct regulator_dev *rdev)
{
	u32 enable = 1;
	u32 id = rdev_get_id(rdev);

	return qcom_proc_comm(PCOM_VREG_PULLDOWN, &enable, &id);
}

static const struct regulator_ops pcom_vreg_ops = {
	.enable = pcom_vreg_enable,
	.disable = pcom_vreg_disable,
	.is_enabled = pcom_vreg_is_enabled,
	.get_voltage = pcom_vreg_get_voltage,
	.set_voltage = pcom_vreg_set_voltage,
	.set_pull_down = pcom_vreg_set_pull_down,
};

static const struct regulator_ops pcom_switch_ops = {
	.enable = pcom_vreg_enable,
	.disable = pcom_vreg_disable,
	.is_enabled = pcom_vreg_is_enabled,
	.set_pull_down = pcom_vreg_set_pull_down,
};

struct pcom_vreg_data {
	const char *name;
	int id;
	const struct regulator_ops *ops;
	bool negative;
};

#define PCOM_VREG(_name, _id) \
	{ .name = _name, .id = _id, .ops = &pcom_vreg_ops }
#define PCOM_SWITCH(_name, _id) \
	{ .name = _name, .id = _id, .ops = &pcom_switch_ops }
#define PCOM_NCP(_name, _id) \
	{ .name = _name, .id = _id, .ops = &pcom_vreg_ops, .negative = true }

static const struct pcom_vreg_data msm7x30_pm8058_vregs[] = {
	PCOM_VREG("s0", 3),
	PCOM_VREG("s1", 4),
	PCOM_VREG("s2", 28),
	PCOM_VREG("s3", 29),
	PCOM_VREG("s4", 43),
	PCOM_VREG("l0", 5),
	PCOM_VREG("l2", 46),
	PCOM_VREG("l3", 19),
	PCOM_VREG("l4", 9),
	PCOM_VREG("l5", 18),
	PCOM_VREG("l6", 16),
	PCOM_VREG("l7", 44),
	PCOM_VREG("l8", 32),
	PCOM_VREG("l9", 8),
	PCOM_VREG("l10", 7),
	PCOM_VREG("l11", 21),
	PCOM_VREG("l12", 34),
	PCOM_VREG("l13", 15),
	PCOM_VREG("l14", 24),
	PCOM_VREG("l15", 23),
	PCOM_VREG("l16", 35),
	PCOM_VREG("l17", 36),
	PCOM_VREG("l18", 37),
	PCOM_VREG("l19", 45),
	PCOM_VREG("l20", 38),
	PCOM_VREG("l21", 39),
	PCOM_VREG("l22", 40),
	PCOM_VREG("l23", 22),
	PCOM_VREG("l24", 41),
	PCOM_VREG("l25", 42),
	PCOM_SWITCH("lvs0", 47),
	PCOM_SWITCH("lvs1", 48),
	PCOM_NCP("ncp", 31),
};

static int pcom_vreg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = { .dev = dev->parent };
	struct regulator_dev *rdev;
	struct pcom_vreg *vregs;
	unsigned int i;

	vregs = devm_kcalloc(dev, ARRAY_SIZE(msm7x30_pm8058_vregs),
			     sizeof(*vregs), GFP_KERNEL);
	if (!vregs)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(msm7x30_pm8058_vregs); i++) {
		const struct pcom_vreg_data *data = &msm7x30_pm8058_vregs[i];
		struct pcom_vreg *vreg = &vregs[i];

		vreg->negative = data->negative;
		vreg->desc.name = data->name;
		vreg->desc.of_match = data->name;
		vreg->desc.regulators_node = "regulators";
		vreg->desc.id = data->id;
		vreg->desc.ops = data->ops;
		vreg->desc.type = REGULATOR_VOLTAGE;
		vreg->desc.owner = THIS_MODULE;
		vreg->desc.continuous_voltage_range =
			data->ops == &pcom_vreg_ops;

		config.driver_data = vreg;

		rdev = devm_regulator_register(dev, &vreg->desc, &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     data->name);
	}

	return 0;
}

static struct platform_driver pcom_vreg_driver = {
	.probe = pcom_vreg_probe,
	.driver = {
		.name = "qcom-proc-comm-regulator",
	},
};

static int __init pcom_vreg_init(void)
{
	return platform_driver_register(&pcom_vreg_driver);
}
subsys_initcall(pcom_vreg_init);

static void __exit pcom_vreg_exit(void)
{
	platform_driver_unregister(&pcom_vreg_driver);
}
module_exit(pcom_vreg_exit);

MODULE_ALIAS("platform:qcom-proc-comm-regulator");
MODULE_DESCRIPTION("Qualcomm proc_comm PM8058 regulator driver");
MODULE_LICENSE("GPL");
