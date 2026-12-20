// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 SAW regulator
 *
 * The SPM/AVS wrapper forwards a voltage level for the CPU core supply to
 * the PMIC.
 */

#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define SAW_VCTL		0x08
#define  SAW_VCTL_LEVEL		GENMASK(4, 0)
#define  SAW_VCTL_STEP_25MV	BIT(5)
#define  SAW_VCTL_ENABLE	GENMASK(7, 6)
#define SAW_STS			0x0c
#define  SAW_STS_PMIC_DATA	GENMASK(17, 10)
#define  SAW_STS_PMIC_STATE	GENMASK(21, 20)

#define SAW_TIMEOUT_US		500
#define SAW_SETTLE_US		62

struct msm7x30_saw {
	void __iomem *base;
};

static int msm7x30_saw_set_voltage_sel(struct regulator_dev *rdev,
				       unsigned int sel)
{
	struct msm7x30_saw *saw = rdev_get_drvdata(rdev);
	u32 level = SAW_VCTL_ENABLE | SAW_VCTL_STEP_25MV | sel;
	u32 sts;

	writel(level, saw->base + SAW_VCTL);

	return readl_poll_timeout(saw->base + SAW_STS, sts,
				  !FIELD_GET(SAW_STS_PMIC_STATE, sts) &&
				  FIELD_GET(SAW_STS_PMIC_DATA, sts) == level,
				  10, SAW_TIMEOUT_US);
}

static int msm7x30_saw_get_voltage_sel(struct regulator_dev *rdev)
{
	struct msm7x30_saw *saw = rdev_get_drvdata(rdev);
	u32 sts = readl(saw->base + SAW_STS);

	return FIELD_GET(SAW_STS_PMIC_DATA, sts) & SAW_VCTL_LEVEL;
}

static int msm7x30_saw_set_voltage_time_sel(struct regulator_dev *rdev,
					    unsigned int old_sel,
					    unsigned int new_sel)
{
	return SAW_SETTLE_US;
}

static const struct regulator_ops msm7x30_saw_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_sel = msm7x30_saw_set_voltage_sel,
	.get_voltage_sel = msm7x30_saw_get_voltage_sel,
	.set_voltage_time_sel = msm7x30_saw_set_voltage_time_sel,
};

static const struct regulator_desc msm7x30_saw_desc = {
	.name = "saw",
	.ops = &msm7x30_saw_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.min_uV = 750000,
	.uV_step = 25000,
	.n_voltages = 32,
};

static int msm7x30_saw_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	struct msm7x30_saw *saw;

	saw = devm_kzalloc(dev, sizeof(*saw), GFP_KERNEL);
	if (!saw)
		return -ENOMEM;

	saw->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(saw->base))
		return PTR_ERR(saw->base);

	config.dev = dev;
	config.driver_data = saw;
	config.of_node = dev->of_node;
	config.init_data = of_get_regulator_init_data(dev, dev->of_node,
						      &msm7x30_saw_desc);

	rdev = devm_regulator_register(dev, &msm7x30_saw_desc, &config);

	return PTR_ERR_OR_ZERO(rdev);
}

static const struct of_device_id msm7x30_saw_of_match[] = {
	{ .compatible = "qcom,msm7630-saw" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_saw_of_match);

static struct platform_driver msm7x30_saw_driver = {
	.probe = msm7x30_saw_probe,
	.driver = {
		.name = "qcom-msm7x30-saw-regulator",
		.of_match_table = msm7x30_saw_of_match,
	},
};
module_platform_driver(msm7x30_saw_driver);

MODULE_DESCRIPTION("Qualcomm MSM7x30 SAW regulator driver");
MODULE_LICENSE("GPL");
