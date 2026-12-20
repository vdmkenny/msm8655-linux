// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm 45 nm USB high-speed ULPI PHY, as integrated in MSM7x30
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/ulpi/driver.h>
#include <linux/ulpi/regs.h>

#define QCOM_ULPI_DEBUG_CALIB_VAL	GENMASK(6, 2)
#define QCOM_ULPI_DEBUG_CALIB_STS	BIT(7)
#define QCOM_ULPI_CONFIG_REG1		0x30
#define  QCOM_ULPI_CONFIG_REG1_ONCLOCK	BIT(6)

#define QCOM_USB_HS_45NM_IO_RETRIES	5
#define QCOM_USB_HS_45NM_CALIB_RETRIES	10

struct qcom_usb_hs_45nm_tune {
	u8 addr;
	u8 mask;
	u8 val;
};

struct qcom_usb_hs_45nm_phy {
	struct ulpi *ulpi;
	struct clk *ref_clk;
	struct regulator *vddcx;
	struct regulator *v3p3;
	struct reset_control *reset;
	struct qcom_usb_hs_45nm_tune *tune;
	unsigned int num_tune;
};

static void qcom_usb_hs_45nm_reset(struct qcom_usb_hs_45nm_phy *uphy)
{
	reset_control_assert(uphy->reset);
	usleep_range(1000, 1200);
	reset_control_deassert(uphy->reset);
	usleep_range(1000, 1200);
}

/* Register access can time out until the PHY has calibrated. */
static int qcom_usb_hs_45nm_read(struct qcom_usb_hs_45nm_phy *uphy, u8 addr)
{
	int ret;
	int i;

	for (i = 0; i < QCOM_USB_HS_45NM_IO_RETRIES; i++) {
		ret = ulpi_read(uphy->ulpi, addr);
		if (ret >= 0)
			break;

		qcom_usb_hs_45nm_reset(uphy);
	}

	return ret;
}

static int qcom_usb_hs_45nm_write(struct qcom_usb_hs_45nm_phy *uphy, u8 addr,
				  u8 val)
{
	int ret;
	int i;

	for (i = 0; i < QCOM_USB_HS_45NM_IO_RETRIES; i++) {
		ret = ulpi_write(uphy->ulpi, addr, val);
		if (!ret)
			break;

		qcom_usb_hs_45nm_reset(uphy);
	}

	return ret;
}

/*
 * The PHY calibrates when it leaves reset with its PLL off. The PLL stays on
 * unless all three of these bits are clear.
 */
static int qcom_usb_hs_45nm_pll_off(struct qcom_usb_hs_45nm_phy *uphy)
{
	int ret;

	ret = qcom_usb_hs_45nm_read(uphy, QCOM_ULPI_CONFIG_REG1);
	if (ret < 0)
		return ret;

	ret = qcom_usb_hs_45nm_write(uphy, QCOM_ULPI_CONFIG_REG1,
				     ret & ~QCOM_ULPI_CONFIG_REG1_ONCLOCK);
	if (ret)
		return ret;

	ret = qcom_usb_hs_45nm_write(uphy, ULPI_CLR(ULPI_IFC_CTRL),
				     ULPI_IFC_CTRL_CLOCKSUSPENDM);
	if (ret)
		return ret;

	return qcom_usb_hs_45nm_write(uphy, ULPI_CLR(ULPI_FUNC_CTRL),
				      ULPI_FUNC_CTRL_SUSPENDM);
}

static int qcom_usb_hs_45nm_calibrate(struct qcom_usb_hs_45nm_phy *uphy)
{
	int ret;
	int i;

	for (i = 0; i < QCOM_USB_HS_45NM_CALIB_RETRIES; i++) {
		ret = qcom_usb_hs_45nm_pll_off(uphy);
		if (ret)
			return ret;

		qcom_usb_hs_45nm_reset(uphy);

		ret = qcom_usb_hs_45nm_read(uphy, ULPI_DEBUG);
		if (ret < 0)
			return ret;

		if (!(ret & QCOM_ULPI_DEBUG_CALIB_STS) &&
		    (ret & QCOM_ULPI_DEBUG_CALIB_VAL))
			return 0;
	}

	return -ETIMEDOUT;
}

static int qcom_usb_hs_45nm_tune(struct qcom_usb_hs_45nm_phy *uphy)
{
	const struct qcom_usb_hs_45nm_tune *tune;
	unsigned int i;
	int ret;

	for (i = 0; i < uphy->num_tune; i++) {
		tune = &uphy->tune[i];

		ret = qcom_usb_hs_45nm_read(uphy, tune->addr);
		if (ret < 0)
			return ret;

		ret = qcom_usb_hs_45nm_write(uphy, tune->addr,
					     (ret & ~tune->mask) |
					     (tune->val & tune->mask));
		if (ret)
			return ret;
	}

	return 0;
}

static int qcom_usb_hs_45nm_set_mode(struct phy *phy, enum phy_mode mode,
				     int submode)
{
	struct qcom_usb_hs_45nm_phy *uphy = phy_get_drvdata(phy);
	u8 val;
	int ret;

	switch (mode) {
	case PHY_MODE_USB_OTG:
	case PHY_MODE_USB_HOST:
		val = ULPI_INT_IDGRD | ULPI_INT_SESS_VALID;
		break;
	case PHY_MODE_USB_DEVICE:
		val = ULPI_INT_SESS_VALID;
		break;
	default:
		return -EINVAL;
	}

	ret = ulpi_write(uphy->ulpi, ULPI_SET(ULPI_USB_INT_EN_RISE), val);
	if (ret)
		return ret;

	return ulpi_write(uphy->ulpi, ULPI_SET(ULPI_USB_INT_EN_FALL), val);
}

static int qcom_usb_hs_45nm_power_on(struct phy *phy)
{
	struct qcom_usb_hs_45nm_phy *uphy = phy_get_drvdata(phy);
	int ret;

	ret = clk_prepare_enable(uphy->ref_clk);
	if (ret)
		return ret;

	ret = regulator_enable(uphy->vddcx);
	if (ret)
		goto err_clk;

	ret = regulator_enable(uphy->v3p3);
	if (ret)
		goto err_vddcx;

	qcom_usb_hs_45nm_reset(uphy);

	ret = qcom_usb_hs_45nm_calibrate(uphy);
	if (ret) {
		dev_err(&phy->dev, "calibration failed: %d\n", ret);
		goto err_v3p3;
	}

	ret = ulpi_write(uphy->ulpi, ULPI_CLR(ULPI_USB_INT_EN_RISE), 0xff);
	if (ret)
		goto err_v3p3;

	ret = ulpi_write(uphy->ulpi, ULPI_CLR(ULPI_USB_INT_EN_FALL), 0xff);
	if (ret)
		goto err_v3p3;

	ret = qcom_usb_hs_45nm_tune(uphy);
	if (ret)
		goto err_v3p3;

	return 0;

err_v3p3:
	regulator_disable(uphy->v3p3);
err_vddcx:
	regulator_disable(uphy->vddcx);
err_clk:
	clk_disable_unprepare(uphy->ref_clk);

	return ret;
}

static int qcom_usb_hs_45nm_power_off(struct phy *phy)
{
	struct qcom_usb_hs_45nm_phy *uphy = phy_get_drvdata(phy);

	regulator_disable(uphy->v3p3);
	regulator_disable(uphy->vddcx);
	clk_disable_unprepare(uphy->ref_clk);

	return 0;
}

static const struct phy_ops qcom_usb_hs_45nm_phy_ops = {
	.power_on = qcom_usb_hs_45nm_power_on,
	.power_off = qcom_usb_hs_45nm_power_off,
	.set_mode = qcom_usb_hs_45nm_set_mode,
	.owner = THIS_MODULE,
};

static int qcom_usb_hs_45nm_parse_tune(struct qcom_usb_hs_45nm_phy *uphy)
{
	struct device *dev = &uphy->ulpi->dev;
	int size;

	size = of_property_count_u8_elems(dev->of_node, "qcom,tune-seq");
	if (size <= 0)
		return 0;

	if (size % sizeof(*uphy->tune))
		return -EINVAL;

	uphy->tune = devm_kmalloc(dev, size, GFP_KERNEL);
	if (!uphy->tune)
		return -ENOMEM;

	uphy->num_tune = size / sizeof(*uphy->tune);

	return of_property_read_u8_array(dev->of_node, "qcom,tune-seq",
					 (u8 *)uphy->tune, size);
}

static int qcom_usb_hs_45nm_probe(struct ulpi *ulpi)
{
	struct device *dev = &ulpi->dev;
	struct qcom_usb_hs_45nm_phy *uphy;
	struct phy_provider *provider;
	struct phy *phy;
	int ret;

	uphy = devm_kzalloc(dev, sizeof(*uphy), GFP_KERNEL);
	if (!uphy)
		return -ENOMEM;

	uphy->ulpi = ulpi;
	ulpi_set_drvdata(ulpi, uphy);

	ret = qcom_usb_hs_45nm_parse_tune(uphy);
	if (ret)
		return ret;

	uphy->ref_clk = devm_clk_get_optional(dev, "ref");
	if (IS_ERR(uphy->ref_clk))
		return dev_err_probe(dev, PTR_ERR(uphy->ref_clk),
				     "failed to get the reference clock\n");

	uphy->vddcx = devm_regulator_get(dev, "vddcx");
	if (IS_ERR(uphy->vddcx))
		return dev_err_probe(dev, PTR_ERR(uphy->vddcx),
				     "failed to get the core supply\n");

	uphy->v3p3 = devm_regulator_get(dev, "v3p3");
	if (IS_ERR(uphy->v3p3))
		return dev_err_probe(dev, PTR_ERR(uphy->v3p3),
				     "failed to get the 3.3 V supply\n");

	uphy->reset = devm_reset_control_get_exclusive(dev, "phy");
	if (IS_ERR(uphy->reset))
		return dev_err_probe(dev, PTR_ERR(uphy->reset),
				     "failed to get the reset\n");

	phy = devm_phy_create(dev, dev->of_node, &qcom_usb_hs_45nm_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, uphy);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id qcom_usb_hs_45nm_match[] = {
	{ .compatible = "qcom,msm7630-usb-hs-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_usb_hs_45nm_match);

static struct ulpi_driver qcom_usb_hs_45nm_driver = {
	.probe = qcom_usb_hs_45nm_probe,
	.driver = {
		.name = "qcom_usb_hs_45nm_phy",
		.of_match_table = qcom_usb_hs_45nm_match,
	},
};
module_ulpi_driver(qcom_usb_hs_45nm_driver);

MODULE_DESCRIPTION("Qualcomm 45 nm USB HS PHY driver");
MODULE_LICENSE("GPL");
