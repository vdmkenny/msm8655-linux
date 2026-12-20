// SPDX-License-Identifier: GPL-2.0-only
/*
 * Generic MDDI panel
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/media-bus-format.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#include <video/display_timing.h>
#include <video/of_display_timing.h>
#include <video/videomode.h>

#include <drm/drm_connector.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/* Placeholders: reset pulse width and start-up time are panel specific. */
#define PANEL_MDDI_RESET_US	1000
#define PANEL_MDDI_READY_MS	20

struct panel_mddi {
	struct drm_panel panel;
	struct drm_display_mode mode;
	struct regulator *supply;
	struct regulator *iovcc;
	struct gpio_desc *reset;
	u32 bus_format;
	u32 bpc;
};

static struct panel_mddi *to_panel_mddi(struct drm_panel *panel)
{
	return container_of(panel, struct panel_mddi, panel);
}

static int panel_mddi_prepare(struct drm_panel *panel)
{
	struct panel_mddi *mddi = to_panel_mddi(panel);
	int ret;

	ret = regulator_enable(mddi->iovcc);
	if (ret)
		return ret;

	ret = regulator_enable(mddi->supply);
	if (ret) {
		regulator_disable(mddi->iovcc);
		return ret;
	}

	if (mddi->reset) {
		usleep_range(PANEL_MDDI_RESET_US, 2 * PANEL_MDDI_RESET_US);
		gpiod_set_value_cansleep(mddi->reset, 0);
		msleep(PANEL_MDDI_READY_MS);
	}

	return 0;
}

static int panel_mddi_unprepare(struct drm_panel *panel)
{
	struct panel_mddi *mddi = to_panel_mddi(panel);

	gpiod_set_value_cansleep(mddi->reset, 1);
	regulator_disable(mddi->supply);
	regulator_disable(mddi->iovcc);

	return 0;
}

static int panel_mddi_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct panel_mddi *mddi = to_panel_mddi(panel);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &mddi->mode);
	if (!mode)
		return -ENOMEM;

	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	connector->display_info.bpc = mddi->bpc;
	drm_display_info_set_bus_formats(&connector->display_info,
					 &mddi->bus_format, 1);

	return 1;
}

static const struct drm_panel_funcs panel_mddi_funcs = {
	.prepare = panel_mddi_prepare,
	.unprepare = panel_mddi_unprepare,
	.get_modes = panel_mddi_get_modes,
};

static int panel_mddi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct display_timing timing;
	struct panel_mddi *mddi;
	struct videomode vm;
	u32 bpp = 24;
	u32 val;
	int ret;

	mddi = devm_drm_panel_alloc(dev, struct panel_mddi, panel,
				    &panel_mddi_funcs, DRM_MODE_CONNECTOR_DPI);
	if (IS_ERR(mddi))
		return PTR_ERR(mddi);

	ret = of_get_display_timing(np, "panel-timing", &timing);
	if (ret)
		return dev_err_probe(dev, ret, "no panel timing\n");

	videomode_from_timing(&timing, &vm);
	drm_display_mode_from_videomode(&vm, &mddi->mode);
	if (!of_property_read_u32(np, "width-mm", &val))
		mddi->mode.width_mm = val;
	if (!of_property_read_u32(np, "height-mm", &val))
		mddi->mode.height_mm = val;

	of_property_read_u32(np, "bits-per-pixel", &bpp);
	switch (bpp) {
	case 16:
		mddi->bus_format = MEDIA_BUS_FMT_RGB565_1X16;
		mddi->bpc = 5;
		break;
	case 18:
		mddi->bus_format = MEDIA_BUS_FMT_RGB666_1X18;
		mddi->bpc = 6;
		break;
	case 24:
		mddi->bus_format = MEDIA_BUS_FMT_RGB888_1X24;
		mddi->bpc = 8;
		break;
	default:
		return dev_err_probe(dev, -EINVAL, "unsupported pixel width %u\n",
				     bpp);
	}

	mddi->supply = devm_regulator_get(dev, "power");
	if (IS_ERR(mddi->supply))
		return dev_err_probe(dev, PTR_ERR(mddi->supply),
				     "failed to get the supply\n");

	mddi->iovcc = devm_regulator_get(dev, "iovcc");
	if (IS_ERR(mddi->iovcc))
		return dev_err_probe(dev, PTR_ERR(mddi->iovcc),
				     "failed to get the I/O supply\n");

	mddi->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(mddi->reset))
		return dev_err_probe(dev, PTR_ERR(mddi->reset),
				     "failed to get the reset line\n");

	ret = drm_panel_of_backlight(&mddi->panel);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, mddi);
	drm_panel_add(&mddi->panel);

	return 0;
}

static void panel_mddi_remove(struct platform_device *pdev)
{
	struct panel_mddi *mddi = platform_get_drvdata(pdev);

	drm_panel_remove(&mddi->panel);
}

static const struct of_device_id panel_mddi_of_match[] = {
	{ .compatible = "panel-mddi" },
	{ }
};
MODULE_DEVICE_TABLE(of, panel_mddi_of_match);

static struct platform_driver panel_mddi_driver = {
	.probe = panel_mddi_probe,
	.remove = panel_mddi_remove,
	.driver = {
		.name = "panel-mddi",
		.of_match_table = panel_mddi_of_match,
	},
};
module_platform_driver(panel_mddi_driver);

MODULE_DESCRIPTION("Generic MDDI panel driver");
MODULE_LICENSE("GPL");
