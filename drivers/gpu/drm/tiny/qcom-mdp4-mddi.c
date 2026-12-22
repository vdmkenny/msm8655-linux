// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MDP4 display controller with an MDDI panel
 *
 * One RGB pipe feeds mixer 0, whose output the primary DMA engine hands to
 * the MDDI host. The controller sends a frame only when it is told to.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/media-bus-format.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#define MDP4_VERSION			0x00000
#define  MDP4_VERSION_MAJOR		GENMASK(31, 24)
#define  MDP4_VERSION_MINOR		GENMASK(23, 16)
#define MDP4_OVLP0_KICK			0x00004
#define MDP4_DISP_INTF_SEL		0x00038
#define  MDP4_DISP_INTF_SEL_PRIM	GENMASK(1, 0)
#define  MDP4_INTF_MDDI			2
#define MDP4_READ_CNFG			0x0004c
#define MDP4_INTR_ENABLE		0x00050
#define MDP4_INTR_STATUS		0x00054
#define MDP4_INTR_CLEAR			0x00058
#define  MDP4_IRQ_OVERLAY0_DONE		BIT(0)
#define MDP4_PORTMAP_MODE		0x00070
#define MDP4_MDDI_PARAM_WR_SEL		0x00090
#define MDP4_MDDI_PARAM			0x00094
#define  MDP4_MDDI_PARAM_FORMAT		GENMASK(31, 16)
#define  MDP4_MDDI_PARAM_ATTR		GENMASK(15, 0)
#define MDP4_MDDI_DATA_XFR		0x00098

#define MDP4_SYNC_CFG_PRIM		0x00100
#define  MDP4_SYNC_CFG_HEIGHT		GENMASK(31, 21)
#define  MDP4_SYNC_CFG_EXT_EN		BIT(20)
#define  MDP4_SYNC_CFG_COUNTER_EN	BIT(19)
#define  MDP4_SYNC_CFG_COUNT		GENMASK(18, 0)
#define MDP4_VSYNC_OUT_CTRL_PRIM	0x00118
#define MDP4_VSYNC_INIT_VAL_PRIM	0x00128
#define MDP4_SYNC_THRESH_PRIM		0x00200
#define  MDP4_SYNC_THRESH_CONTINUE	GENMASK(31, 16)
#define  MDP4_SYNC_THRESH_START		GENMASK(15, 0)
#define MDP4_TEAR_CHECK_EN		0x0020c
#define  MDP4_TEAR_CHECK_EN_PRIM	BIT(0)
#define MDP4_START_POS_PRIM		0x00210

#define MDP4_OVLP0_CFG			0x10004
#define  MDP4_OVLP_CFG_DIRECT_OUT	BIT(0)
#define MDP4_OVLP0_SIZE			0x10008
#define MDP4_OVLP0_BASE			0x1000c
#define MDP4_OVLP0_STRIDE		0x10010
#define MDP4_LAYERMIXER_IN_CFG		0x10100
#define  MDP4_LAYERMIXER_IN_CFG_RGB1	GENMASK(10, 8)
#define  MDP4_STAGE_BASE		1
#define MDP4_OVERLAY_FLUSH		0x18000
#define  MDP4_OVERLAY_FLUSH_OVLP0	BIT(0)
#define  MDP4_OVERLAY_FLUSH_RGB1	BIT(4)

#define MDP4_RGB1_SRC_SIZE		0x40000
#define MDP4_RGB1_SRC_XY		0x40004
#define MDP4_RGB1_DST_SIZE		0x40008
#define MDP4_RGB1_DST_XY		0x4000c
#define MDP4_RGB1_SRCP0_BASE		0x40010
#define MDP4_RGB1_SRC_STRIDE_A		0x40040
#define MDP4_RGB1_SRC_FORMAT		0x40050
#define  MDP4_SRC_FORMAT_G_BPC		GENMASK(1, 0)
#define  MDP4_SRC_FORMAT_B_BPC		GENMASK(3, 2)
#define  MDP4_SRC_FORMAT_R_BPC		GENMASK(5, 4)
#define  MDP4_SRC_FORMAT_A_BPC		GENMASK(7, 6)
#define  MDP4_SRC_FORMAT_CPP		GENMASK(10, 9)
#define  MDP4_SRC_FORMAT_UNPACK_COUNT	GENMASK(14, 13)
#define  MDP4_SRC_FORMAT_UNPACK_TIGHT	BIT(17)
#define MDP4_RGB1_SRC_UNPACK		0x40054
#define MDP4_RGB1_OP_MODE		0x40058
#define MDP4_RGB1_PHASEX_STEP		0x4005c
#define MDP4_RGB1_PHASEY_STEP		0x40060
#define  MDP4_PHASE_STEP_UNITY		0x20000000
#define MDP4_RGB1_FETCH_CONFIG		0x41004

#define MDP4_DMA_P_CONFIG		0x90000
#define  MDP4_DMA_CONFIG_G_BPC		GENMASK(1, 0)
#define  MDP4_DMA_CONFIG_B_BPC		GENMASK(3, 2)
#define  MDP4_DMA_CONFIG_R_BPC		GENMASK(5, 4)
#define  MDP4_DMA_CONFIG_PACK		GENMASK(13, 8)
#define  MDP4_DMA_CONFIG_PACK_RGB	0x21
#define  MDP4_DMA_CONFIG_DITHER_EN	BIT(24)
#define MDP4_DMA_P_SRC_SIZE		0x90004
#define MDP4_DMA_P_SRC_BASE		0x90008
#define MDP4_DMA_P_SRC_STRIDE		0x9000c
#define MDP4_DMA_P_OUT_XY		0x90010
#define MDP4_DMA_P_FETCH_CONFIG		0x91004

#define MDP4_LCDC_ENABLE		0xc0000

#define MDP4_BPC5			1
#define MDP4_BPC6			2
#define MDP4_BPC8			3

#define MDP4_FETCH_BURST16_REQ8		0x47
#define MDP4_FETCH_BURST16_REQ4		0x43
#define MDP4_FETCH_BURST8_REQ8		0x27
#define MDP4_FETCH_FAST_CLK_HZ		90000000

#define MDDI_FORMAT_RGB565		0x5565
#define MDDI_FORMAT_RGB666		0x5666
#define MDDI_FORMAT_RGB888		0x5888
/* Both eyes, progressive, written to the online and offline buffers. */
#define MDDI_PIXEL_ATTR			0x00c3

#define MDP4_FRAME_TIMEOUT_MS		100

/* Lines around the start position in which a frame may start and go on. */
#define MDP4_TE_START_LINES		1
#define MDP4_TE_CONTINUE_LINES		4

struct mdp4_mddi {
	struct drm_device drm;
	void __iomem *base;
	struct clk *core_clk;
	struct clk *iface_clk;
	struct clk *bus_clk;
	struct clk *vsync_clk;
	int irq;
	bool enabled;
	bool tear_sync;

	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector *connector;

	struct completion frame_done;
};

struct mdp4_format {
	u32 fourcc;
	u32 src_format;
	u32 unpack;
};

#define MDP4_UNPACK(e0, e1, e2, e3) \
	((e0) | (e1) << 8 | (e2) << 16 | (e3) << 24)

/* Unpack elements name a component: 0 green, 1 blue, 2 red, 3 alpha. */
static const struct mdp4_format mdp4_formats[] = {
	{
		.fourcc = DRM_FORMAT_XRGB8888,
		.src_format = FIELD_PREP_CONST(MDP4_SRC_FORMAT_A_BPC, MDP4_BPC8) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_R_BPC, MDP4_BPC8) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_G_BPC, MDP4_BPC8) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_B_BPC, MDP4_BPC8) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_CPP, 3) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_UNPACK_COUNT, 3) |
			      MDP4_SRC_FORMAT_UNPACK_TIGHT,
		.unpack = MDP4_UNPACK(1, 0, 2, 3),
	}, {
		.fourcc = DRM_FORMAT_RGB565,
		.src_format = FIELD_PREP_CONST(MDP4_SRC_FORMAT_R_BPC, MDP4_BPC5) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_G_BPC, MDP4_BPC6) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_B_BPC, MDP4_BPC5) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_CPP, 1) |
			      FIELD_PREP_CONST(MDP4_SRC_FORMAT_UNPACK_COUNT, 2) |
			      MDP4_SRC_FORMAT_UNPACK_TIGHT,
		.unpack = MDP4_UNPACK(1, 0, 2, 0),
	},
};

static const u32 mdp4_fourccs[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_RGB565,
};

static struct mdp4_mddi *to_mdp4_mddi(struct drm_device *drm)
{
	return container_of(drm, struct mdp4_mddi, drm);
}

static const struct mdp4_format *mdp4_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mdp4_formats); i++)
		if (mdp4_formats[i].fourcc == fourcc)
			return &mdp4_formats[i];

	return NULL;
}

static u32 mdp4_size(u32 width, u32 height)
{
	return height << 16 | width;
}

static irqreturn_t mdp4_mddi_irq(int irq, void *data)
{
	struct mdp4_mddi *mdp = data;
	u32 status;

	status = readl(mdp->base + MDP4_INTR_STATUS);
	status &= readl(mdp->base + MDP4_INTR_ENABLE);
	if (!status)
		return IRQ_NONE;

	writel(status, mdp->base + MDP4_INTR_CLEAR);

	if (status & MDP4_IRQ_OVERLAY0_DONE)
		complete(&mdp->frame_done);

	return IRQ_HANDLED;
}

static int mdp4_mddi_clk_enable(struct mdp4_mddi *mdp)
{
	int ret;

	ret = clk_prepare_enable(mdp->bus_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(mdp->iface_clk);
	if (ret)
		goto err_bus;

	ret = clk_prepare_enable(mdp->core_clk);
	if (ret)
		goto err_iface;

	ret = clk_prepare_enable(mdp->vsync_clk);
	if (ret)
		goto err_core;

	return 0;

err_core:
	clk_disable_unprepare(mdp->core_clk);
err_iface:
	clk_disable_unprepare(mdp->iface_clk);
err_bus:
	clk_disable_unprepare(mdp->bus_clk);

	return ret;
}

static void mdp4_mddi_clk_disable(struct mdp4_mddi *mdp)
{
	clk_disable_unprepare(mdp->vsync_clk);
	clk_disable_unprepare(mdp->core_clk);
	clk_disable_unprepare(mdp->iface_clk);
	clk_disable_unprepare(mdp->bus_clk);
}

static void mdp4_mddi_set_output(struct mdp4_mddi *mdp)
{
	const struct drm_display_info *info = &mdp->connector->display_info;
	u32 bus_format = MEDIA_BUS_FMT_RGB888_1X24;
	u32 config, format, val;

	if (info->num_bus_formats)
		bus_format = info->bus_formats[0];

	config = FIELD_PREP(MDP4_DMA_CONFIG_PACK, MDP4_DMA_CONFIG_PACK_RGB);

	switch (bus_format) {
	case MEDIA_BUS_FMT_RGB565_1X16:
		format = MDDI_FORMAT_RGB565;
		config |= MDP4_DMA_CONFIG_DITHER_EN |
			  FIELD_PREP(MDP4_DMA_CONFIG_R_BPC, MDP4_BPC5) |
			  FIELD_PREP(MDP4_DMA_CONFIG_G_BPC, MDP4_BPC6) |
			  FIELD_PREP(MDP4_DMA_CONFIG_B_BPC, MDP4_BPC5);
		break;
	case MEDIA_BUS_FMT_RGB666_1X18:
		format = MDDI_FORMAT_RGB666;
		config |= MDP4_DMA_CONFIG_DITHER_EN |
			  FIELD_PREP(MDP4_DMA_CONFIG_R_BPC, MDP4_BPC6) |
			  FIELD_PREP(MDP4_DMA_CONFIG_G_BPC, MDP4_BPC6) |
			  FIELD_PREP(MDP4_DMA_CONFIG_B_BPC, MDP4_BPC6);
		break;
	default:
		format = MDDI_FORMAT_RGB888;
		config |= FIELD_PREP(MDP4_DMA_CONFIG_R_BPC, MDP4_BPC8) |
			  FIELD_PREP(MDP4_DMA_CONFIG_G_BPC, MDP4_BPC8) |
			  FIELD_PREP(MDP4_DMA_CONFIG_B_BPC, MDP4_BPC8);
		break;
	}

	writel(config, mdp->base + MDP4_DMA_P_CONFIG);

	val = readl(mdp->base + MDP4_DISP_INTF_SEL);
	val &= ~MDP4_DISP_INTF_SEL_PRIM;
	val |= FIELD_PREP(MDP4_DISP_INTF_SEL_PRIM, MDP4_INTF_MDDI);
	writel(val, mdp->base + MDP4_DISP_INTF_SEL);

	/* Primary MDDI host, client 0. */
	writel(0, mdp->base + MDP4_MDDI_PARAM_WR_SEL);
	writel(FIELD_PREP(MDP4_MDDI_PARAM_FORMAT, format) |
	       FIELD_PREP(MDP4_MDDI_PARAM_ATTR, MDDI_PIXEL_ATTR),
	       mdp->base + MDP4_MDDI_PARAM);
	writel(1, mdp->base + MDP4_MDDI_DATA_XFR);
}

/*
 * A line counter follows the panel's scan and restarts on each tearing effect
 * pulse. A frame starts shortly before the panel scans its first line.
 * Controllers before revision 2.1 also need the secondary set of registers.
 */
static void mdp4_mddi_set_tear_sync(struct mdp4_mddi *mdp,
				    const struct drm_display_mode *mode)
{
	u32 lines_per_sec = drm_mode_vrefresh(mode) * mode->vtotal;
	u32 cfg;

	if (!mdp->tear_sync || !lines_per_sec) {
		writel(0, mdp->base + MDP4_TEAR_CHECK_EN);
		return;
	}

	cfg = FIELD_PREP(MDP4_SYNC_CFG_HEIGHT, mode->vtotal - 1) |
	      MDP4_SYNC_CFG_EXT_EN | MDP4_SYNC_CFG_COUNTER_EN |
	      FIELD_PREP(MDP4_SYNC_CFG_COUNT,
			 clk_get_rate(mdp->vsync_clk) / lines_per_sec);

	writel(cfg, mdp->base + MDP4_SYNC_CFG_PRIM);
	writel(mode->vdisplay, mdp->base + MDP4_VSYNC_INIT_VAL_PRIM);
	writel(1, mdp->base + MDP4_VSYNC_OUT_CTRL_PRIM);
	writel(FIELD_PREP(MDP4_SYNC_THRESH_CONTINUE, MDP4_TE_CONTINUE_LINES) |
	       FIELD_PREP(MDP4_SYNC_THRESH_START, MDP4_TE_START_LINES),
	       mdp->base + MDP4_SYNC_THRESH_PRIM);
	writel(mode->vtotal - 1 - MDP4_TE_CONTINUE_LINES,
	       mdp->base + MDP4_START_POS_PRIM);
	writel(MDP4_TEAR_CHECK_EN_PRIM, mdp->base + MDP4_TEAR_CHECK_EN);
}

static void mdp4_mddi_crtc_atomic_enable(struct drm_crtc *crtc,
					 struct drm_atomic_state *state)
{
	struct mdp4_mddi *mdp = to_mdp4_mddi(crtc->dev);
	const struct drm_display_mode *mode = &crtc->state->adjusted_mode;
	u32 size = mdp4_size(mode->hdisplay, mode->vdisplay);
	bool fast;

	if (mdp4_mddi_clk_enable(mdp)) {
		drm_err(&mdp->drm, "failed to enable the clocks\n");
		return;
	}

	mdp->enabled = true;
	fast = clk_get_rate(mdp->core_clk) >= MDP4_FETCH_FAST_CLK_HZ;

	writel(0, mdp->base + MDP4_INTR_ENABLE);
	writel(~0, mdp->base + MDP4_INTR_CLEAR);
	writel(0, mdp->base + MDP4_LCDC_ENABLE);

	writel(3, mdp->base + MDP4_PORTMAP_MODE);
	writel(0x02222, mdp->base + MDP4_READ_CNFG);
	writel(fast ? MDP4_FETCH_BURST16_REQ8 : MDP4_FETCH_BURST8_REQ8,
	       mdp->base + MDP4_DMA_P_FETCH_CONFIG);
	writel(fast ? MDP4_FETCH_BURST16_REQ8 : MDP4_FETCH_BURST16_REQ4,
	       mdp->base + MDP4_RGB1_FETCH_CONFIG);

	writel(size, mdp->base + MDP4_OVLP0_SIZE);
	writel(MDP4_OVLP_CFG_DIRECT_OUT, mdp->base + MDP4_OVLP0_CFG);
	writel(size, mdp->base + MDP4_DMA_P_SRC_SIZE);
	writel(0, mdp->base + MDP4_DMA_P_OUT_XY);

	mdp4_mddi_set_output(mdp);
	mdp4_mddi_set_tear_sync(mdp, mode);

	writel(MDP4_IRQ_OVERLAY0_DONE, mdp->base + MDP4_INTR_ENABLE);
	enable_irq(mdp->irq);
}

static void mdp4_mddi_crtc_atomic_disable(struct drm_crtc *crtc,
					  struct drm_atomic_state *state)
{
	struct mdp4_mddi *mdp = to_mdp4_mddi(crtc->dev);

	if (!mdp->enabled)
		return;

	writel(0, mdp->base + MDP4_INTR_ENABLE);
	disable_irq(mdp->irq);
	mdp4_mddi_clk_disable(mdp);
	mdp->enabled = false;
}

static int mdp4_mddi_crtc_atomic_check(struct drm_crtc *crtc,
				       struct drm_atomic_state *state)
{
	struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);

	return drm_atomic_helper_check_crtc_primary_plane(crtc_state);
}

static void mdp4_mddi_crtc_atomic_flush(struct drm_crtc *crtc,
					struct drm_atomic_state *state)
{
	struct mdp4_mddi *mdp = to_mdp4_mddi(crtc->dev);

	if (!mdp->enabled)
		return;

	writel(MDP4_OVERLAY_FLUSH_OVLP0 | MDP4_OVERLAY_FLUSH_RGB1,
	       mdp->base + MDP4_OVERLAY_FLUSH);

	reinit_completion(&mdp->frame_done);
	writel(MDP4_IRQ_OVERLAY0_DONE, mdp->base + MDP4_INTR_CLEAR);
	writel(0, mdp->base + MDP4_OVLP0_KICK);

	if (!wait_for_completion_timeout(&mdp->frame_done,
					 msecs_to_jiffies(MDP4_FRAME_TIMEOUT_MS)))
		drm_err_ratelimited(&mdp->drm, "frame did not complete\n");
}

static const struct drm_crtc_helper_funcs mdp4_mddi_crtc_helper_funcs = {
	.atomic_check = mdp4_mddi_crtc_atomic_check,
	.atomic_enable = mdp4_mddi_crtc_atomic_enable,
	.atomic_disable = mdp4_mddi_crtc_atomic_disable,
	.atomic_flush = mdp4_mddi_crtc_atomic_flush,
};

static const struct drm_crtc_funcs mdp4_mddi_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

static int mdp4_mddi_plane_atomic_check(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);

	return drm_atomic_helper_check_plane_state(new_state, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, true);
}

static void mdp4_mddi_plane_atomic_update(struct drm_plane *plane,
					  struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct mdp4_mddi *mdp = to_mdp4_mddi(plane->dev);
	struct drm_framebuffer *fb = new_state->fb;
	const struct mdp4_format *format;
	dma_addr_t addr;
	u32 size;

	if (!mdp->enabled)
		return;

	if (!new_state->visible) {
		writel(0, mdp->base + MDP4_LAYERMIXER_IN_CFG);
		return;
	}

	format = mdp4_find_format(fb->format->format);
	addr = drm_fb_dma_get_gem_addr(fb, new_state, 0);
	size = mdp4_size(drm_rect_width(&new_state->dst),
			 drm_rect_height(&new_state->dst));

	writel(size, mdp->base + MDP4_RGB1_SRC_SIZE);
	writel(0, mdp->base + MDP4_RGB1_SRC_XY);
	writel(size, mdp->base + MDP4_RGB1_DST_SIZE);
	writel(0, mdp->base + MDP4_RGB1_DST_XY);
	writel(lower_32_bits(addr), mdp->base + MDP4_RGB1_SRCP0_BASE);
	writel(fb->pitches[0], mdp->base + MDP4_RGB1_SRC_STRIDE_A);
	writel(format->src_format, mdp->base + MDP4_RGB1_SRC_FORMAT);
	writel(format->unpack, mdp->base + MDP4_RGB1_SRC_UNPACK);
	writel(0, mdp->base + MDP4_RGB1_OP_MODE);
	writel(MDP4_PHASE_STEP_UNITY, mdp->base + MDP4_RGB1_PHASEX_STEP);
	writel(MDP4_PHASE_STEP_UNITY, mdp->base + MDP4_RGB1_PHASEY_STEP);

	writel(lower_32_bits(addr), mdp->base + MDP4_OVLP0_BASE);
	writel(fb->pitches[0], mdp->base + MDP4_OVLP0_STRIDE);
	writel(lower_32_bits(addr), mdp->base + MDP4_DMA_P_SRC_BASE);
	writel(fb->pitches[0], mdp->base + MDP4_DMA_P_SRC_STRIDE);

	writel(FIELD_PREP(MDP4_LAYERMIXER_IN_CFG_RGB1, MDP4_STAGE_BASE),
	       mdp->base + MDP4_LAYERMIXER_IN_CFG);
}

static void mdp4_mddi_plane_atomic_disable(struct drm_plane *plane,
					   struct drm_atomic_state *state)
{
	struct mdp4_mddi *mdp = to_mdp4_mddi(plane->dev);

	if (mdp->enabled)
		writel(0, mdp->base + MDP4_LAYERMIXER_IN_CFG);
}

static const struct drm_plane_helper_funcs mdp4_mddi_plane_helper_funcs = {
	.atomic_check = mdp4_mddi_plane_atomic_check,
	.atomic_update = mdp4_mddi_plane_atomic_update,
	.atomic_disable = mdp4_mddi_plane_atomic_disable,
};

static const struct drm_plane_funcs mdp4_mddi_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const struct drm_encoder_funcs mdp4_mddi_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static const struct drm_mode_config_funcs mdp4_mddi_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/* The CRTC turns the clocks on, so it has to come up before the plane. */
static const struct drm_mode_config_helper_funcs mdp4_mddi_mode_config_helpers = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

DEFINE_DRM_GEM_DMA_FOPS(mdp4_mddi_fops);

static const struct drm_driver mdp4_mddi_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &mdp4_mddi_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "qcom-mdp4-mddi",
	.desc = "Qualcomm MDP4 with an MDDI panel",
	.major = 1,
	.minor = 0,
};

static int mdp4_mddi_modeset_init(struct mdp4_mddi *mdp)
{
	struct drm_device *drm = &mdp->drm;
	struct drm_bridge *bridge;
	int ret;

	bridge = devm_drm_of_get_bridge(drm->dev, drm->dev->of_node, 0, 0);
	if (IS_ERR(bridge))
		return dev_err_probe(drm->dev, PTR_ERR(bridge),
				     "failed to get the panel\n");

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 0;
	drm->mode_config.min_height = 0;
	drm->mode_config.max_width = 2048;
	drm->mode_config.max_height = 2048;
	drm->mode_config.funcs = &mdp4_mddi_mode_config_funcs;
	drm->mode_config.helper_private = &mdp4_mddi_mode_config_helpers;

	drm_plane_helper_add(&mdp->plane, &mdp4_mddi_plane_helper_funcs);
	ret = drm_universal_plane_init(drm, &mdp->plane, 0,
				       &mdp4_mddi_plane_funcs, mdp4_fourccs,
				       ARRAY_SIZE(mdp4_fourccs), NULL,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;

	drm_crtc_helper_add(&mdp->crtc, &mdp4_mddi_crtc_helper_funcs);
	ret = drm_crtc_init_with_planes(drm, &mdp->crtc, &mdp->plane, NULL,
					&mdp4_mddi_crtc_funcs, NULL);
	if (ret)
		return ret;

	mdp->encoder.possible_crtcs = drm_crtc_mask(&mdp->crtc);
	ret = drm_encoder_init(drm, &mdp->encoder, &mdp4_mddi_encoder_funcs,
			       DRM_MODE_ENCODER_NONE, NULL);
	if (ret)
		return ret;

	ret = drm_bridge_attach(&mdp->encoder, bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	mdp->connector = drm_bridge_connector_init(drm, &mdp->encoder);
	if (IS_ERR(mdp->connector))
		return PTR_ERR(mdp->connector);

	ret = drm_connector_attach_encoder(mdp->connector, &mdp->encoder);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	return 0;
}

static int mdp4_mddi_get_te_source(struct mdp4_mddi *mdp)
{
	struct device *dev = mdp->drm.dev;
	struct device_node *ep __free(device_node) =
		of_graph_get_endpoint_by_regs(dev->of_node, 0, 0);
	const char *source;

	if (!ep || of_property_read_string(ep, "qcom,te-source", &source))
		return 0;

	if (strcmp(source, "mdp_vsync_p"))
		return dev_err_probe(dev, -EINVAL,
				     "unsupported tearing effect source %s\n",
				     source);

	if (!mdp->vsync_clk)
		return dev_err_probe(dev, -EINVAL,
				     "tear sync needs the vsync clock\n");

	mdp->tear_sync = true;

	return 0;
}

static int mdp4_mddi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mdp4_mddi *mdp;
	u32 version;
	int ret;

	mdp = devm_drm_dev_alloc(dev, &mdp4_mddi_driver, struct mdp4_mddi, drm);
	if (IS_ERR(mdp))
		return PTR_ERR(mdp);

	platform_set_drvdata(pdev, mdp);
	init_completion(&mdp->frame_done);

	mdp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mdp->base))
		return PTR_ERR(mdp->base);

	mdp->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(mdp->core_clk))
		return dev_err_probe(dev, PTR_ERR(mdp->core_clk),
				     "failed to get the core clock\n");

	mdp->iface_clk = devm_clk_get(dev, "iface");
	if (IS_ERR(mdp->iface_clk))
		return dev_err_probe(dev, PTR_ERR(mdp->iface_clk),
				     "failed to get the interface clock\n");

	mdp->bus_clk = devm_clk_get_optional(dev, "bus");
	if (IS_ERR(mdp->bus_clk))
		return dev_err_probe(dev, PTR_ERR(mdp->bus_clk),
				     "failed to get the bus clock\n");

	mdp->vsync_clk = devm_clk_get_optional(dev, "vsync");
	if (IS_ERR(mdp->vsync_clk))
		return dev_err_probe(dev, PTR_ERR(mdp->vsync_clk),
				     "failed to get the vsync clock\n");

	ret = mdp4_mddi_get_te_source(mdp);
	if (ret)
		return ret;

	mdp->irq = platform_get_irq(pdev, 0);
	if (mdp->irq < 0)
		return mdp->irq;

	ret = devm_request_irq(dev, mdp->irq, mdp4_mddi_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), mdp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = mdp4_mddi_modeset_init(mdp);
	if (ret)
		return ret;

	ret = mdp4_mddi_clk_enable(mdp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the clocks\n");

	version = readl(mdp->base + MDP4_VERSION);
	mdp4_mddi_clk_disable(mdp);
	dev_dbg(dev, "MDP version %lu.%lu\n",
		FIELD_GET(MDP4_VERSION_MAJOR, version),
		FIELD_GET(MDP4_VERSION_MINOR, version));

	ret = drm_dev_register(&mdp->drm, 0);
	if (ret)
		return ret;

	drm_client_setup(&mdp->drm, NULL);

	return 0;
}

static void mdp4_mddi_remove(struct platform_device *pdev)
{
	struct mdp4_mddi *mdp = platform_get_drvdata(pdev);

	drm_dev_unregister(&mdp->drm);
	drm_atomic_helper_shutdown(&mdp->drm);
}

static void mdp4_mddi_shutdown(struct platform_device *pdev)
{
	struct mdp4_mddi *mdp = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&mdp->drm);
}

static const struct of_device_id mdp4_mddi_of_match[] = {
	{ .compatible = "qcom,msm7630-mdp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mdp4_mddi_of_match);

static struct platform_driver mdp4_mddi_platform_driver = {
	.probe = mdp4_mddi_probe,
	.remove = mdp4_mddi_remove,
	.shutdown = mdp4_mddi_shutdown,
	.driver = {
		.name = "qcom-mdp4-mddi",
		.of_match_table = mdp4_mddi_of_match,
	},
};
module_platform_driver(mdp4_mddi_platform_driver);

MODULE_DESCRIPTION("Qualcomm MDP4 display controller with an MDDI panel");
MODULE_LICENSE("GPL");
