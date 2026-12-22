// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 / MSM8x55 global clock controller.
 *
 * Copyright (c) 2009-2012, The Linux Foundation. All rights reserved.
 */

#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/qcom,msm7630-gcc.h>

#include "clk-branch.h"
#include "clk-rcg.h"
#include "clk-regmap.h"
#include "common.h"

/* The apps shadow block sits 0x201000 above the global block. */
#define SH2(off)		(0x201000 + (off))

#define GLBL_CLK_STATE		SH2(0x0004)
#define GRP_2D_NS		SH2(0x0034)
#define CAM_VFE_MD		SH2(0x0040)
#define CAM_VFE_NS		SH2(0x0044)
#define EMDH_NS			SH2(0x0050)
#define  MDH_NS_RX_DIV		GENMASK(18, 17)
#define I2C_NS			SH2(0x0068)
#define MI2S_RX_MD		SH2(0x006c)
#define MI2S_RX_NS		SH2(0x0070)
#define  MI2S_NS_S_SRC		BIT(14)
#define MI2S_TX_MD		SH2(0x0074)
#define MI2S_TX_NS		SH2(0x0078)
#define MDC_NS			SH2(0x007c)
#define  MDC_NS_SRC		GENMASK(1, 0)
#define GRP_NS			SH2(0x0084)
#define  GRP_NS_AXI_SYNC	GENMASK(14, 12)
#define PMDH_NS			SH2(0x008c)
#define SDAC_MD			SH2(0x0098)
#define SDAC_NS			SH2(0x009c)
#define  SDAC_NS_DIV		GENMASK(15, 14)
#define SDC1_MD			SH2(0x00a0)
#define SDC1_NS			SH2(0x00a4)
#define SDC2_MD			SH2(0x00a8)
#define SDC2_NS			SH2(0x00ac)
#define SDC3_MD			SH2(0x00b0)
#define SDC3_NS			SH2(0x00b4)
#define SDC4_MD			SH2(0x00b8)
#define SDC4_NS			SH2(0x00bc)
#define TSIF_NS			SH2(0x00c4)
#define TV_MD			SH2(0x00c8)
#define TV_NS			SH2(0x00cc)
#define  TV_NS_SRC_DIV		GENMASK(15, 14)
#define UART1DM_MD		SH2(0x00d0)
#define UART1DM_NS		SH2(0x00d4)
#define UART2DM_MD		SH2(0x00d8)
#define UART2DM_NS		SH2(0x00dc)
#define UART_NS			SH2(0x00e0)
/* All source select bits clear run UART1 from TCXO. */
#define  UART_NS_SRC_MASK	(GENMASK(26, 25) | GENMASK(2, 0))
#define CLK_HALT_STATEA		SH2(0x0108)
#define CLK_HALT_STATEB		SH2(0x010c)
#define MDP_NS			SH2(0x014c)
#define MFC_MD			SH2(0x0150)
#define MFC_NS			SH2(0x0154)
#define VPE_MD			SH2(0x0158)
#define VPE_NS			SH2(0x015c)
#define JPEG_MD			SH2(0x0160)
#define JPEG_NS			SH2(0x0164)
#define CSI_MD			SH2(0x0170)
#define CSI_NS			SH2(0x0174)
#define PLL_ENA			SH2(0x0264)
#define USBH_MD			SH2(0x02bc)
#define USBH_NS			SH2(0x02c0)
#define  USBH_NS_CORE_FROM_SRC	BIT(15)
#define SPI_MD			SH2(0x02c4)
#define SPI_NS			SH2(0x02c8)
#define CLK_HALT_STATEC		SH2(0x02d4)
#define I2C_2_NS		SH2(0x02d8)
#define MI2S_MD			SH2(0x02dc)
#define MI2S_NS			SH2(0x02e0)
#define MI2S_DIV		SH2(0x02e4)
#define  MI2S_DIV_MASK		GENMASK(3, 0)
#define LPA_NS			SH2(0x02e8)
#define  LPA_NS_CODEC_SRC	GENMASK(1, 0)
#define MI2S_CODEC_RX_DIV	SH2(0x02ec)
#define MI2S_CODEC_TX_DIV	SH2(0x02f0)
#define CAM_MD			SH2(0x0370)
#define CAM_NS			SH2(0x0374)
#define GLBL_CLK_STATE_2	SH2(0x037c)
#define MDP_LCDC_MD		SH2(0x038c)
#define MDP_LCDC_NS		SH2(0x0390)
#define GLBL_CLK_ENA_SC		SH2(0x03bc)
#define GLBL_CLK_ENA_2_SC	SH2(0x03c0)
#define  GLBL_CLK_ENA_2_UMDX_P	BIT(2)
#define MDP_VSYNC		SH2(0x0460)
#define  MDP_VSYNC_SRC		GENMASK(3, 2)
#define  MDP_VSYNC_SRC_LPXO	BIT(2)
#define UART2_NS		SH2(0x0464)
#define USBH2_NS		SH2(0x046c)
#define USBH3_NS		SH2(0x0470)
#define  USBH23_NS_CORE_FROM_SRC	BIT(6)
#define HDMI_NS			SH2(0x0484)
#define  HDMI_NS_CFG		GENMASK(2, 0)
#define QUP_I2C_NS		SH2(0x04f0)
#define LPA_CORE_CLK_MA0	SH2(0x04f4)
#define LPA_CORE_CLK_MA2	SH2(0x04fc)
#define  LPA_CORE_CLK_MA_DSP	BIT(0)

#define PLL4_STATUS		0x0254
#define PLL1_STATUS		0x0334
#define PLL2_L_VAL		0x033c
#define PLL2_M_VAL		0x0340
#define PLL2_N_VAL		0x0344
#define PLL2_CONFIG		0x034c
#define PLL2_CONFIG_PRE_DIV	BIT(15)
#define PLL2_STATUS		0x0350
#define PLL3_STATUS		0x036c
#define PLL_STATUS_ACTIVE	BIT(16)

#define SH2_OWN_GLBL		0x0404
#define SH2_OWN_APPS1		0x040c
#define SH2_OWN_APPS2		0x0414
#define SH2_OWN_ROW1		0x041c
#define SH2_OWN_ROW2		0x0424
#define SH2_OWN_APPS3		0x0444

enum {
	P_TCXO,
	P_LPXO,
	P_PLL1,
	P_PLL3,
	P_PLL4,
};

static const struct clk_parent_data gcc_tcxo = {
	.fw_name = "tcxo",
};

static const struct clk_parent_data gcc_lpxo = {
	.fw_name = "lpxo",
};

/* The modem programs these PLLs, except PLL2; the apps processor votes. */
struct clk_vote_pll {
	u32 status_reg;
	unsigned long rate;
	struct clk_regmap clkr;
};

#define to_clk_vote_pll(_hw) \
	container_of(to_clk_regmap(_hw), struct clk_vote_pll, clkr)

static int clk_vote_pll_enable(struct clk_hw *hw)
{
	struct clk_vote_pll *pll = to_clk_vote_pll(hw);
	u32 val;
	int ret;

	ret = clk_enable_regmap(hw);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout_atomic(pll->clkr.regmap,
					      pll->status_reg, val,
					      val & PLL_STATUS_ACTIVE,
					      10, 1000);
	if (ret)
		clk_disable_regmap(hw);

	return ret;
}

static unsigned long clk_vote_pll_recalc_rate(struct clk_hw *hw,
					      unsigned long parent_rate)
{
	return to_clk_vote_pll(hw)->rate;
}

static const struct clk_ops clk_vote_pll_ops = {
	.enable = clk_vote_pll_enable,
	.disable = clk_disable_regmap,
	.is_enabled = clk_is_enabled_regmap,
	.recalc_rate = clk_vote_pll_recalc_rate,
};

struct pll2_freq {
	unsigned long rate;
	u32 l;
	u32 m;
	u32 n;
	bool pre_div;
};

static const struct pll2_freq pll2_freqs[] = {
	{ 806400000, 42, 0, 1, false },
	{ 1024000000, 53, 1, 3, false },
	{ 1200000000, 125, 0, 1, true },
	{ 1401600000, 73, 0, 1, false },
};

static unsigned long clk_pll2_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct regmap *regmap = to_clk_regmap(hw)->regmap;
	u32 l, m, n, config;
	u64 rate;

	regmap_read(regmap, PLL2_L_VAL, &l);
	regmap_read(regmap, PLL2_M_VAL, &m);
	regmap_read(regmap, PLL2_N_VAL, &n);
	regmap_read(regmap, PLL2_CONFIG, &config);

	rate = (u64)parent_rate * (l & 0xff);
	if (n)
		rate += div_u64((u64)parent_rate * m, n);
	if (config & PLL2_CONFIG_PRE_DIV)
		rate >>= 1;

	return rate;
}

static int clk_pll2_determine_rate(struct clk_hw *hw,
				   struct clk_rate_request *req)
{
	const struct pll2_freq *f = &pll2_freqs[0];
	int i;

	for (i = 1; i < ARRAY_SIZE(pll2_freqs); i++)
		if (pll2_freqs[i].rate <= req->rate)
			f = &pll2_freqs[i];

	req->rate = f->rate;

	return 0;
}

/* Nothing may run from the PLL while it is programmed. */
static int clk_pll2_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct regmap *regmap = to_clk_regmap(hw)->regmap;
	const struct pll2_freq *f = NULL;
	bool enabled;
	int i;

	for (i = 0; i < ARRAY_SIZE(pll2_freqs); i++)
		if (pll2_freqs[i].rate == rate)
			f = &pll2_freqs[i];

	if (!f)
		return -EINVAL;

	enabled = clk_is_enabled_regmap(hw);
	if (enabled)
		clk_disable_regmap(hw);

	regmap_write(regmap, PLL2_L_VAL, f->l);
	regmap_write(regmap, PLL2_M_VAL, f->m);
	regmap_write(regmap, PLL2_N_VAL, f->n);
	regmap_update_bits(regmap, PLL2_CONFIG, PLL2_CONFIG_PRE_DIV,
			   f->pre_div ? PLL2_CONFIG_PRE_DIV : 0);

	return enabled ? clk_vote_pll_enable(hw) : 0;
}

static const struct clk_ops clk_pll2_ops = {
	.enable = clk_vote_pll_enable,
	.disable = clk_disable_regmap,
	.is_enabled = clk_is_enabled_regmap,
	.recalc_rate = clk_pll2_recalc_rate,
	.determine_rate = clk_pll2_determine_rate,
	.set_rate = clk_pll2_set_rate,
};

static struct clk_vote_pll pll1 = {
	.status_reg = PLL1_STATUS,
	.rate = 768000000,
	.clkr = {
		.enable_reg = PLL_ENA,
		.enable_mask = BIT(1),
		.hw.init = &(struct clk_init_data){
			.name = "pll1",
			.parent_data = &gcc_tcxo,
			.num_parents = 1,
			.ops = &clk_vote_pll_ops,
		},
	},
};

static struct clk_vote_pll pll2 = {
	.status_reg = PLL2_STATUS,
	.clkr = {
		.enable_reg = PLL_ENA,
		.enable_mask = BIT(2),
		.hw.init = &(struct clk_init_data){
			.name = "pll2",
			.parent_data = &gcc_tcxo,
			.num_parents = 1,
			.ops = &clk_pll2_ops,
		},
	},
};

static struct clk_vote_pll pll3 = {
	.status_reg = PLL3_STATUS,
	.rate = 737280000,
	.clkr = {
		.enable_reg = PLL_ENA,
		.enable_mask = BIT(3),
		.hw.init = &(struct clk_init_data){
			.name = "pll3",
			.parent_data = &gcc_lpxo,
			.num_parents = 1,
			.ops = &clk_vote_pll_ops,
		},
	},
};

static struct clk_vote_pll pll4 = {
	.status_reg = PLL4_STATUS,
	.rate = 891000000,
	.clkr = {
		.enable_reg = PLL_ENA,
		.enable_mask = BIT(4),
		.hw.init = &(struct clk_init_data){
			.name = "pll4",
			.parent_data = &gcc_lpxo,
			.num_parents = 1,
			.ops = &clk_vote_pll_ops,
		},
	},
};

static struct clk_branch glbl_root_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(29),
		.hw.init = &(struct clk_init_data){
			.name = "glbl_root_clk",
			.parent_data = &gcc_lpxo,
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_li_apps_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 2,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(2),
		.hw.init = &(struct clk_init_data){
			.name = "axi_li_apps_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch adm_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 5,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(5),
		.hw.init = &(struct clk_init_data){
			.name = "adm_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_apps_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch adm_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 15,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(15),
		.hw.init = &(struct clk_init_data){
			.name = "adm_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch camif_pad_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 9,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "camif_pad_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch sdc1_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 7,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(7),
		.hw.init = &(struct clk_init_data){
			.name = "sdc1_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch sdc2_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 8,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(8),
		.hw.init = &(struct clk_init_data){
			.name = "sdc2_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch sdc3_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 27,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(27),
		.hw.init = &(struct clk_init_data){
			.name = "sdc3_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch sdc4_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 28,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(28),
		.hw.init = &(struct clk_init_data){
			.name = "sdc4_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch uart1dm_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 17,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(17),
		.hw.init = &(struct clk_init_data){
			.name = "uart1dm_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch uart2dm_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 26,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(26),
		.hw.init = &(struct clk_init_data){
			.name = "uart2dm_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch usb_hs_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 25,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(25),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch i2c_src = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = I2C_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "i2c_src",
			.parent_data = &gcc_tcxo,
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch i2c_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 15,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = I2C_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "i2c_clk",
			.parent_hws = (const struct clk_hw*[]){
				&i2c_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch i2c_2_src = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = I2C_2_NS,
		.enable_mask = BIT(2),
		.hw.init = &(struct clk_init_data){
			.name = "i2c_2_src",
			.parent_data = &gcc_tcxo,
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch i2c_2_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 2,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = I2C_2_NS,
		.enable_mask = BIT(0),
		.hw.init = &(struct clk_init_data){
			.name = "i2c_2_clk",
			.parent_hws = (const struct clk_hw*[]){
				&i2c_2_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch qup_i2c_src = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = QUP_I2C_NS,
		.enable_mask = BIT(2),
		.hw.init = &(struct clk_init_data){
			.name = "qup_i2c_src",
			.parent_data = &gcc_tcxo,
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch qup_i2c_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 31,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = QUP_I2C_NS,
		.enable_mask = BIT(0),
		.hw.init = &(struct clk_init_data){
			.name = "qup_i2c_clk",
			.parent_hws = (const struct clk_hw*[]){
				&qup_i2c_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch uart1_src = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = UART_NS,
		.enable_mask = BIT(4),
		.hw.init = &(struct clk_init_data){
			.name = "uart1_src",
			.parent_data = &gcc_tcxo,
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch uart1_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 7,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = UART_NS,
		.enable_mask = BIT(5),
		.hw.init = &(struct clk_init_data){
			.name = "uart1_clk",
			.parent_hws = (const struct clk_hw*[]){
				&uart1_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch uart2_src = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = UART2_NS,
		.enable_mask = BIT(4),
		.hw.init = &(struct clk_init_data){
			.name = "uart2_src",
			.parent_data = &gcc_tcxo,
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch uart2_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 5,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = UART2_NS,
		.enable_mask = BIT(5),
		.hw.init = &(struct clk_init_data){
			.name = "uart2_clk",
			.parent_hws = (const struct clk_hw*[]){
				&uart2_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static const struct parent_map gcc_pll3_pll1_map[] = {
	{ P_PLL3, 3 },
	{ P_PLL1, 1 },
};

static const struct clk_parent_data gcc_pll3_pll1[] = {
	{ .hw = &pll3.clkr.hw },
	{ .hw = &pll1.clkr.hw },
};

static const struct freq_tbl clk_tbl_uartdm[] = {
	{  3686400, P_PLL3, 3,   3, 200 },
	{  7372800, P_PLL3, 3,   3, 100 },
	{ 14745600, P_PLL3, 3,   3,  50 },
	{ 32000000, P_PLL3, 3,  25, 192 },
	{ 40000000, P_PLL3, 3, 125, 768 },
	{ 46400000, P_PLL3, 3, 145, 768 },
	{ 48000000, P_PLL3, 3,  25, 128 },
	{ 51200000, P_PLL3, 3,   5,  24 },
	{ 56000000, P_PLL3, 3, 175, 768 },
	{ 58982400, P_PLL3, 3,   6,  25 },
	{ 64000000, P_PLL1, 4,   1,   3 },
	{ }
};

static struct clk_rcg uart1dm_src = {
	.ns_reg = UART1DM_NS,
	.md_reg = UART1DM_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_uartdm,
	.clkr = {
		.enable_reg = UART1DM_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "uart1dm_src",
			.parent_data = gcc_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch uart1dm_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 6,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = UART1DM_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "uart1dm_clk",
			.parent_hws = (const struct clk_hw*[]){
				&uart1dm_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_rcg uart2dm_src = {
	.ns_reg = UART2DM_NS,
	.md_reg = UART2DM_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_uartdm,
	.clkr = {
		.enable_reg = UART2DM_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "uart2dm_src",
			.parent_data = gcc_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch uart2dm_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 23,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = UART2DM_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "uart2dm_clk",
			.parent_hws = (const struct clk_hw*[]){
				&uart2dm_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct parent_map gcc_lpxo_pll3_map[] = {
	{ P_LPXO, 6 },
	{ P_PLL3, 3 },
};

static const struct clk_parent_data gcc_lpxo_pll3[] = {
	{ .fw_name = "lpxo" },
	{ .hw = &pll3.clkr.hw },
};

static const struct freq_tbl clk_tbl_sdc[] = {
	{   144000, P_LPXO, 1,  1, 171 },
	{   400000, P_LPXO, 1,  2, 123 },
	{ 16027000, P_PLL3, 3, 14, 215 },
	{ 17000000, P_PLL3, 4, 19, 206 },
	{ 20480000, P_PLL3, 4, 23, 212 },
	{ 24576000, P_LPXO, 1,  0,   0 },
	{ 49152000, P_PLL3, 3,  1,   5 },
	{ }
};

static struct clk_rcg sdc1_src = {
	.ns_reg = SDC1_NS,
	.md_reg = SDC1_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 12,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_map,
	},
	.freq_tbl = clk_tbl_sdc,
	.clkr = {
		.enable_reg = SDC1_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "sdc1_src",
			.parent_data = gcc_lpxo_pll3,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch sdc1_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 1,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = SDC1_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "sdc1_clk",
			.parent_hws = (const struct clk_hw*[]){
				&sdc1_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_rcg sdc2_src = {
	.ns_reg = SDC2_NS,
	.md_reg = SDC2_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 13,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_map,
	},
	.freq_tbl = clk_tbl_sdc,
	.clkr = {
		.enable_reg = SDC2_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "sdc2_src",
			.parent_data = gcc_lpxo_pll3,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch sdc2_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = SDC2_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "sdc2_clk",
			.parent_hws = (const struct clk_hw*[]){
				&sdc2_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_rcg sdc3_src = {
	.ns_reg = SDC3_NS,
	.md_reg = SDC3_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 12,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_map,
	},
	.freq_tbl = clk_tbl_sdc,
	.clkr = {
		.enable_reg = SDC3_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "sdc3_src",
			.parent_data = gcc_lpxo_pll3,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch sdc3_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 24,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = SDC3_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "sdc3_clk",
			.parent_hws = (const struct clk_hw*[]){
				&sdc3_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_rcg sdc4_src = {
	.ns_reg = SDC4_NS,
	.md_reg = SDC4_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 13,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_map,
	},
	.freq_tbl = clk_tbl_sdc,
	.clkr = {
		.enable_reg = SDC4_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "sdc4_src",
			.parent_data = gcc_lpxo_pll3,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch sdc4_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 25,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = SDC4_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "sdc4_clk",
			.parent_hws = (const struct clk_hw*[]){
				&sdc4_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct parent_map gcc_pll1_map[] = {
	{ P_PLL1, 1 },
};

static const struct clk_parent_data gcc_pll1[] = {
	{ .hw = &pll1.clkr.hw },
};

static const struct freq_tbl clk_tbl_usb[] = {
	{ 60000000, P_PLL1, 2, 5, 32 },
	{ }
};

static struct clk_rcg usb_hs_src = {
	.ns_reg = USBH_NS,
	.md_reg = USBH_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll1_map,
	},
	.freq_tbl = clk_tbl_usb,
	.clkr = {
		.enable_reg = USBH_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs_src",
			.parent_data = gcc_pll1,
			.num_parents = ARRAY_SIZE(gcc_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch usb_hs_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 26,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = USBH_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs_clk",
			.parent_hws = (const struct clk_hw*[]){
				&usb_hs_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch usb_hs_core_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 27,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = USBH_NS,
		.enable_mask = BIT(13),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs_core_clk",
			.parent_hws = (const struct clk_hw*[]){
				&usb_hs_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch axi_li_adsp_a_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 14,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(14),
		.hw.init = &(struct clk_init_data){
			.name = "axi_li_adsp_a_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_apps_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_li_jpeg_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 19,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(19),
		.hw.init = &(struct clk_init_data){
			.name = "axi_li_jpeg_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_apps_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_li_vfe_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 23,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(23),
		.hw.init = &(struct clk_init_data){
			.name = "axi_li_vfe_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_apps_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_mdp_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 29,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(29),
		.hw.init = &(struct clk_init_data){
			.name = "axi_mdp_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_apps_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_li_vg_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 3,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(3),
		.hw.init = &(struct clk_init_data){
			.name = "axi_li_vg_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_grp_2d_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 21,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(21),
		.hw.init = &(struct clk_init_data){
			.name = "axi_grp_2d_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_vg_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_li_grp_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 22,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(22),
		.hw.init = &(struct clk_init_data){
			.name = "axi_li_grp_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_vg_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_mfc_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 20,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(20),
		.hw.init = &(struct clk_init_data){
			.name = "axi_mfc_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_vg_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_rotator_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 22,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(22),
		.hw.init = &(struct clk_init_data){
			.name = "axi_rotator_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_vg_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch axi_vpe_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 21,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(21),
		.hw.init = &(struct clk_init_data){
			.name = "axi_vpe_clk",
			.parent_hws = (const struct clk_hw*[]){
				&axi_li_vg_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch csi0_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 30,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(30),
		.hw.init = &(struct clk_init_data){
			.name = "csi0_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch emdh_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 3,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(3),
		.hw.init = &(struct clk_init_data){
			.name = "emdh_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch grp_2d_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 24,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(24),
		.hw.init = &(struct clk_init_data){
			.name = "grp_2d_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch grp_3d_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 17,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(17),
		.hw.init = &(struct clk_init_data){
			.name = "grp_3d_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch jpeg_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 24,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(24),
		.hw.init = &(struct clk_init_data){
			.name = "jpeg_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch lpa_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 7,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(7),
		.hw.init = &(struct clk_init_data){
			.name = "lpa_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch mdp_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 6,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(6),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch mfc_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 26,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(26),
		.hw.init = &(struct clk_init_data){
			.name = "mfc_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch pmdh_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 4,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(4),
		.hw.init = &(struct clk_init_data){
			.name = "pmdh_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch rotator_imem_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 23,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(23),
		.hw.init = &(struct clk_init_data){
			.name = "rotator_imem_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch rotator_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 25,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(25),
		.hw.init = &(struct clk_init_data){
			.name = "rotator_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch vfe_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 27,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(27),
		.hw.init = &(struct clk_init_data){
			.name = "vfe_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static const struct parent_map gcc_pll3_pll1_pll4_map[] = {
	{ P_PLL3, 3 },
	{ P_PLL1, 1 },
	{ P_PLL4, 2 },
};

static const struct clk_parent_data gcc_pll3_pll1_pll4[] = {
	{ .hw = &pll3.clkr.hw },
	{ .hw = &pll1.clkr.hw },
	{ .hw = &pll4.clkr.hw },
};

static const struct freq_tbl clk_tbl_mdh[] = {
	{  49152000, P_PLL3, 15 },
	{  92160000, P_PLL3, 8 },
	{ 122880000, P_PLL3, 6 },
	{ 184320000, P_PLL3, 4 },
	{ 245760000, P_PLL3, 3 },
	{ 368640000, P_PLL3, 2 },
	{ 384000000, P_PLL1, 2 },
	{ 445500000, P_PLL4, 2 },
	{ }
};

static struct clk_rcg emdh_clk = {
	.ns_reg = EMDH_NS,
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 4,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll3_pll1_pll4_map,
	},
	.freq_tbl = clk_tbl_mdh,
	.clkr = {
		.enable_reg = EMDH_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "emdh_clk",
			.parent_data = gcc_pll3_pll1_pll4,
			.num_parents = ARRAY_SIZE(gcc_pll3_pll1_pll4),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_rcg pmdh_clk = {
	.ns_reg = PMDH_NS,
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 4,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll3_pll1_pll4_map,
	},
	.freq_tbl = clk_tbl_mdh,
	.clkr = {
		.enable_reg = PMDH_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "pmdh_clk",
			.parent_data = gcc_pll3_pll1_pll4,
			.num_parents = ARRAY_SIZE(gcc_pll3_pll1_pll4),
			.ops = &clk_rcg_ops,
		},
	},
};

static const struct parent_map gcc_lpxo_pll3_pll1_map[] = {
	{ P_LPXO, 6 },
	{ P_PLL3, 3 },
	{ P_PLL1, 1 },
};

static const struct clk_parent_data gcc_lpxo_pll3_pll1[] = {
	{ .fw_name = "lpxo" },
	{ .hw = &pll3.clkr.hw },
	{ .hw = &pll1.clkr.hw },
};

static const struct freq_tbl clk_tbl_grp[] = {
	{  24576000, P_LPXO, 1 },
	{  46080000, P_PLL3, 16 },
	{  49152000, P_PLL3, 15 },
	{  52662857, P_PLL3, 14 },
	{  56713846, P_PLL3, 13 },
	{  61440000, P_PLL3, 12 },
	{  67025454, P_PLL3, 11 },
	{  73728000, P_PLL3, 10 },
	{  81920000, P_PLL3, 9 },
	{  92160000, P_PLL3, 8 },
	{ 105325714, P_PLL3, 7 },
	{ 122880000, P_PLL3, 6 },
	{ 147456000, P_PLL3, 5 },
	{ 184320000, P_PLL3, 4 },
	{ 192000000, P_PLL1, 4 },
	{ 245760000, P_PLL3, 3 },
	{ }
};

static struct clk_rcg grp_2d_src = {
	.ns_reg = GRP_2D_NS,
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 4,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_grp,
	.clkr = {
		.enable_reg = GRP_2D_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "grp_2d_src",
			.parent_data = gcc_lpxo_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch grp_2d_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 31,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = GRP_2D_NS,
		.enable_mask = BIT(7),
		.hw.init = &(struct clk_init_data){
			.name = "grp_2d_clk",
			.parent_hws = (const struct clk_hw*[]){
				&grp_2d_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_rcg grp_3d_src = {
	.ns_reg = GRP_NS,
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 4,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_grp,
	.clkr = {
		.enable_reg = GRP_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "grp_3d_src",
			.parent_data = gcc_lpxo_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch grp_3d_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 18,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = GRP_NS,
		.enable_mask = BIT(7),
		.hw.init = &(struct clk_init_data){
			.name = "grp_3d_clk",
			.parent_hws = (const struct clk_hw*[]){
				&grp_3d_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch imem_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 19,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = GRP_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "imem_clk",
			.parent_hws = (const struct clk_hw*[]){
				&grp_3d_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_mdp[] = {
	{  24576000, P_LPXO, 1 },
	{  46080000, P_PLL3, 16 },
	{  49152000, P_PLL3, 15 },
	{  52662857, P_PLL3, 14 },
	{  92160000, P_PLL3, 8 },
	{ 122880000, P_PLL3, 6 },
	{ 147456000, P_PLL3, 5 },
	{ 153600000, P_PLL1, 5 },
	{ 192000000, P_PLL1, 4 },
	{ }
};

static struct clk_rcg mdp_src = {
	.ns_reg = MDP_NS,
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 4,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_mdp,
	.clkr = {
		.enable_reg = MDP_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_src",
			.parent_data = gcc_lpxo_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch mdp_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 16,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MDP_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mdp_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_mdp_lcdc[] = {
	{ 24576000, P_LPXO, 1, 0, 0 },
	{ 30720000, P_PLL3, 4, 1, 6 },
	{ 32768000, P_PLL3, 3, 2, 15 },
	{ 40960000, P_PLL3, 2, 1, 9 },
	{ 73728000, P_PLL3, 2, 1, 5 },
	{ }
};

static struct clk_rcg mdp_lcdc_pclk_src = {
	.ns_reg = MDP_LCDC_NS,
	.md_reg = MDP_LCDC_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_map,
	},
	.freq_tbl = clk_tbl_mdp_lcdc,
	.clkr = {
		.enable_reg = MDP_LCDC_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_lcdc_pclk_src",
			.parent_data = gcc_lpxo_pll3,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch mdp_lcdc_pclk_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 28,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MDP_LCDC_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_lcdc_pclk_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mdp_lcdc_pclk_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch mdp_lcdc_pad_pclk_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 29,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MDP_LCDC_NS,
		.enable_mask = BIT(12),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_lcdc_pad_pclk_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mdp_lcdc_pclk_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch mdp_vsync_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 30,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MDP_VSYNC,
		.enable_mask = BIT(0),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_vsync_clk",
			.parent_data = &gcc_lpxo,
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch mdc_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 10,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MDC_NS,
		.enable_mask = BIT(11) | BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mdc_clk",
			.ops = &clk_branch_ops,
		},
	},
};

static const struct parent_map gcc_pll4_map[] = {
	{ P_PLL4, 2 },
};

static const struct clk_parent_data gcc_pll4[] = {
	{ .hw = &pll4.clkr.hw },
};

static const struct freq_tbl clk_tbl_tv[] = {
	{ 27000000, P_PLL4, 2, 2, 33 },
	{ 74250000, P_PLL4, 2, 1, 6 },
	{ }
};

static struct clk_rcg tv_src = {
	.ns_reg = TV_NS,
	.md_reg = TV_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll4_map,
	},
	.freq_tbl = clk_tbl_tv,
	.clkr = {
		.enable_reg = TV_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "tv_src",
			.parent_data = gcc_pll4,
			.num_parents = ARRAY_SIZE(gcc_pll4),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch tv_dac_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 27,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = TV_NS,
		.enable_mask = BIT(12),
		.hw.init = &(struct clk_init_data){
			.name = "tv_dac_clk",
			.parent_hws = (const struct clk_hw*[]){
				&tv_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch tv_enc_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 10,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = TV_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "tv_enc_clk",
			.parent_hws = (const struct clk_hw*[]){
				&tv_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch hdmi_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 7,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = HDMI_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "hdmi_clk",
			.parent_hws = (const struct clk_hw*[]){
				&tv_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_vfe_jpeg[] = {
	{  24576000, P_LPXO, 1, 0, 0 },
	{  36864000, P_PLL3, 4, 1, 5 },
	{  46080000, P_PLL3, 4, 1, 4 },
	{  61440000, P_PLL3, 4, 1, 3 },
	{  73728000, P_PLL3, 2, 1, 5 },
	{  81920000, P_PLL3, 3, 1, 3 },
	{  92160000, P_PLL3, 4, 1, 2 },
	{  98304000, P_PLL3, 3, 2, 5 },
	{ 105325714, P_PLL3, 2, 2, 7 },
	{ 122880000, P_PLL3, 2, 1, 3 },
	{ 147456000, P_PLL3, 2, 2, 5 },
	{ 153600000, P_PLL1, 2, 2, 5 },
	{ 192000000, P_PLL1, 4, 0, 0 },
	{ }
};

static struct clk_rcg jpeg_src = {
	.ns_reg = JPEG_NS,
	.md_reg = JPEG_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_vfe_jpeg,
	.clkr = {
		.enable_reg = JPEG_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "jpeg_src",
			.parent_data = gcc_lpxo_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch jpeg_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 1,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = JPEG_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "jpeg_clk",
			.parent_hws = (const struct clk_hw*[]){
				&jpeg_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_rcg vfe_src = {
	.ns_reg = CAM_VFE_NS,
	.md_reg = CAM_VFE_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_vfe_jpeg,
	.clkr = {
		.enable_reg = CAM_VFE_NS,
		.enable_mask = BIT(13),
		.hw.init = &(struct clk_init_data){
			.name = "vfe_src",
			.parent_data = gcc_lpxo_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch vfe_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = CAM_VFE_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "vfe_clk",
			.parent_hws = (const struct clk_hw*[]){
				&vfe_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch vfe_mdc_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 9,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = CAM_VFE_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "vfe_mdc_clk",
			.parent_hws = (const struct clk_hw*[]){
				&vfe_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch vfe_camif_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 13,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = CAM_VFE_NS,
		.enable_mask = BIT(15),
		.hw.init = &(struct clk_init_data){
			.name = "vfe_camif_clk",
			.parent_hws = (const struct clk_hw*[]){
				&vfe_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_cam[] = {
	{  6000000, P_PLL1, 4, 1, 32 },
	{  8000000, P_PLL1, 4, 1, 24 },
	{ 12000000, P_PLL1, 4, 1, 16 },
	{ 16000000, P_PLL1, 4, 1, 12 },
	{ 19200000, P_PLL1, 4, 1, 10 },
	{ 24000000, P_PLL1, 4, 1, 8 },
	{ 32000000, P_PLL1, 4, 1, 6 },
	{ 48000000, P_PLL1, 4, 1, 4 },
	{ 64000000, P_PLL1, 4, 1, 3 },
	{ }
};

static struct clk_rcg cam_m_clk = {
	.ns_reg = CAM_NS,
	.md_reg = CAM_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll1_map,
	},
	.freq_tbl = clk_tbl_cam,
	.clkr = {
		.enable_reg = CAM_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "cam_m_clk",
			.parent_data = gcc_pll1,
			.num_parents = ARRAY_SIZE(gcc_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static const struct freq_tbl clk_tbl_csi[] = {
	{ 153600000, P_PLL1, 2, 2, 5 },
	{ 192000000, P_PLL1, 4, 0, 0 },
	{ 384000000, P_PLL1, 2, 0, 0 },
	{ }
};

static struct clk_rcg csi0_src = {
	.ns_reg = CSI_NS,
	.md_reg = CSI_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 17,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_pll1_map,
	},
	.freq_tbl = clk_tbl_csi,
	.clkr = {
		.enable_reg = CSI_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "csi0_src",
			.parent_data = gcc_pll1,
			.num_parents = ARRAY_SIZE(gcc_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch csi0_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 17,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = CSI_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "csi0_clk",
			.parent_hws = (const struct clk_hw*[]){
				&csi0_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch csi0_vfe_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 16,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = CSI_NS,
		.enable_mask = BIT(15),
		.hw.init = &(struct clk_init_data){
			.name = "csi0_vfe_clk",
			.parent_hws = (const struct clk_hw*[]){
				&vfe_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_vpe[] = {
	{  24576000, P_LPXO, 1, 0, 0 },
	{  30720000, P_PLL3, 4, 1, 6 },
	{  61440000, P_PLL3, 4, 1, 3 },
	{  81920000, P_PLL3, 3, 1, 3 },
	{ 122880000, P_PLL3, 3, 1, 2 },
	{ 147456000, P_PLL3, 1, 1, 5 },
	{ 153600000, P_PLL1, 1, 1, 5 },
	{ }
};

static struct clk_rcg vpe_src = {
	.ns_reg = VPE_NS,
	.md_reg = VPE_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 15,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_vpe,
	.clkr = {
		.enable_reg = VPE_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "vpe_src",
			.parent_data = gcc_lpxo_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch vpe_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 10,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = VPE_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "vpe_clk",
			.parent_hws = (const struct clk_hw*[]){
				&vpe_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_mfc[] = {
	{  24576000, P_LPXO, 1, 0, 0 },
	{  30720000, P_PLL3, 4, 1, 6 },
	{  61440000, P_PLL3, 4, 1, 3 },
	{  81920000, P_PLL3, 3, 1, 3 },
	{ 122880000, P_PLL3, 3, 1, 2 },
	{ 147456000, P_PLL3, 1, 1, 5 },
	{ 153600000, P_PLL1, 1, 1, 5 },
	{ 170666667, P_PLL1, 1, 2, 9 },
	{ }
};

static struct clk_rcg mfc_src = {
	.ns_reg = MFC_NS,
	.md_reg = MFC_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 17,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_pll1_map,
	},
	.freq_tbl = clk_tbl_mfc,
	.clkr = {
		.enable_reg = MFC_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "mfc_src",
			.parent_data = gcc_lpxo_pll3_pll1,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3_pll1),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch mfc_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 12,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MFC_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mfc_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mfc_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_fixed_factor mfc_div2 = {
	.mult = 1,
	.div = 2,
	.hw.init = &(struct clk_init_data){
		.name = "mfc_div2",
		.parent_hws = (const struct clk_hw*[]){
			&mfc_src.clkr.hw
		},
		.num_parents = 1,
		.ops = &clk_fixed_factor_ops,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_branch mfc_div2_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 11,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MFC_NS,
		.enable_mask = BIT(15),
		.hw.init = &(struct clk_init_data){
			.name = "mfc_div2_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mfc_div2.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct parent_map gcc_lpxo_mux_map[] = {
	{ P_LPXO, 6 },
};

static const struct clk_parent_data gcc_lpxo_mux[] = {
	{ .fw_name = "lpxo" },
};

static const struct freq_tbl clk_tbl_mi2s_codec[] = {
	{  2048000, P_LPXO, 4, 1, 3 },
	{ 12288000, P_LPXO, 2, 0, 0 },
	{ }
};

static struct clk_rcg mi2s_codec_rx_src = {
	.ns_reg = MI2S_RX_NS,
	.md_reg = MI2S_RX_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_mux_map,
	},
	.freq_tbl = clk_tbl_mi2s_codec,
	.clkr = {
		.enable_reg = MI2S_RX_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_codec_rx_src",
			.parent_data = gcc_lpxo_mux,
			.num_parents = ARRAY_SIZE(gcc_lpxo_mux),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch mi2s_codec_rx_m_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 12,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MI2S_RX_NS,
		.enable_mask = BIT(12),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_codec_rx_m_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mi2s_codec_rx_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_fixed_factor mi2s_codec_rx_div8 = {
	.mult = 1,
	.div = 8,
	.hw.init = &(struct clk_init_data){
		.name = "mi2s_codec_rx_div8",
		.parent_hws = (const struct clk_hw*[]){
			&mi2s_codec_rx_m_clk.clkr.hw
		},
		.num_parents = 1,
		.ops = &clk_fixed_factor_ops,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_branch mi2s_codec_rx_s_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 13,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MI2S_RX_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_codec_rx_s_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mi2s_codec_rx_div8.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_rcg mi2s_codec_tx_src = {
	.ns_reg = MI2S_TX_NS,
	.md_reg = MI2S_TX_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_mux_map,
	},
	.freq_tbl = clk_tbl_mi2s_codec,
	.clkr = {
		.enable_reg = MI2S_TX_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_codec_tx_src",
			.parent_data = gcc_lpxo_mux,
			.num_parents = ARRAY_SIZE(gcc_lpxo_mux),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch mi2s_codec_tx_m_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 8,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MI2S_TX_NS,
		.enable_mask = BIT(12),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_codec_tx_m_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mi2s_codec_tx_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_fixed_factor mi2s_codec_tx_div8 = {
	.mult = 1,
	.div = 8,
	.hw.init = &(struct clk_init_data){
		.name = "mi2s_codec_tx_div8",
		.parent_hws = (const struct clk_hw*[]){
			&mi2s_codec_tx_m_clk.clkr.hw
		},
		.num_parents = 1,
		.ops = &clk_fixed_factor_ops,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_branch mi2s_codec_tx_s_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 11,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MI2S_TX_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_codec_tx_s_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mi2s_codec_tx_div8.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_mi2s[] = {
	{ 12288000, P_LPXO, 2, 0, 0 },
	{ }
};

static struct clk_rcg mi2s_src = {
	.ns_reg = MI2S_NS,
	.md_reg = MI2S_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_mux_map,
	},
	.freq_tbl = clk_tbl_mi2s,
	.clkr = {
		.enable_reg = MI2S_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_src",
			.parent_data = gcc_lpxo_mux,
			.num_parents = ARRAY_SIZE(gcc_lpxo_mux),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch mi2s_m_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 4,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MI2S_NS,
		.enable_mask = BIT(12),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_m_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mi2s_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_fixed_factor mi2s_div8 = {
	.mult = 1,
	.div = 8,
	.hw.init = &(struct clk_init_data){
		.name = "mi2s_div8",
		.parent_hws = (const struct clk_hw*[]){
			&mi2s_m_clk.clkr.hw
		},
		.num_parents = 1,
		.ops = &clk_fixed_factor_ops,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_branch mi2s_s_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 3,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = MI2S_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mi2s_s_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mi2s_div8.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct parent_map gcc_sdac_lpxo_map[] = {
	{ P_LPXO, 5 },
};

static const struct clk_parent_data gcc_sdac_lpxo[] = {
	{ .fw_name = "lpxo" },
};

static const struct freq_tbl clk_tbl_sdac[] = {
	{  256000, P_LPXO, 4, 1, 24 },
	{  352800, P_LPXO, 1, 147, 10240 },
	{  384000, P_LPXO, 4, 1, 16 },
	{  512000, P_LPXO, 4, 1, 12 },
	{  705600, P_LPXO, 1, 147, 5120 },
	{  768000, P_LPXO, 4, 1, 8 },
	{ 1024000, P_LPXO, 4, 1, 6 },
	{ 1411200, P_LPXO, 1, 147, 2560 },
	{ 1536000, P_LPXO, 4, 1, 4 },
	{ }
};

static struct clk_rcg sdac_src = {
	.ns_reg = SDAC_NS,
	.md_reg = SDAC_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 16,
		.m_val_shift = 16,
		.width = 16,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_sdac_lpxo_map,
	},
	.freq_tbl = clk_tbl_sdac,
	.clkr = {
		.enable_reg = SDAC_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "sdac_src",
			.parent_data = gcc_sdac_lpxo,
			.num_parents = ARRAY_SIZE(gcc_sdac_lpxo),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch sdac_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 2,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = SDAC_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "sdac_clk",
			.parent_hws = (const struct clk_hw*[]){
				&sdac_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch sdac_m_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 17,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = SDAC_NS,
		.enable_mask = BIT(12),
		.hw.init = &(struct clk_init_data){
			.name = "sdac_m_clk",
			.parent_hws = (const struct clk_hw*[]){
				&sdac_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch lpa_codec_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 6,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = LPA_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "lpa_codec_clk",
			.parent_hws = (const struct clk_hw*[]){
				&mi2s_codec_rx_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch lpa_core_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 5,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = LPA_NS,
		.enable_mask = BIT(5),
		.hw.init = &(struct clk_init_data){
			.name = "lpa_core_clk",
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch ce_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 6,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(6),
		.hw.init = &(struct clk_init_data){
			.name = "ce_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch tsif_p_clk = {
	.halt_reg = GLBL_CLK_STATE,
	.halt_bit = 18,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_SC,
		.enable_mask = BIT(18),
		.hw.init = &(struct clk_init_data){
			.name = "tsif_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch usb_hs2_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 8,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(8),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs2_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch usb_hs3_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 9,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs3_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch spi_p_clk = {
	.halt_reg = GLBL_CLK_STATE_2,
	.halt_bit = 10,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_SC,
		.enable_mask = BIT(10),
		.hw.init = &(struct clk_init_data){
			.name = "spi_p_clk",
			.parent_hws = (const struct clk_hw*[]){
				&glbl_root_clk.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch tsif_ref_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 11,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = TSIF_NS,
		.enable_mask = BIT(11) | BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "tsif_ref_clk",
			.parent_hws = (const struct clk_hw*[]){
				&tv_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
		},
	},
};

static struct clk_branch usb_hs2_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 3,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = USBH2_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs2_clk",
			.parent_hws = (const struct clk_hw*[]){
				&usb_hs_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch usb_hs2_core_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 28,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = USBH2_NS,
		.enable_mask = BIT(4),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs2_core_clk",
			.parent_hws = (const struct clk_hw*[]){
				&usb_hs_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch usb_hs3_clk = {
	.halt_reg = CLK_HALT_STATEB,
	.halt_bit = 2,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = USBH3_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs3_clk",
			.parent_hws = (const struct clk_hw*[]){
				&usb_hs_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_branch usb_hs3_core_clk = {
	.halt_reg = CLK_HALT_STATEA,
	.halt_bit = 29,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = USBH3_NS,
		.enable_mask = BIT(4),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs3_core_clk",
			.parent_hws = (const struct clk_hw*[]){
				&usb_hs_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static const struct freq_tbl clk_tbl_spi[] = {
	{  9963243, P_PLL3, 4, 2, 37 },
	{ 24576000, P_LPXO, 1 },
	{ 26331429, P_PLL3, 4, 1, 7 },
	{ }
};

static struct clk_rcg spi_src = {
	.ns_reg = SPI_NS,
	.md_reg = SPI_MD,
	.mn = {
		.mnctr_en_bit = 8,
		.mnctr_reset_bit = 7,
		.mnctr_mode_shift = 5,
		.n_val_shift = 12,
		.m_val_shift = 8,
		.width = 8,
	},
	.p = {
		.pre_div_shift = 3,
		.pre_div_width = 2,
	},
	.s = {
		.src_sel_shift = 0,
		.parent_map = gcc_lpxo_pll3_map,
	},
	.freq_tbl = clk_tbl_spi,
	.clkr = {
		.enable_reg = SPI_NS,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "spi_src",
			.parent_data = gcc_lpxo_pll3,
			.num_parents = ARRAY_SIZE(gcc_lpxo_pll3),
			.ops = &clk_rcg_ops,
		},
	},
};

static struct clk_branch spi_clk = {
	.halt_reg = CLK_HALT_STATEC,
	.halt_bit = 0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = SPI_NS,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "spi_clk",
			.parent_hws = (const struct clk_hw*[]){
				&spi_src.clkr.hw
			},
			.num_parents = 1,
			.ops = &clk_branch_ops,
			.flags = CLK_SET_RATE_PARENT,
		},
	},
};

static struct clk_regmap *gcc_msm7x30_clks[] = {
	[PLL1] = &pll1.clkr,
	[PLL2] = &pll2.clkr,
	[PLL3] = &pll3.clkr,
	[PLL4] = &pll4.clkr,
	[GLBL_ROOT_CLK] = &glbl_root_clk.clkr,
	[AXI_LI_APPS_CLK] = &axi_li_apps_clk.clkr,
	[ADM_CLK] = &adm_clk.clkr,
	[ADM_P_CLK] = &adm_p_clk.clkr,
	[CAMIF_PAD_P_CLK] = &camif_pad_p_clk.clkr,
	[SDC1_P_CLK] = &sdc1_p_clk.clkr,
	[SDC2_P_CLK] = &sdc2_p_clk.clkr,
	[SDC3_P_CLK] = &sdc3_p_clk.clkr,
	[SDC4_P_CLK] = &sdc4_p_clk.clkr,
	[UART1DM_P_CLK] = &uart1dm_p_clk.clkr,
	[UART2DM_P_CLK] = &uart2dm_p_clk.clkr,
	[USB_HS_P_CLK] = &usb_hs_p_clk.clkr,
	[I2C_SRC] = &i2c_src.clkr,
	[I2C_CLK] = &i2c_clk.clkr,
	[I2C_2_SRC] = &i2c_2_src.clkr,
	[I2C_2_CLK] = &i2c_2_clk.clkr,
	[QUP_I2C_SRC] = &qup_i2c_src.clkr,
	[QUP_I2C_CLK] = &qup_i2c_clk.clkr,
	[UART1_SRC] = &uart1_src.clkr,
	[UART1_CLK] = &uart1_clk.clkr,
	[UART2_SRC] = &uart2_src.clkr,
	[UART2_CLK] = &uart2_clk.clkr,
	[UART1DM_SRC] = &uart1dm_src.clkr,
	[UART1DM_CLK] = &uart1dm_clk.clkr,
	[UART2DM_SRC] = &uart2dm_src.clkr,
	[UART2DM_CLK] = &uart2dm_clk.clkr,
	[SDC1_SRC] = &sdc1_src.clkr,
	[SDC1_CLK] = &sdc1_clk.clkr,
	[SDC2_SRC] = &sdc2_src.clkr,
	[SDC2_CLK] = &sdc2_clk.clkr,
	[SDC3_SRC] = &sdc3_src.clkr,
	[SDC3_CLK] = &sdc3_clk.clkr,
	[SDC4_SRC] = &sdc4_src.clkr,
	[SDC4_CLK] = &sdc4_clk.clkr,
	[USB_HS_SRC] = &usb_hs_src.clkr,
	[USB_HS_CLK] = &usb_hs_clk.clkr,
	[USB_HS_CORE_CLK] = &usb_hs_core_clk.clkr,
	[AXI_LI_ADSP_A_CLK] = &axi_li_adsp_a_clk.clkr,
	[AXI_LI_JPEG_CLK] = &axi_li_jpeg_clk.clkr,
	[AXI_LI_VFE_CLK] = &axi_li_vfe_clk.clkr,
	[AXI_MDP_CLK] = &axi_mdp_clk.clkr,
	[AXI_LI_VG_CLK] = &axi_li_vg_clk.clkr,
	[AXI_GRP_2D_CLK] = &axi_grp_2d_clk.clkr,
	[AXI_LI_GRP_CLK] = &axi_li_grp_clk.clkr,
	[AXI_MFC_CLK] = &axi_mfc_clk.clkr,
	[AXI_ROTATOR_CLK] = &axi_rotator_clk.clkr,
	[AXI_VPE_CLK] = &axi_vpe_clk.clkr,
	[CSI0_P_CLK] = &csi0_p_clk.clkr,
	[EMDH_P_CLK] = &emdh_p_clk.clkr,
	[GRP_2D_P_CLK] = &grp_2d_p_clk.clkr,
	[GRP_3D_P_CLK] = &grp_3d_p_clk.clkr,
	[JPEG_P_CLK] = &jpeg_p_clk.clkr,
	[LPA_P_CLK] = &lpa_p_clk.clkr,
	[MDP_P_CLK] = &mdp_p_clk.clkr,
	[MFC_P_CLK] = &mfc_p_clk.clkr,
	[PMDH_P_CLK] = &pmdh_p_clk.clkr,
	[ROTATOR_IMEM_CLK] = &rotator_imem_clk.clkr,
	[ROTATOR_P_CLK] = &rotator_p_clk.clkr,
	[VFE_P_CLK] = &vfe_p_clk.clkr,
	[EMDH_CLK] = &emdh_clk.clkr,
	[PMDH_CLK] = &pmdh_clk.clkr,
	[GRP_2D_SRC] = &grp_2d_src.clkr,
	[GRP_2D_CLK] = &grp_2d_clk.clkr,
	[GRP_3D_SRC] = &grp_3d_src.clkr,
	[GRP_3D_CLK] = &grp_3d_clk.clkr,
	[IMEM_CLK] = &imem_clk.clkr,
	[MDP_SRC] = &mdp_src.clkr,
	[MDP_CLK] = &mdp_clk.clkr,
	[MDP_LCDC_PCLK_SRC] = &mdp_lcdc_pclk_src.clkr,
	[MDP_LCDC_PCLK_CLK] = &mdp_lcdc_pclk_clk.clkr,
	[MDP_LCDC_PAD_PCLK_CLK] = &mdp_lcdc_pad_pclk_clk.clkr,
	[MDP_VSYNC_CLK] = &mdp_vsync_clk.clkr,
	[MDC_CLK] = &mdc_clk.clkr,
	[TV_SRC] = &tv_src.clkr,
	[TV_DAC_CLK] = &tv_dac_clk.clkr,
	[TV_ENC_CLK] = &tv_enc_clk.clkr,
	[HDMI_CLK] = &hdmi_clk.clkr,
	[JPEG_SRC] = &jpeg_src.clkr,
	[JPEG_CLK] = &jpeg_clk.clkr,
	[VFE_SRC] = &vfe_src.clkr,
	[VFE_CLK] = &vfe_clk.clkr,
	[VFE_MDC_CLK] = &vfe_mdc_clk.clkr,
	[VFE_CAMIF_CLK] = &vfe_camif_clk.clkr,
	[CAM_M_CLK] = &cam_m_clk.clkr,
	[CSI0_SRC] = &csi0_src.clkr,
	[CSI0_CLK] = &csi0_clk.clkr,
	[CSI0_VFE_CLK] = &csi0_vfe_clk.clkr,
	[VPE_SRC] = &vpe_src.clkr,
	[VPE_CLK] = &vpe_clk.clkr,
	[MFC_SRC] = &mfc_src.clkr,
	[MFC_CLK] = &mfc_clk.clkr,
	[MFC_DIV2_CLK] = &mfc_div2_clk.clkr,
	[MI2S_CODEC_RX_SRC] = &mi2s_codec_rx_src.clkr,
	[MI2S_CODEC_RX_M_CLK] = &mi2s_codec_rx_m_clk.clkr,
	[MI2S_CODEC_RX_S_CLK] = &mi2s_codec_rx_s_clk.clkr,
	[MI2S_CODEC_TX_SRC] = &mi2s_codec_tx_src.clkr,
	[MI2S_CODEC_TX_M_CLK] = &mi2s_codec_tx_m_clk.clkr,
	[MI2S_CODEC_TX_S_CLK] = &mi2s_codec_tx_s_clk.clkr,
	[MI2S_SRC] = &mi2s_src.clkr,
	[MI2S_M_CLK] = &mi2s_m_clk.clkr,
	[MI2S_S_CLK] = &mi2s_s_clk.clkr,
	[SDAC_SRC] = &sdac_src.clkr,
	[SDAC_CLK] = &sdac_clk.clkr,
	[SDAC_M_CLK] = &sdac_m_clk.clkr,
	[LPA_CODEC_CLK] = &lpa_codec_clk.clkr,
	[LPA_CORE_CLK] = &lpa_core_clk.clkr,
	[SPI_SRC] = &spi_src.clkr,
	[SPI_CLK] = &spi_clk.clkr,
	[SPI_P_CLK] = &spi_p_clk.clkr,
	[TSIF_REF_CLK] = &tsif_ref_clk.clkr,
	[TSIF_P_CLK] = &tsif_p_clk.clkr,
	[CE_CLK] = &ce_clk.clkr,
	[USB_HS2_CLK] = &usb_hs2_clk.clkr,
	[USB_HS2_CORE_CLK] = &usb_hs2_core_clk.clkr,
	[USB_HS2_P_CLK] = &usb_hs2_p_clk.clkr,
	[USB_HS3_CLK] = &usb_hs3_clk.clkr,
	[USB_HS3_CORE_CLK] = &usb_hs3_core_clk.clkr,
	[USB_HS3_P_CLK] = &usb_hs3_p_clk.clkr,
};

/* Set bits in SH2_OWN mark clocks the modem handed to the apps processor. */
static const struct {
	u8 clk;
	u16 reg;
	u8 bit;
} gcc_msm7x30_owners[] = {
	{ ADM_CLK, SH2_OWN_GLBL, 8 },
	{ ADM_P_CLK, SH2_OWN_GLBL, 13 },
	{ UART1DM_P_CLK, SH2_OWN_GLBL, 8 },
	{ UART2DM_P_CLK, SH2_OWN_GLBL, 8 },
	{ CAMIF_PAD_P_CLK, SH2_OWN_APPS3, 6 },
	{ I2C_SRC, SH2_OWN_ROW1, 11 },
	{ I2C_CLK, SH2_OWN_ROW1, 11 },
	{ I2C_2_SRC, SH2_OWN_ROW1, 12 },
	{ I2C_2_CLK, SH2_OWN_ROW1, 12 },
	{ SDC1_SRC, SH2_OWN_ROW1, 23 },
	{ SDC1_CLK, SH2_OWN_ROW1, 23 },
	{ SDC1_P_CLK, SH2_OWN_ROW1, 23 },
	{ SDC2_SRC, SH2_OWN_ROW1, 25 },
	{ SDC2_CLK, SH2_OWN_ROW1, 25 },
	{ SDC2_P_CLK, SH2_OWN_ROW1, 25 },
	{ SDC3_SRC, SH2_OWN_ROW1, 27 },
	{ SDC3_CLK, SH2_OWN_ROW1, 27 },
	{ SDC3_P_CLK, SH2_OWN_ROW1, 27 },
	{ SDC4_SRC, SH2_OWN_ROW1, 29 },
	{ SDC4_CLK, SH2_OWN_ROW1, 29 },
	{ SDC4_P_CLK, SH2_OWN_ROW1, 29 },
	{ UART2_SRC, SH2_OWN_ROW1, 0 },
	{ UART2_CLK, SH2_OWN_ROW1, 0 },
	{ QUP_I2C_SRC, SH2_OWN_ROW2, 3 },
	{ QUP_I2C_CLK, SH2_OWN_ROW2, 3 },
	{ UART1_SRC, SH2_OWN_ROW2, 9 },
	{ UART1_CLK, SH2_OWN_ROW2, 9 },
	{ UART1DM_SRC, SH2_OWN_ROW2, 6 },
	{ UART1DM_CLK, SH2_OWN_ROW2, 6 },
	{ UART2DM_SRC, SH2_OWN_ROW2, 8 },
	{ UART2DM_CLK, SH2_OWN_ROW2, 8 },
	{ USB_HS_SRC, SH2_OWN_ROW2, 11 },
	{ USB_HS_CLK, SH2_OWN_ROW2, 11 },
	{ USB_HS_CORE_CLK, SH2_OWN_ROW2, 11 },
	{ USB_HS_P_CLK, SH2_OWN_ROW2, 11 },
	{ AXI_ROTATOR_CLK, SH2_OWN_GLBL, 13 },
	{ CSI0_P_CLK, SH2_OWN_APPS3, 11 },
	{ EMDH_P_CLK, SH2_OWN_ROW1, 7 },
	{ GRP_2D_P_CLK, SH2_OWN_APPS1, 6 },
	{ GRP_3D_P_CLK, SH2_OWN_APPS2, 0 },
	{ JPEG_P_CLK, SH2_OWN_APPS1, 0 },
	{ LPA_P_CLK, SH2_OWN_APPS1, 23 },
	{ MDP_P_CLK, SH2_OWN_APPS2, 4 },
	{ MFC_P_CLK, SH2_OWN_APPS3, 2 },
	{ PMDH_P_CLK, SH2_OWN_ROW1, 19 },
	{ ROTATOR_IMEM_CLK, SH2_OWN_GLBL, 13 },
	{ ROTATOR_P_CLK, SH2_OWN_GLBL, 13 },
	{ VFE_P_CLK, SH2_OWN_APPS1, 8 },
	{ EMDH_CLK, SH2_OWN_ROW1, 7 },
	{ PMDH_CLK, SH2_OWN_ROW1, 19 },
	{ GRP_2D_SRC, SH2_OWN_APPS1, 6 },
	{ GRP_2D_CLK, SH2_OWN_APPS1, 6 },
	{ GRP_3D_SRC, SH2_OWN_APPS2, 0 },
	{ GRP_3D_CLK, SH2_OWN_APPS2, 0 },
	{ IMEM_CLK, SH2_OWN_APPS2, 0 },
	{ MDP_SRC, SH2_OWN_APPS3, 0 },
	{ MDP_CLK, SH2_OWN_APPS3, 0 },
	{ MDP_LCDC_PCLK_SRC, SH2_OWN_APPS2, 4 },
	{ MDP_LCDC_PCLK_CLK, SH2_OWN_APPS2, 4 },
	{ MDP_LCDC_PAD_PCLK_CLK, SH2_OWN_APPS2, 4 },
	{ MDP_VSYNC_CLK, SH2_OWN_APPS2, 28 },
	{ MDC_CLK, SH2_OWN_ROW1, 17 },
	{ TV_SRC, SH2_OWN_APPS2, 2 },
	{ TV_DAC_CLK, SH2_OWN_APPS2, 2 },
	{ TV_ENC_CLK, SH2_OWN_APPS2, 2 },
	{ HDMI_CLK, SH2_OWN_APPS1, 31 },
	{ JPEG_SRC, SH2_OWN_APPS1, 0 },
	{ JPEG_CLK, SH2_OWN_APPS1, 0 },
	{ VFE_SRC, SH2_OWN_APPS1, 8 },
	{ VFE_CLK, SH2_OWN_APPS1, 8 },
	{ VFE_MDC_CLK, SH2_OWN_APPS1, 8 },
	{ VFE_CAMIF_CLK, SH2_OWN_APPS1, 8 },
	{ CAM_M_CLK, SH2_OWN_APPS3, 6 },
	{ CSI0_SRC, SH2_OWN_APPS3, 11 },
	{ CSI0_CLK, SH2_OWN_APPS3, 11 },
	{ CSI0_VFE_CLK, SH2_OWN_APPS3, 11 },
	{ VPE_SRC, SH2_OWN_APPS3, 4 },
	{ VPE_CLK, SH2_OWN_APPS3, 4 },
	{ MFC_SRC, SH2_OWN_APPS3, 2 },
	{ MFC_CLK, SH2_OWN_APPS3, 2 },
	{ MFC_DIV2_CLK, SH2_OWN_APPS3, 2 },
	{ MI2S_CODEC_RX_SRC, SH2_OWN_APPS1, 12 },
	{ MI2S_CODEC_RX_M_CLK, SH2_OWN_APPS1, 12 },
	{ MI2S_CODEC_RX_S_CLK, SH2_OWN_APPS1, 12 },
	{ MI2S_CODEC_TX_SRC, SH2_OWN_APPS1, 14 },
	{ MI2S_CODEC_TX_M_CLK, SH2_OWN_APPS1, 14 },
	{ MI2S_CODEC_TX_S_CLK, SH2_OWN_APPS1, 14 },
	{ MI2S_SRC, SH2_OWN_APPS1, 28 },
	{ MI2S_M_CLK, SH2_OWN_APPS1, 28 },
	{ MI2S_S_CLK, SH2_OWN_APPS1, 28 },
	{ SDAC_SRC, SH2_OWN_APPS1, 26 },
	{ SDAC_CLK, SH2_OWN_APPS1, 26 },
	{ SDAC_M_CLK, SH2_OWN_APPS1, 26 },
	{ LPA_CODEC_CLK, SH2_OWN_APPS1, 23 },
	{ LPA_CORE_CLK, SH2_OWN_APPS1, 23 },
	{ SPI_SRC, SH2_OWN_ROW2, 1 },
	{ SPI_CLK, SH2_OWN_ROW2, 1 },
	{ SPI_P_CLK, SH2_OWN_ROW2, 1 },
	{ TSIF_REF_CLK, SH2_OWN_APPS2, 5 },
	{ TSIF_P_CLK, SH2_OWN_APPS2, 5 },
	{ CE_CLK, SH2_OWN_GLBL, 8 },
	{ USB_HS2_CLK, SH2_OWN_ROW1, 2 },
	{ USB_HS2_CORE_CLK, SH2_OWN_ROW1, 2 },
	{ USB_HS2_P_CLK, SH2_OWN_ROW1, 2 },
	{ USB_HS3_CLK, SH2_OWN_ROW1, 4 },
	{ USB_HS3_CORE_CLK, SH2_OWN_ROW1, 4 },
	{ USB_HS3_P_CLK, SH2_OWN_ROW1, 4 },
};

static struct clk_hw *gcc_msm7x30_hws[] = {
	&mfc_div2.hw,
	&mi2s_codec_rx_div8.hw,
	&mi2s_codec_tx_div8.hw,
	&mi2s_div8.hw,
};

/* Fixed register fields the clock tree above relies on. */
static const struct {
	u8 clk;
	u32 reg;
	u32 mask;
	u32 val;
} gcc_msm7x30_reg_init[] = {
	{ UART1_SRC, UART_NS, UART_NS_SRC_MASK, 0 },
	{ USB_HS_CORE_CLK, USBH_NS, USBH_NS_CORE_FROM_SRC,
	  USBH_NS_CORE_FROM_SRC },
	{ USB_HS2_CORE_CLK, USBH2_NS, USBH23_NS_CORE_FROM_SRC,
	  USBH23_NS_CORE_FROM_SRC },
	{ USB_HS3_CORE_CLK, USBH3_NS, USBH23_NS_CORE_FROM_SRC,
	  USBH23_NS_CORE_FROM_SRC },
	{ EMDH_CLK, EMDH_NS, MDH_NS_RX_DIV, MDH_NS_RX_DIV },
	{ PMDH_CLK, PMDH_NS, MDH_NS_RX_DIV, MDH_NS_RX_DIV },
	{ GRP_2D_SRC, GRP_2D_NS, GRP_NS_AXI_SYNC, 0 },
	{ GRP_3D_SRC, GRP_NS, GRP_NS_AXI_SYNC, 0 },
	{ MDP_VSYNC_CLK, MDP_VSYNC, MDP_VSYNC_SRC, MDP_VSYNC_SRC_LPXO },
	{ MDC_CLK, MDC_NS, MDC_NS_SRC, MDC_NS_SRC },
	{ TV_SRC, TV_NS, TV_NS_SRC_DIV, 0 },
	{ HDMI_CLK, HDMI_NS, HDMI_NS_CFG, 0 },
	{ MI2S_CODEC_RX_S_CLK, MI2S_RX_NS, MI2S_NS_S_SRC, 0 },
	{ MI2S_CODEC_RX_S_CLK, MI2S_CODEC_RX_DIV, MI2S_DIV_MASK, 0xd },
	{ MI2S_CODEC_TX_S_CLK, MI2S_TX_NS, MI2S_NS_S_SRC, 0 },
	{ MI2S_CODEC_TX_S_CLK, MI2S_CODEC_TX_DIV, MI2S_DIV_MASK, 0xd },
	{ MI2S_S_CLK, MI2S_NS, MI2S_NS_S_SRC, 0 },
	{ MI2S_S_CLK, MI2S_DIV, MI2S_DIV_MASK, 0x7 },
	{ SDAC_SRC, SDAC_NS, SDAC_NS_DIV, 0 },
	{ LPA_CODEC_CLK, LPA_NS, LPA_NS_CODEC_SRC, 0 },
	{ LPA_CORE_CLK, LPA_CORE_CLK_MA0, LPA_CORE_CLK_MA_DSP,
	  LPA_CORE_CLK_MA_DSP },
	{ LPA_CORE_CLK, LPA_CORE_CLK_MA2, LPA_CORE_CLK_MA_DSP,
	  LPA_CORE_CLK_MA_DSP },
};

static const struct regmap_config gcc_msm7x30_regmap_config = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= SH2(0x04fc),
	.fast_io	= true,
};

static const struct qcom_cc_desc gcc_msm7x30_desc = {
	.config = &gcc_msm7x30_regmap_config,
	.clks = gcc_msm7x30_clks,
	.num_clks = ARRAY_SIZE(gcc_msm7x30_clks),
	.clk_hws = gcc_msm7x30_hws,
	.num_clk_hws = ARRAY_SIZE(gcc_msm7x30_hws),
};

struct gcc_msm7x30_remote {
	struct clk_regmap clkr;
	struct clk_init_data init;
	struct clk_parent_data parent;
};

static const struct clk_ops gcc_msm7x30_remote_ops = {
};

/* A clock the modem kept is handed out as its proc_comm version. */
static struct clk_regmap *gcc_msm7x30_remote_clk(struct device *dev,
						 const char *name)
{
	struct gcc_msm7x30_remote *remote;

	if (of_property_match_string(dev->of_node, "clock-names", name) < 0)
		return NULL;

	remote = devm_kzalloc(dev, sizeof(*remote), GFP_KERNEL);
	if (!remote)
		return NULL;

	remote->parent.fw_name = name;
	remote->init.name = name;
	remote->init.parent_data = &remote->parent;
	remote->init.num_parents = 1;
	remote->init.ops = &gcc_msm7x30_remote_ops;
	remote->init.flags = CLK_SET_RATE_PARENT;
	remote->clkr.hw.init = &remote->init;

	return &remote->clkr;
}

static void gcc_msm7x30_drop_remote_clocks(struct device *dev,
					   struct regmap *regmap)
{
	unsigned int i, clk;
	const char *name;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(gcc_msm7x30_owners); i++) {
		regmap_read(regmap, gcc_msm7x30_owners[i].reg, &val);
		if (val & BIT(gcc_msm7x30_owners[i].bit))
			continue;

		clk = gcc_msm7x30_owners[i].clk;
		name = gcc_msm7x30_clks[clk]->hw.init->name;
		dev_dbg(dev, "%s is controlled by the modem\n", name);
		gcc_msm7x30_clks[clk] = gcc_msm7x30_remote_clk(dev, name);
	}
}

static const struct of_device_id gcc_msm7x30_match_table[] = {
	{ .compatible = "qcom,msm7630-gcc" },
	{ }
};
MODULE_DEVICE_TABLE(of, gcc_msm7x30_match_table);

static int gcc_msm7x30_probe(struct platform_device *pdev)
{
	struct regmap *regmap;
	unsigned int i;

	regmap = qcom_cc_map(pdev, &gcc_msm7x30_desc);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	/* Gating UMDX_P is known to cause problems. */
	regmap_set_bits(regmap, GLBL_CLK_ENA_2_SC, GLBL_CLK_ENA_2_UMDX_P);

	gcc_msm7x30_drop_remote_clocks(&pdev->dev, regmap);

	for (i = 0; i < ARRAY_SIZE(gcc_msm7x30_reg_init); i++) {
		if (!gcc_msm7x30_clks[gcc_msm7x30_reg_init[i].clk])
			continue;

		regmap_update_bits(regmap, gcc_msm7x30_reg_init[i].reg,
				   gcc_msm7x30_reg_init[i].mask,
				   gcc_msm7x30_reg_init[i].val);
	}

	return qcom_cc_really_probe(&pdev->dev, &gcc_msm7x30_desc, regmap);
}

static struct platform_driver gcc_msm7x30_driver = {
	.probe		= gcc_msm7x30_probe,
	.driver		= {
		.name	= "gcc-msm7x30",
		.of_match_table = gcc_msm7x30_match_table,
		.suppress_bind_attrs = true,
	},
};

static int __init gcc_msm7x30_init(void)
{
	return platform_driver_register(&gcc_msm7x30_driver);
}
core_initcall(gcc_msm7x30_init);

static void __exit gcc_msm7x30_exit(void)
{
	platform_driver_unregister(&gcc_msm7x30_driver);
}
module_exit(gcc_msm7x30_exit);

MODULE_DESCRIPTION("Qualcomm MSM7x30 / MSM8x55 global clock controller");
MODULE_LICENSE("GPL");
