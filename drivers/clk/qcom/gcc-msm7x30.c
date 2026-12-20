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
#define I2C_NS			SH2(0x0068)
#define SDC1_MD			SH2(0x00a0)
#define SDC1_NS			SH2(0x00a4)
#define SDC2_MD			SH2(0x00a8)
#define SDC2_NS			SH2(0x00ac)
#define SDC3_MD			SH2(0x00b0)
#define SDC3_NS			SH2(0x00b4)
#define SDC4_MD			SH2(0x00b8)
#define SDC4_NS			SH2(0x00bc)
#define UART1DM_MD		SH2(0x00d0)
#define UART1DM_NS		SH2(0x00d4)
#define UART2DM_MD		SH2(0x00d8)
#define UART2DM_NS		SH2(0x00dc)
#define UART_NS			SH2(0x00e0)
/* All source select bits clear run UART1 from TCXO. */
#define  UART_NS_SRC_MASK	(GENMASK(26, 25) | GENMASK(2, 0))
#define CLK_HALT_STATEA		SH2(0x0108)
#define CLK_HALT_STATEB		SH2(0x010c)
#define PLL_ENA			SH2(0x0264)
#define USBH_MD			SH2(0x02bc)
#define USBH_NS			SH2(0x02c0)
#define  USBH_NS_CORE_FROM_SRC	BIT(15)
#define CLK_HALT_STATEC		SH2(0x02d4)
#define I2C_2_NS		SH2(0x02d8)
#define GLBL_CLK_STATE_2	SH2(0x037c)
#define GLBL_CLK_ENA_SC		SH2(0x03bc)
#define GLBL_CLK_ENA_2_SC	SH2(0x03c0)
#define  GLBL_CLK_ENA_2_UMDX_P	BIT(2)
#define UART2_NS		SH2(0x0464)
#define QUP_I2C_NS		SH2(0x04f0)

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
#define SH2_OWN_ROW1		0x041c
#define SH2_OWN_ROW2		0x0424
#define SH2_OWN_APPS3		0x0444

enum {
	P_TCXO,
	P_LPXO,
	P_PLL1,
	P_PLL3,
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

	regmap = qcom_cc_map(pdev, &gcc_msm7x30_desc);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	/* Gating UMDX_P is known to cause problems. */
	regmap_set_bits(regmap, GLBL_CLK_ENA_2_SC, GLBL_CLK_ENA_2_UMDX_P);

	gcc_msm7x30_drop_remote_clocks(&pdev->dev, regmap);

	if (gcc_msm7x30_clks[UART1_SRC])
		regmap_update_bits(regmap, UART_NS, UART_NS_SRC_MASK, 0);
	if (gcc_msm7x30_clks[USB_HS_CORE_CLK])
		regmap_update_bits(regmap, USBH_NS, USBH_NS_CORE_FROM_SRC,
				   USBH_NS_CORE_FROM_SRC);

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
