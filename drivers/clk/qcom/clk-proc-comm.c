// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clocks and clock resets the modem controls on MSM7x30 / MSM8x55.
 *
 * Preparing a clock here is a vote: the modem keeps it running while any
 * processor wants it.
 *
 * Copyright (C) 2007 Google, Inc.
 * Copyright (c) 2007-2012, The Linux Foundation. All rights reserved.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>
#include <linux/soc/qcom/proc_comm.h>

#include <dt-bindings/clock/qcom,msm7630-proc-comm.h>

#define PCOM_NUM_CLKS	(PCOM_AHB_S_CLK + 1)

struct pcom_clk_data {
	unsigned int id;
	const char *name;
	bool min_rate;
};

struct pcom_clk {
	struct clk_hw hw;
	unsigned int id;
	bool min_rate;
};

struct pcom_cc {
	struct reset_controller_dev rcdev;
	struct clk_hw *hws[PCOM_NUM_CLKS];
};

#define to_pcom_clk(_hw) container_of(_hw, struct pcom_clk, hw)

/* The modem puts a negative value in the first word when it refuses. */
static int pcom_clk_call(u32 cmd, u32 id, u32 *arg)
{
	int ret;

	ret = qcom_proc_comm(cmd, &id, arg);
	if (ret)
		return ret;

	return (s32)id < 0 ? -EINVAL : 0;
}

/* The memory bus clocks cannot be gated; they only take rate requests. */
static bool pcom_clk_always_on(unsigned int id)
{
	return id == PCOM_EBI1_CLK || id == PCOM_EBI1_FIXED_CLK;
}

static int pcom_clk_prepare(struct clk_hw *hw)
{
	struct pcom_clk *clk = to_pcom_clk(hw);

	if (pcom_clk_always_on(clk->id))
		return 0;

	return pcom_clk_call(PCOM_CLKCTL_RPC_ENABLE, clk->id, NULL);
}

static void pcom_clk_unprepare(struct clk_hw *hw)
{
	struct pcom_clk *clk = to_pcom_clk(hw);

	if (pcom_clk_always_on(clk->id))
		return;

	pcom_clk_call(PCOM_CLKCTL_RPC_DISABLE, clk->id, NULL);
}

static unsigned long pcom_clk_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	u32 rate = to_pcom_clk(hw)->id;

	if (qcom_proc_comm(PCOM_CLKCTL_RPC_RATE, &rate, NULL))
		return 0;

	return rate;
}

/* The modem does its own rounding and does not say what it would pick. */
static int pcom_clk_determine_rate(struct clk_hw *hw,
				   struct clk_rate_request *req)
{
	return 0;
}

static int pcom_clk_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct pcom_clk *clk = to_pcom_clk(hw);
	u32 val = rate;

	return pcom_clk_call(clk->min_rate ? PCOM_CLKCTL_RPC_MIN_RATE :
					     PCOM_CLKCTL_RPC_SET_RATE,
			     clk->id, &val);
}

static const struct clk_ops pcom_clk_ops = {
	.prepare = pcom_clk_prepare,
	.unprepare = pcom_clk_unprepare,
	.recalc_rate = pcom_clk_recalc_rate,
	.determine_rate = pcom_clk_determine_rate,
	.set_rate = pcom_clk_set_rate,
};

static const struct pcom_clk_data msm7x30_pcom_clks[] = {
	{ PCOM_ADM_CLK, "pcom_adm_clk" },
	{ PCOM_ADSP_CLK, "pcom_adsp_clk" },
	{ PCOM_EBI1_CLK, "pcom_ebi1_clk", .min_rate = true },
	{ PCOM_ECODEC_CLK, "pcom_ecodec_clk" },
	{ PCOM_EMDH_CLK, "pcom_emdh_clk", .min_rate = true },
	{ PCOM_GP_CLK, "pcom_gp_clk" },
	{ PCOM_GRP_3D_CLK, "pcom_grp_3d_clk" },
	{ PCOM_I2C_CLK, "pcom_i2c_clk" },
	{ PCOM_IMEM_CLK, "pcom_imem_clk" },
	{ PCOM_MDC_CLK, "pcom_mdc_clk" },
	{ PCOM_MDP_CLK, "pcom_mdp_clk", .min_rate = true },
	{ PCOM_PMDH_CLK, "pcom_pmdh_clk", .min_rate = true },
	{ PCOM_SDAC_CLK, "pcom_sdac_clk" },
	{ PCOM_SDC1_CLK, "pcom_sdc1_clk" },
	{ PCOM_SDC1_P_CLK, "pcom_sdc1_p_clk" },
	{ PCOM_SDC2_CLK, "pcom_sdc2_clk" },
	{ PCOM_SDC2_P_CLK, "pcom_sdc2_p_clk" },
	{ PCOM_SDC3_CLK, "pcom_sdc3_clk" },
	{ PCOM_SDC3_P_CLK, "pcom_sdc3_p_clk" },
	{ PCOM_SDC4_CLK, "pcom_sdc4_clk" },
	{ PCOM_SDC4_P_CLK, "pcom_sdc4_p_clk" },
	{ PCOM_TSIF_REF_CLK, "pcom_tsif_ref_clk" },
	{ PCOM_TV_DAC_CLK, "pcom_tv_dac_clk" },
	{ PCOM_TV_ENC_CLK, "pcom_tv_enc_clk" },
	{ PCOM_UART1_CLK, "pcom_uart1_clk" },
	{ PCOM_UART2_CLK, "pcom_uart2_clk" },
	{ PCOM_UART3_CLK, "pcom_uart3_clk" },
	{ PCOM_UART1DM_CLK, "pcom_uart1dm_clk" },
	{ PCOM_UART2DM_CLK, "pcom_uart2dm_clk" },
	{ PCOM_USB_HS_CLK, "pcom_usb_hs_clk" },
	{ PCOM_USB_HS_P_CLK, "pcom_usb_hs_p_clk" },
	{ PCOM_VFE_MDC_CLK, "pcom_vfe_mdc_clk" },
	{ PCOM_VFE_CLK, "pcom_vfe_clk" },
	{ PCOM_MDP_LCDC_PCLK_CLK, "pcom_mdp_lcdc_pclk_clk" },
	{ PCOM_MDP_LCDC_PAD_PCLK_CLK, "pcom_mdp_lcdc_pad_pclk_clk" },
	{ PCOM_MDP_VSYNC_CLK, "pcom_mdp_vsync_clk" },
	{ PCOM_SPI_CLK, "pcom_spi_clk" },
	{ PCOM_USB_HS2_CLK, "pcom_usb_hs2_clk" },
	{ PCOM_USB_HS2_P_CLK, "pcom_usb_hs2_p_clk" },
	{ PCOM_USB_HS3_CLK, "pcom_usb_hs3_clk" },
	{ PCOM_USB_HS3_P_CLK, "pcom_usb_hs3_p_clk" },
	{ PCOM_GRP_3D_P_CLK, "pcom_grp_3d_p_clk" },
	{ PCOM_USB_PHY_CLK, "pcom_usb_phy_clk", .min_rate = true },
	{ PCOM_USB_HS_CORE_CLK, "pcom_usb_hs_core_clk" },
	{ PCOM_USB_HS2_CORE_CLK, "pcom_usb_hs2_core_clk" },
	{ PCOM_USB_HS3_CORE_CLK, "pcom_usb_hs3_core_clk" },
	{ PCOM_CAM_M_CLK, "pcom_cam_m_clk" },
	{ PCOM_CAMIF_PAD_P_CLK, "pcom_camif_pad_p_clk" },
	{ PCOM_GRP_2D_CLK, "pcom_grp_2d_clk" },
	{ PCOM_GRP_2D_P_CLK, "pcom_grp_2d_p_clk" },
	{ PCOM_JPEG_CLK, "pcom_jpeg_clk", .min_rate = true },
	{ PCOM_JPEG_P_CLK, "pcom_jpeg_p_clk" },
	{ PCOM_LPA_CODEC_CLK, "pcom_lpa_codec_clk" },
	{ PCOM_LPA_CORE_CLK, "pcom_lpa_core_clk" },
	{ PCOM_LPA_P_CLK, "pcom_lpa_p_clk" },
	{ PCOM_MFC_CLK, "pcom_mfc_clk" },
	{ PCOM_MFC_DIV2_CLK, "pcom_mfc_div2_clk" },
	{ PCOM_MFC_P_CLK, "pcom_mfc_p_clk" },
	{ PCOM_QUP_I2C_CLK, "pcom_qup_i2c_clk" },
	{ PCOM_ROTATOR_IMEM_CLK, "pcom_rotator_imem_clk" },
	{ PCOM_ROTATOR_P_CLK, "pcom_rotator_p_clk" },
	{ PCOM_VFE_CAMIF_CLK, "pcom_vfe_camif_clk" },
	{ PCOM_VFE_P_CLK, "pcom_vfe_p_clk" },
	{ PCOM_VPE_CLK, "pcom_vpe_clk" },
	{ PCOM_I2C_2_CLK, "pcom_i2c_2_clk" },
	{ PCOM_MI2S_CODEC_RX_S_CLK, "pcom_mi2s_codec_rx_s_clk" },
	{ PCOM_MI2S_CODEC_RX_M_CLK, "pcom_mi2s_codec_rx_m_clk" },
	{ PCOM_MI2S_CODEC_TX_S_CLK, "pcom_mi2s_codec_tx_s_clk" },
	{ PCOM_MI2S_CODEC_TX_M_CLK, "pcom_mi2s_codec_tx_m_clk" },
	{ PCOM_PMDH_P_CLK, "pcom_pmdh_p_clk" },
	{ PCOM_EMDH_P_CLK, "pcom_emdh_p_clk" },
	{ PCOM_SPI_P_CLK, "pcom_spi_p_clk" },
	{ PCOM_TSIF_P_CLK, "pcom_tsif_p_clk" },
	{ PCOM_MDP_P_CLK, "pcom_mdp_p_clk" },
	{ PCOM_SDAC_M_CLK, "pcom_sdac_m_clk" },
	{ PCOM_MI2S_S_CLK, "pcom_mi2s_s_clk" },
	{ PCOM_MI2S_M_CLK, "pcom_mi2s_m_clk" },
	{ PCOM_AXI_ROTATOR_CLK, "pcom_axi_rotator_clk" },
	{ PCOM_HDMI_CLK, "pcom_hdmi_clk" },
	{ PCOM_CSI0_CLK, "pcom_csi0_clk" },
	{ PCOM_CSI0_VFE_CLK, "pcom_csi0_vfe_clk" },
	{ PCOM_CSI0_P_CLK, "pcom_csi0_p_clk" },
	{ PCOM_CE_CLK, "pcom_ce_clk" },
	{ PCOM_CODEC_SSBI_CLK, "pcom_codec_ssbi_clk" },
	{ PCOM_EBI1_FIXED_CLK, "pcom_ebi1_fixed_clk", .min_rate = true },
};

static int pcom_reset_assert(struct reset_controller_dev *rcdev,
			     unsigned long id)
{
	return pcom_clk_call(PCOM_CLKCTL_RPC_RESET_ASSERT, id, NULL);
}

static int pcom_reset_deassert(struct reset_controller_dev *rcdev,
			       unsigned long id)
{
	return pcom_clk_call(PCOM_CLKCTL_RPC_RESET_DEASSERT, id, NULL);
}

static const struct reset_control_ops pcom_reset_ops = {
	.assert = pcom_reset_assert,
	.deassert = pcom_reset_deassert,
};

static struct clk_hw *pcom_clk_hw_get(struct of_phandle_args *clkspec,
				      void *data)
{
	struct pcom_cc *cc = data;
	unsigned int id = clkspec->args[0];

	if (id >= PCOM_NUM_CLKS || !cc->hws[id])
		return ERR_PTR(-ENOENT);

	return cc->hws[id];
}

static int pcom_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pcom_cc *cc;
	unsigned int i;
	u32 id = PCOM_ADM_CLK;
	int ret;

	/* Registering reads every rate, so stop here if nothing answers. */
	ret = qcom_proc_comm(PCOM_CLKCTL_RPC_ENABLED, &id, NULL);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		return dev_err_probe(dev, ret,
				     "modem clock control does not answer\n");

	cc = devm_kzalloc(dev, sizeof(*cc), GFP_KERNEL);
	if (!cc)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(msm7x30_pcom_clks); i++) {
		const struct pcom_clk_data *data = &msm7x30_pcom_clks[i];
		struct clk_init_data init = {
			.name = data->name,
			.ops = &pcom_clk_ops,
			.flags = CLK_GET_RATE_NOCACHE,
		};
		struct pcom_clk *clk;

		clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
		if (!clk)
			return -ENOMEM;

		clk->id = data->id;
		clk->min_rate = data->min_rate;
		clk->hw.init = &init;

		ret = devm_clk_hw_register(dev, &clk->hw);
		if (ret)
			return ret;

		cc->hws[data->id] = &clk->hw;
	}

	ret = devm_of_clk_add_hw_provider(dev, pcom_clk_hw_get, cc);
	if (ret)
		return ret;

	cc->rcdev.owner = THIS_MODULE;
	cc->rcdev.ops = &pcom_reset_ops;
	cc->rcdev.of_node = dev->parent->of_node;
	cc->rcdev.nr_resets = PCOM_NUM_CLKS;

	return devm_reset_controller_register(dev, &cc->rcdev);
}

static struct platform_driver pcom_clk_driver = {
	.probe = pcom_clk_probe,
	.driver = {
		.name = "qcom-proc-comm-clk",
	},
};

static int __init pcom_clk_init(void)
{
	return platform_driver_register(&pcom_clk_driver);
}
core_initcall(pcom_clk_init);

static void __exit pcom_clk_exit(void)
{
	platform_driver_unregister(&pcom_clk_driver);
}
module_exit(pcom_clk_exit);

MODULE_ALIAS("platform:qcom-proc-comm-clk");
MODULE_DESCRIPTION("Qualcomm MSM7x30 proc_comm clock driver");
MODULE_LICENSE("GPL");
