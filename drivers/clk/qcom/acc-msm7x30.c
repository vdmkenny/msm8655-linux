// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 CPU clock
 *
 * The CPU clock comes from one of two source and divider settings. A switch
 * programs the idle setting and then makes it the active one.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>

#define SCSS_CLK_CTL		0x04
#define  SCSS_CLK_CTL_DIV	GENMASK(3, 0)
#define  SCSS_CLK_CTL_SRC	GENMASK(6, 4)
#define SCSS_CLK_SEL		0x08
#define  SCSS_CLK_SEL_BANK	BIT(0)
#define  SCSS_CLK_SEL_CORE_MUX	GENMASK(2, 1)

enum {
	P_LPXO,
	P_PLL1,
	P_PLL2,
	P_PLL3,
};

static const u8 acc_parent_src[] = {
	[P_LPXO] = 0,
	[P_PLL1] = 2,
	[P_PLL2] = 3,
	[P_PLL3] = 5,
};

static const struct clk_parent_data acc_parents[] = {
	[P_LPXO] = { .fw_name = "lpxo" },
	[P_PLL1] = { .fw_name = "pll1" },
	[P_PLL2] = { .fw_name = "pll2" },
	[P_PLL3] = { .fw_name = "pll3" },
};

struct acc_freq {
	unsigned long rate;
	u8 parent;
	u8 div;
	unsigned long bus_rate;
};

/* The modem clamps a bus rate request to the fastest rate it has. */
#define ACC_BUS_RATE_MAX	U32_MAX

/*
 * The memory supply follows the bus clock rate, and the faster CPU rates
 * need more of it than the bus itself does.
 */
static const struct acc_freq acc_freqs[] = {
	{ 24576000, P_LPXO, 0, 30720000 },
	{ 61440000, P_PLL3, 11, 61440000 },
	{ 122880000, P_PLL3, 5, 61440000 },
	{ 245760000, P_PLL3, 2, 61440000 },
	{ 368640000, P_PLL3, 1, 122800000 },
	{ 768000000, P_PLL1, 0, 153600000 },
	{ 806400000, P_PLL2, 0, ACC_BUS_RATE_MAX },
	{ 1024000000, P_PLL2, 0, ACC_BUS_RATE_MAX },
	{ 1200000000, P_PLL2, 0, ACC_BUS_RATE_MAX },
	{ 1401600000, P_PLL2, 0, ACC_BUS_RATE_MAX },
};

struct acc_clk {
	struct clk_hw hw;
	void __iomem *base;
	struct clk *bus_clk;
	struct clk *backup_clk;
	struct notifier_block pll2_nb;
	unsigned long max_pll2_rate;
	unsigned long bus_rate;
	bool on_backup;
};

#define to_acc_clk(_hw) container_of(_hw, struct acc_clk, hw)

static u32 acc_read_setting(struct acc_clk *acc)
{
	u32 bank = !(readl(acc->base + SCSS_CLK_SEL) & SCSS_CLK_SEL_BANK);

	return readl(acc->base + SCSS_CLK_CTL) >> (8 * bank) & 0xff;
}

static void acc_write_setting(struct acc_clk *acc, u8 parent, u8 div)
{
	u32 bank = readl(acc->base + SCSS_CLK_SEL) & SCSS_CLK_SEL_BANK;
	u32 ctl;

	ctl = readl(acc->base + SCSS_CLK_CTL);
	ctl &= ~(0xff << (8 * bank));
	ctl |= (FIELD_PREP(SCSS_CLK_CTL_SRC, acc_parent_src[parent]) |
		FIELD_PREP(SCSS_CLK_CTL_DIV, div)) << (8 * bank);
	writel(ctl, acc->base + SCSS_CLK_CTL);

	writel(readl(acc->base + SCSS_CLK_SEL) ^ SCSS_CLK_SEL_BANK,
	       acc->base + SCSS_CLK_SEL);
	/* The switch has to take effect before the old source goes away. */
	mb();
}

static int acc_setting_to_parent(u32 setting)
{
	u32 src = FIELD_GET(SCSS_CLK_CTL_SRC, setting);
	int i;

	for (i = 0; i < ARRAY_SIZE(acc_parent_src); i++)
		if (acc_parent_src[i] == src)
			return i;

	return -EINVAL;
}

static const struct acc_freq *acc_find_freq(struct acc_clk *acc,
					    unsigned long rate)
{
	const struct acc_freq *f = &acc_freqs[0];
	int i;

	for (i = 1; i < ARRAY_SIZE(acc_freqs); i++) {
		if (acc_freqs[i].rate > rate)
			break;

		if (acc_freqs[i].parent == P_PLL2 &&
		    acc_freqs[i].rate > acc->max_pll2_rate)
			break;

		f = &acc_freqs[i];
	}

	return f;
}

static int acc_set_bus_rate(struct acc_clk *acc, unsigned long rate)
{
	int ret;

	ret = clk_set_rate(acc->bus_clk, rate);
	if (!ret)
		acc->bus_rate = rate;

	return ret;
}

static int acc_switch(struct acc_clk *acc, const struct acc_freq *f)
{
	int ret;

	if (f->bus_rate > acc->bus_rate) {
		ret = acc_set_bus_rate(acc, f->bus_rate);
		if (ret)
			return ret;
	}

	acc_write_setting(acc, f->parent, f->div);

	if (f->bus_rate < acc->bus_rate)
		acc_set_bus_rate(acc, f->bus_rate);

	return 0;
}

static u8 acc_get_parent(struct clk_hw *hw)
{
	int parent = acc_setting_to_parent(acc_read_setting(to_acc_clk(hw)));

	return parent < 0 ? P_LPXO : parent;
}

static unsigned long acc_recalc_rate(struct clk_hw *hw,
				     unsigned long parent_rate)
{
	u32 setting = acc_read_setting(to_acc_clk(hw));

	return parent_rate / (FIELD_GET(SCSS_CLK_CTL_DIV, setting) + 1);
}

static int acc_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	const struct acc_freq *f = acc_find_freq(to_acc_clk(hw), req->rate);
	struct clk_hw *parent = clk_hw_get_parent_by_index(hw, f->parent);

	if (!parent)
		return -EINVAL;

	req->best_parent_hw = parent;
	if (f->parent == P_PLL2)
		req->best_parent_rate = f->rate;
	else
		req->best_parent_rate = clk_hw_get_rate(parent);
	req->rate = f->rate;

	return 0;
}

static int acc_set_rate(struct clk_hw *hw, unsigned long rate,
			unsigned long parent_rate)
{
	struct acc_clk *acc = to_acc_clk(hw);

	return acc_switch(acc, acc_find_freq(acc, rate));
}

static int acc_set_rate_and_parent(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate, u8 index)
{
	return acc_set_rate(hw, rate, parent_rate);
}

static int acc_set_parent(struct clk_hw *hw, u8 index)
{
	struct acc_clk *acc = to_acc_clk(hw);
	u32 setting = acc_read_setting(acc);

	acc_write_setting(acc, index, FIELD_GET(SCSS_CLK_CTL_DIV, setting));

	return 0;
}

static const struct clk_ops acc_clk_ops = {
	.get_parent = acc_get_parent,
	.set_parent = acc_set_parent,
	.recalc_rate = acc_recalc_rate,
	.determine_rate = acc_determine_rate,
	.set_rate = acc_set_rate,
	.set_rate_and_parent = acc_set_rate_and_parent,
};

/* The CPU runs from another PLL while PLL2 changes its rate. */
static int acc_pll2_notify(struct notifier_block *nb, unsigned long event,
			   void *data)
{
	struct acc_clk *acc = container_of(nb, struct acc_clk, pll2_nb);
	int ret;

	switch (event) {
	case PRE_RATE_CHANGE:
		if (acc_setting_to_parent(acc_read_setting(acc)) != P_PLL2)
			break;

		ret = clk_prepare_enable(acc->backup_clk);
		if (ret)
			return notifier_from_errno(ret);

		acc_write_setting(acc, P_PLL1, 0);
		acc->on_backup = true;
		break;
	case POST_RATE_CHANGE:
	case ABORT_RATE_CHANGE:
		if (!acc->on_backup)
			break;

		acc_write_setting(acc, P_PLL2, 0);
		clk_disable_unprepare(acc->backup_clk);
		acc->on_backup = false;
		break;
	}

	return NOTIFY_OK;
}

/*
 * The boot loader may leave the CPU on a path around the dividers, or on a
 * setting that is not in the table.
 */
static void acc_init_setting(struct acc_clk *acc)
{
	u32 sel = readl(acc->base + SCSS_CLK_SEL);
	u32 setting = acc_read_setting(acc);
	int parent = acc_setting_to_parent(setting);
	int i;

	if (!FIELD_GET(SCSS_CLK_SEL_CORE_MUX, sel) && parent >= 0) {
		for (i = 0; i < ARRAY_SIZE(acc_freqs); i++)
			if (acc_freqs[i].parent == parent &&
			    acc_freqs[i].div ==
			    FIELD_GET(SCSS_CLK_CTL_DIV, setting))
				return;
	}

	acc_write_setting(acc, acc_freqs[0].parent, acc_freqs[0].div);

	sel = readl(acc->base + SCSS_CLK_SEL);
	writel(sel & ~SCSS_CLK_SEL_CORE_MUX, acc->base + SCSS_CLK_SEL);
	/* The CPU has to be on the dividers before its rate is read. */
	mb();
}

static int acc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name = "acpu_clk",
		.ops = &acc_clk_ops,
		.parent_data = acc_parents,
		.num_parents = ARRAY_SIZE(acc_parents),
		.flags = CLK_IS_CRITICAL | CLK_SET_RATE_PARENT,
	};
	const struct acc_freq *f;
	struct acc_clk *acc;
	struct clk *pll2;
	int ret;

	acc = devm_kzalloc(dev, sizeof(*acc), GFP_KERNEL);
	if (!acc)
		return -ENOMEM;

	acc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(acc->base))
		return PTR_ERR(acc->base);

	acc->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(acc->bus_clk))
		return dev_err_probe(dev, PTR_ERR(acc->bus_clk),
				     "no bus clock\n");

	acc->backup_clk = devm_clk_get(dev, "pll1");
	if (IS_ERR(acc->backup_clk))
		return dev_err_probe(dev, PTR_ERR(acc->backup_clk),
				     "no pll1\n");

	pll2 = devm_clk_get(dev, "pll2");
	if (IS_ERR(pll2))
		return dev_err_probe(dev, PTR_ERR(pll2), "no pll2\n");

	/* The boot loader programs PLL2 to the highest rate the SoC is rated for. */
	acc->max_pll2_rate = clk_get_rate(pll2);

	acc_init_setting(acc);

	acc->hw.init = &init;
	ret = devm_clk_hw_register(dev, &acc->hw);
	if (ret)
		return ret;

	f = acc_find_freq(acc, clk_hw_get_rate(&acc->hw));
	ret = acc_set_bus_rate(acc, f->bus_rate);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the bus rate\n");

	acc->pll2_nb.notifier_call = acc_pll2_notify;
	ret = devm_clk_notifier_register(dev, pll2, &acc->pll2_nb);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &acc->hw);
}

static const struct of_device_id acc_of_match[] = {
	{ .compatible = "qcom,msm7630-acc" },
	{ }
};
MODULE_DEVICE_TABLE(of, acc_of_match);

static struct platform_driver acc_driver = {
	.probe = acc_probe,
	.driver = {
		.name = "acc-msm7x30",
		.of_match_table = acc_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(acc_driver);

MODULE_DESCRIPTION("Qualcomm MSM7x30 CPU clock driver");
MODULE_LICENSE("GPL");
