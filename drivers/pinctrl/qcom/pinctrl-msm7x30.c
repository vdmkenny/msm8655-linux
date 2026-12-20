// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 / MSM8x55 pin controller and GPIO.
 *
 * Direction, level and interrupts go through the apps processor's shadow
 * registers. Function, pull and drive strength belong to the modem and
 * are requested over proc_comm.
 *
 * Copyright (C) 2007 Google, Inc.
 * Copyright (c) 2009-2012, The Linux Foundation. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/proc_comm.h>
#include <linux/spinlock.h>

struct msm_gpio_bank {
	u16 first;
	u16 ngpio;
	u8 region;
	u16 out;
	u16 oe;
	u16 in;
	u16 int_edge;
	u16 int_pos;
	u16 int_en;
	u16 int_clear;
	u16 int_status;
};

/* Registers of the second region start 0x400 into its page. */
#define BANK2(off)	(0x400 + (off))

static const struct msm_gpio_bank msm7x30_gpio_banks[] = {
	{   0, 16, 0, 0x000, 0x010, 0x034, 0x060, 0x070, 0x080, 0x090, 0x0a0 },
	{  16, 28, 1, BANK2(0x00), BANK2(0x08), BANK2(0x20), BANK2(0x50),
		      BANK2(0x58), BANK2(0x60), BANK2(0x68), BANK2(0x70) },
	{  44, 24, 0, 0x004, 0x014, 0x038, 0x064, 0x074, 0x084, 0x094, 0x0a4 },
	{  68, 27, 0, 0x008, 0x018, 0x03c, 0x068, 0x078, 0x088, 0x098, 0x0a8 },
	{  95, 12, 0, 0x00c, 0x01c, 0x040, 0x06c, 0x07c, 0x08c, 0x09c, 0x0ac },
	{ 107, 27, 0, 0x050, 0x054, 0x044, 0x0c0, 0x0bc, 0x0b8, 0x0b4, 0x0b0 },
	{ 134, 17, 0, 0x0c4, 0x0c8, 0x0cc, 0x0d0, 0x0d4, 0x0d8, 0x0dc, 0x0e0 },
	{ 151, 31, 0, 0x214, 0x218, 0x21c, 0x240, 0x228, 0x22c, 0x230, 0x234 },
};

#define MSM7X30_NUM_BANKS	ARRAY_SIZE(msm7x30_gpio_banks)
#define MSM7X30_NUM_GPIOS	182

#define TLMM_CFG_FUNC		GENMASK(3, 0)
#define TLMM_CFG_PIN		GENMASK(13, 4)
#define TLMM_CFG_OUTPUT		BIT(14)
#define TLMM_CFG_PULL		GENMASK(16, 15)
#define TLMM_CFG_DRIVE		GENMASK(20, 17)

#define TLMM_PULL_NONE		0
#define TLMM_PULL_DOWN		1
#define TLMM_PULL_KEEPER	2
#define TLMM_PULL_UP		3

#define TLMM_ENABLE		0

struct msm_pin_cfg {
	u8 func;
	u8 pull;
	u8 drive;
};

struct msm_gpio {
	struct gpio_chip gc;
	struct pinctrl_desc desc;
	const char **pin_names;
	struct mutex cfg_lock;	/* protects cfg */
	struct msm_pin_cfg cfg[MSM7X30_NUM_GPIOS];
	void __iomem *base[2];
	raw_spinlock_t lock;
	u32 int_enable[MSM7X30_NUM_BANKS];
	u32 both_edges[MSM7X30_NUM_BANKS];
};

static unsigned int msm_gpio_to_bank(unsigned int gpio, u32 *mask)
{
	unsigned int i;

	for (i = 0; i < MSM7X30_NUM_BANKS - 1; i++)
		if (gpio < msm7x30_gpio_banks[i + 1].first)
			break;

	*mask = BIT(gpio - msm7x30_gpio_banks[i].first);

	return i;
}

static u32 msm_gpio_read(struct msm_gpio *g, unsigned int bank, u16 reg)
{
	return readl(g->base[msm7x30_gpio_banks[bank].region] + reg);
}

static void msm_gpio_write(struct msm_gpio *g, unsigned int bank, u16 reg,
			   u32 val)
{
	writel(val, g->base[msm7x30_gpio_banks[bank].region] + reg);
}

static void msm_gpio_update(struct msm_gpio *g, unsigned int bank, u16 reg,
			    u32 mask, bool set)
{
	u32 val = msm_gpio_read(g, bank, reg);

	if (set)
		val |= mask;
	else
		val &= ~mask;

	msm_gpio_write(g, bank, reg, val);
}

static int msm_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct msm_gpio *g = gpiochip_get_data(gc);
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(offset, &mask);

	if (msm_gpio_read(g, bank, msm7x30_gpio_banks[bank].oe) & mask)
		return GPIO_LINE_DIRECTION_OUT;

	return GPIO_LINE_DIRECTION_IN;
}

static int msm_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct msm_gpio *g = gpiochip_get_data(gc);
	unsigned long flags;
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(offset, &mask);

	raw_spin_lock_irqsave(&g->lock, flags);
	msm_gpio_update(g, bank, msm7x30_gpio_banks[bank].oe, mask, false);
	raw_spin_unlock_irqrestore(&g->lock, flags);

	return 0;
}

static int msm_gpio_direction_output(struct gpio_chip *gc, unsigned int offset,
				     int value)
{
	struct msm_gpio *g = gpiochip_get_data(gc);
	unsigned long flags;
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(offset, &mask);

	raw_spin_lock_irqsave(&g->lock, flags);
	msm_gpio_update(g, bank, msm7x30_gpio_banks[bank].out, mask, value);
	msm_gpio_update(g, bank, msm7x30_gpio_banks[bank].oe, mask, true);
	raw_spin_unlock_irqrestore(&g->lock, flags);

	return 0;
}

static int msm_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct msm_gpio *g = gpiochip_get_data(gc);
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(offset, &mask);

	return !!(msm_gpio_read(g, bank, msm7x30_gpio_banks[bank].in) & mask);
}

static int msm_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct msm_gpio *g = gpiochip_get_data(gc);
	unsigned long flags;
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(offset, &mask);

	raw_spin_lock_irqsave(&g->lock, flags);
	msm_gpio_update(g, bank, msm7x30_gpio_banks[bank].out, mask, value);
	raw_spin_unlock_irqrestore(&g->lock, flags);

	return 0;
}

/*
 * The hardware detects one edge at a time. For both-edge interrupts, aim
 * the polarity at the opposite of the current level and retry until the
 * input holds still across the update.
 */
static void msm_gpio_update_both_edges(struct msm_gpio *g, unsigned int bank)
{
	const struct msm_gpio_bank *b = &msm7x30_gpio_banks[bank];
	u32 both = g->both_edges[bank];
	u32 val, val2, pol, status;
	int tries = 100;

	if (!both)
		return;

	do {
		val = msm_gpio_read(g, bank, b->in);
		pol = msm_gpio_read(g, bank, b->int_pos);
		pol = (pol & ~both) | (~val & both);
		msm_gpio_write(g, bank, b->int_pos, pol);
		status = msm_gpio_read(g, bank, b->int_status);
		val2 = msm_gpio_read(g, bank, b->in);
		if (!((val ^ val2) & both & ~status))
			return;
	} while (--tries);

	dev_err_ratelimited(g->gc.parent,
			    "bank %u both-edge detection did not settle\n", bank);
}

static void msm_gpio_clear_irq(struct msm_gpio *g, unsigned int bank, u32 mask)
{
	msm_gpio_write(g, bank, msm7x30_gpio_banks[bank].int_clear, mask);
	msm_gpio_update_both_edges(g, bank);
}

static bool msm_gpio_irq_is_level(struct msm_gpio *g, unsigned int bank,
				  u32 mask)
{
	return !(msm_gpio_read(g, bank, msm7x30_gpio_banks[bank].int_edge) &
		 mask);
}

static void msm_gpio_irq_ack(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct msm_gpio *g = gpiochip_get_data(gc);
	unsigned long flags;
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(irqd_to_hwirq(d), &mask);

	raw_spin_lock_irqsave(&g->lock, flags);
	msm_gpio_clear_irq(g, bank, mask);
	raw_spin_unlock_irqrestore(&g->lock, flags);
}

static void msm_gpio_irq_set_enabled(struct msm_gpio *g, unsigned int bank,
				     u32 mask, bool enable)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&g->lock, flags);

	/* Level interrupts are latched too. */
	if (msm_gpio_irq_is_level(g, bank, mask))
		msm_gpio_clear_irq(g, bank, mask);

	if (enable)
		g->int_enable[bank] |= mask;
	else
		g->int_enable[bank] &= ~mask;
	msm_gpio_write(g, bank, msm7x30_gpio_banks[bank].int_en,
		       g->int_enable[bank]);

	raw_spin_unlock_irqrestore(&g->lock, flags);
}

static void msm_gpio_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(irqd_to_hwirq(d), &mask);

	msm_gpio_irq_set_enabled(gpiochip_get_data(gc), bank, mask, false);
	gpiochip_disable_irq(gc, irqd_to_hwirq(d));
}

static void msm_gpio_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(irqd_to_hwirq(d), &mask);

	gpiochip_enable_irq(gc, irqd_to_hwirq(d));
	msm_gpio_irq_set_enabled(gpiochip_get_data(gc), bank, mask, true);
}

static int msm_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct msm_gpio *g = gpiochip_get_data(gc);
	const struct msm_gpio_bank *b;
	unsigned long flags;
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(irqd_to_hwirq(d), &mask);

	type &= IRQ_TYPE_SENSE_MASK;
	switch (type) {
	case IRQ_TYPE_EDGE_RISING:
	case IRQ_TYPE_EDGE_FALLING:
	case IRQ_TYPE_EDGE_BOTH:
	case IRQ_TYPE_LEVEL_HIGH:
	case IRQ_TYPE_LEVEL_LOW:
		break;
	default:
		return -EINVAL;
	}

	b = &msm7x30_gpio_banks[bank];

	raw_spin_lock_irqsave(&g->lock, flags);

	msm_gpio_update(g, bank, b->int_edge, mask, type & IRQ_TYPE_EDGE_BOTH);

	if (type == IRQ_TYPE_EDGE_BOTH) {
		g->both_edges[bank] |= mask;
		msm_gpio_update_both_edges(g, bank);
	} else {
		g->both_edges[bank] &= ~mask;
		msm_gpio_update(g, bank, b->int_pos, mask,
				type & (IRQ_TYPE_EDGE_RISING |
					IRQ_TYPE_LEVEL_HIGH));
	}

	raw_spin_unlock_irqrestore(&g->lock, flags);

	if (type & IRQ_TYPE_EDGE_BOTH)
		irq_set_handler_locked(d, handle_edge_irq);
	else
		irq_set_handler_locked(d, handle_level_irq);

	return 0;
}

static void msm_gpio_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct msm_gpio *g = gpiochip_get_data(gc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned int bank;
	int bit;

	chained_irq_enter(chip, desc);

	for (bank = 0; bank < MSM7X30_NUM_BANKS; bank++) {
		const struct msm_gpio_bank *b = &msm7x30_gpio_banks[bank];
		unsigned long pending;

		pending = msm_gpio_read(g, bank, b->int_status) &
			  g->int_enable[bank];

		for_each_set_bit(bit, &pending, b->ngpio)
			generic_handle_domain_irq(gc->irq.domain,
						  b->first + bit);
	}

	chained_irq_exit(chip, desc);
}

static const struct irq_chip msm_gpio_irq_chip = {
	.name		= "msm-gpio",
	.irq_ack	= msm_gpio_irq_ack,
	.irq_mask	= msm_gpio_irq_mask,
	.irq_unmask	= msm_gpio_irq_unmask,
	.irq_set_type	= msm_gpio_irq_set_type,
	.flags		= IRQCHIP_IMMUTABLE | IRQCHIP_SKIP_SET_WAKE |
			  IRQCHIP_MASK_ON_SUSPEND,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static const char * const msm7x30_functions[] = {
	"gpio", "func1", "func2", "func3", "func4", "func5", "func6", "func7",
	"func8", "func9", "func10", "func11", "func12", "func13", "func14",
	"func15",
};

/*
 * The modem takes the whole configuration of a pin in one word and cannot
 * report it back, so anything Linux has not set is sent as the default:
 * GPIO function, no pull, 2 mA.
 */
static int msm_pin_apply(struct msm_gpio *g, unsigned int pin,
			 const struct msm_pin_cfg *cfg)
{
	u32 mask;
	unsigned int bank = msm_gpio_to_bank(pin, &mask);
	u32 mode = TLMM_ENABLE;
	u32 val;

	val = FIELD_PREP(TLMM_CFG_PIN, pin) |
	      FIELD_PREP(TLMM_CFG_FUNC, cfg->func) |
	      FIELD_PREP(TLMM_CFG_PULL, cfg->pull) |
	      FIELD_PREP(TLMM_CFG_DRIVE, cfg->drive);
	if (msm_gpio_read(g, bank, msm7x30_gpio_banks[bank].oe) & mask)
		val |= TLMM_CFG_OUTPUT;

	return qcom_proc_comm(PCOM_RPC_GPIO_TLMM_CONFIG_EX, &val, &mode);
}

static int msm_get_groups_count(struct pinctrl_dev *pctldev)
{
	return MSM7X30_NUM_GPIOS;
}

static const char *msm_get_group_name(struct pinctrl_dev *pctldev,
				      unsigned int group)
{
	struct msm_gpio *g = pinctrl_dev_get_drvdata(pctldev);

	return g->pin_names[group];
}

static int msm_get_group_pins(struct pinctrl_dev *pctldev, unsigned int group,
			      const unsigned int **pins,
			      unsigned int *num_pins)
{
	struct msm_gpio *g = pinctrl_dev_get_drvdata(pctldev);

	*pins = &g->desc.pins[group].number;
	*num_pins = 1;

	return 0;
}

static const struct pinctrl_ops msm_pinctrl_ops = {
	.get_groups_count = msm_get_groups_count,
	.get_group_name = msm_get_group_name,
	.get_group_pins = msm_get_group_pins,
	.dt_node_to_map = pinconf_generic_dt_node_to_map_pin,
	.dt_free_map = pinconf_generic_dt_free_map,
};

static int msm_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(msm7x30_functions);
}

static const char *msm_get_function_name(struct pinctrl_dev *pctldev,
					 unsigned int function)
{
	return msm7x30_functions[function];
}

static int msm_get_function_groups(struct pinctrl_dev *pctldev,
				   unsigned int function,
				   const char * const **groups,
				   unsigned int *num_groups)
{
	struct msm_gpio *g = pinctrl_dev_get_drvdata(pctldev);

	*groups = g->pin_names;
	*num_groups = MSM7X30_NUM_GPIOS;

	return 0;
}

static int msm_set_mux(struct pinctrl_dev *pctldev, unsigned int function,
		       unsigned int group)
{
	struct msm_gpio *g = pinctrl_dev_get_drvdata(pctldev);
	struct msm_pin_cfg cfg;
	int ret;

	guard(mutex)(&g->cfg_lock);

	cfg = g->cfg[group];
	cfg.func = function;

	ret = msm_pin_apply(g, group, &cfg);
	if (ret)
		return ret;

	g->cfg[group] = cfg;

	return 0;
}

static const struct pinmux_ops msm_pinmux_ops = {
	.get_functions_count = msm_get_functions_count,
	.get_function_name = msm_get_function_name,
	.get_function_groups = msm_get_function_groups,
	.set_mux = msm_set_mux,
};

static int msm_pin_config_get(struct pinctrl_dev *pctldev, unsigned int pin,
			      unsigned long *config)
{
	struct msm_gpio *g = pinctrl_dev_get_drvdata(pctldev);
	enum pin_config_param param = pinconf_to_config_param(*config);
	struct msm_pin_cfg cfg;
	u32 arg = 1;

	scoped_guard(mutex, &g->cfg_lock)
		cfg = g->cfg[pin];

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		if (cfg.pull != TLMM_PULL_NONE)
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		if (cfg.pull != TLMM_PULL_DOWN)
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_BUS_HOLD:
		if (cfg.pull != TLMM_PULL_KEEPER)
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		if (cfg.pull != TLMM_PULL_UP)
			return -EINVAL;
		break;
	case PIN_CONFIG_DRIVE_STRENGTH:
		arg = (cfg.drive + 1) * 2;
		break;
	default:
		return -ENOTSUPP;
	}

	*config = pinconf_to_config_packed(param, arg);

	return 0;
}

static int msm_pin_config_set(struct pinctrl_dev *pctldev, unsigned int pin,
			      unsigned long *configs, unsigned int num_configs)
{
	struct msm_gpio *g = pinctrl_dev_get_drvdata(pctldev);
	struct msm_pin_cfg cfg;
	unsigned int i;
	u32 arg;
	int ret;

	guard(mutex)(&g->cfg_lock);

	cfg = g->cfg[pin];

	for (i = 0; i < num_configs; i++) {
		arg = pinconf_to_config_argument(configs[i]);

		switch (pinconf_to_config_param(configs[i])) {
		case PIN_CONFIG_BIAS_DISABLE:
			cfg.pull = TLMM_PULL_NONE;
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
			cfg.pull = TLMM_PULL_DOWN;
			break;
		case PIN_CONFIG_BIAS_BUS_HOLD:
			cfg.pull = TLMM_PULL_KEEPER;
			break;
		case PIN_CONFIG_BIAS_PULL_UP:
			cfg.pull = TLMM_PULL_UP;
			break;
		case PIN_CONFIG_DRIVE_STRENGTH:
			if (arg < 2 || arg > 16 || arg % 2)
				return -EINVAL;
			cfg.drive = arg / 2 - 1;
			break;
		default:
			return -ENOTSUPP;
		}
	}

	ret = msm_pin_apply(g, pin, &cfg);
	if (ret)
		return ret;

	g->cfg[pin] = cfg;

	return 0;
}

static const struct pinconf_ops msm_pinconf_ops = {
	.is_generic = true,
	.pin_config_get = msm_pin_config_get,
	.pin_config_set = msm_pin_config_set,
};

static int msm_pinctrl_register(struct device *dev, struct msm_gpio *g)
{
	struct pinctrl_pin_desc *pins;
	struct pinctrl_dev *pctl;
	unsigned int i;

	pins = devm_kcalloc(dev, MSM7X30_NUM_GPIOS, sizeof(*pins), GFP_KERNEL);
	g->pin_names = devm_kcalloc(dev, MSM7X30_NUM_GPIOS,
				    sizeof(*g->pin_names), GFP_KERNEL);
	if (!pins || !g->pin_names)
		return -ENOMEM;

	for (i = 0; i < MSM7X30_NUM_GPIOS; i++) {
		g->pin_names[i] = devm_kasprintf(dev, GFP_KERNEL, "gpio%u", i);
		if (!g->pin_names[i])
			return -ENOMEM;

		pins[i].number = i;
		pins[i].name = g->pin_names[i];
	}

	g->desc.name = dev_name(dev);
	g->desc.owner = THIS_MODULE;
	g->desc.pins = pins;
	g->desc.npins = MSM7X30_NUM_GPIOS;
	g->desc.pctlops = &msm_pinctrl_ops;
	g->desc.pmxops = &msm_pinmux_ops;
	g->desc.confops = &msm_pinconf_ops;

	pctl = devm_pinctrl_register(dev, &g->desc, g);

	return PTR_ERR_OR_ZERO(pctl);
}

static int msm_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_irq_chip *girq;
	struct msm_gpio *g;
	unsigned int i;
	int irq;
	int ret;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(g->base); i++) {
		g->base[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(g->base[i]))
			return PTR_ERR(g->base[i]);
	}

	raw_spin_lock_init(&g->lock);

	ret = devm_mutex_init(dev, &g->cfg_lock);
	if (ret)
		return ret;

	ret = msm_pinctrl_register(dev, g);
	if (ret)
		return ret;

	for (i = 0; i < MSM7X30_NUM_BANKS; i++)
		msm_gpio_write(g, i, msm7x30_gpio_banks[i].int_en, 0);

	g->gc.label = dev_name(dev);
	g->gc.parent = dev;
	g->gc.owner = THIS_MODULE;
	g->gc.base = -1;
	g->gc.ngpio = MSM7X30_NUM_GPIOS;
	g->gc.request = gpiochip_generic_request;
	g->gc.free = gpiochip_generic_free;
	g->gc.set_config = gpiochip_generic_config;
	g->gc.get_direction = msm_gpio_get_direction;
	g->gc.direction_input = msm_gpio_direction_input;
	g->gc.direction_output = msm_gpio_direction_output;
	g->gc.get = msm_gpio_get;
	g->gc.set = msm_gpio_set;

	girq = &g->gc.irq;
	gpio_irq_chip_set_chip(girq, &msm_gpio_irq_chip);
	girq->parent_handler = msm_gpio_irq_handler;
	girq->num_parents = 2;
	girq->parents = devm_kcalloc(dev, girq->num_parents,
				     sizeof(*girq->parents), GFP_KERNEL);
	if (!girq->parents)
		return -ENOMEM;

	for (i = 0; i < girq->num_parents; i++) {
		irq = platform_get_irq(pdev, i);
		if (irq < 0)
			return irq;
		girq->parents[i] = irq;
	}

	girq->default_type = IRQ_TYPE_NONE;
	girq->handler = handle_bad_irq;

	return devm_gpiochip_add_data(dev, &g->gc, g);
}

static const struct of_device_id msm_gpio_of_match[] = {
	{ .compatible = "qcom,msm7630-pinctrl" },
	{ }
};

static struct platform_driver msm_gpio_driver = {
	.probe = msm_gpio_probe,
	.driver = {
		.name = "msm7x30-pinctrl",
		.of_match_table = msm_gpio_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init msm_gpio_init(void)
{
	return platform_driver_register(&msm_gpio_driver);
}
postcore_initcall(msm_gpio_init);
