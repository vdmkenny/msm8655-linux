// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM vectored interrupt controller, as found on the Scorpion
 * based MSM7x30 and MSM8x55.
 *
 * Copyright (C) 2007 Google, Inc.
 * Copyright (c) 2009, 2011 The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/of_address.h>

#include <asm/exception.h>

#define VIC_INT_SELECT		0x00
#define VIC_INT_EN		0x10
#define VIC_INT_ENCLEAR		0x20
#define VIC_INT_ENSET		0x30
#define VIC_INT_TYPE		0x40
#define VIC_INT_POLARITY	0x50
#define VIC_INT_MASTEREN	0x68
#define VIC_CONFIG		0x6c
#define VIC_INT_CLEAR		0xb0
#define VIC_IRQ_VEC_RD		0xd0
#define VIC_IRQ_VEC_PEND_RD	0xd4

#define VIC_MASTEREN_IRQ	BIT(0)
#define VIC_MASTEREN_FIQ	BIT(1)

#define VIC_NUM_REGS		4
#define VIC_NUM_IRQS		(VIC_NUM_REGS * 32)
#define VIC_NO_PENDING		0xffffffff

struct msm_vic {
	void __iomem *base;
	struct irq_domain *domain;
	raw_spinlock_t lock;	/* type and polarity */
	u32 type[VIC_NUM_REGS];
	u32 polarity[VIC_NUM_REGS];
};

static struct msm_vic vic;

static void __iomem *msm_vic_reg(unsigned int offset, irq_hw_number_t hwirq)
{
	return vic.base + offset + (hwirq / 32) * 4;
}

static void msm_vic_write_all(unsigned int offset, u32 val)
{
	int i;

	for (i = 0; i < VIC_NUM_REGS; i++)
		writel(val, vic.base + offset + i * 4);
}

static void msm_vic_ack(struct irq_data *d)
{
	writel(BIT(d->hwirq % 32), msm_vic_reg(VIC_INT_CLEAR, d->hwirq));
}

static void msm_vic_mask(struct irq_data *d)
{
	writel(BIT(d->hwirq % 32), msm_vic_reg(VIC_INT_ENCLEAR, d->hwirq));
}

static void msm_vic_unmask(struct irq_data *d)
{
	writel(BIT(d->hwirq % 32), msm_vic_reg(VIC_INT_ENSET, d->hwirq));
}

static int msm_vic_set_type(struct irq_data *d, unsigned int flow_type)
{
	unsigned int index = d->hwirq / 32;
	u32 bit = BIT(d->hwirq % 32);

	guard(raw_spinlock)(&vic.lock);

	switch (flow_type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_EDGE_RISING:
		vic.type[index] |= bit;
		vic.polarity[index] &= ~bit;
		break;
	case IRQ_TYPE_EDGE_FALLING:
		vic.type[index] |= bit;
		vic.polarity[index] |= bit;
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		vic.type[index] &= ~bit;
		vic.polarity[index] &= ~bit;
		break;
	case IRQ_TYPE_LEVEL_LOW:
		vic.type[index] &= ~bit;
		vic.polarity[index] |= bit;
		break;
	default:
		return -EINVAL;
	}

	writel(vic.polarity[index], msm_vic_reg(VIC_INT_POLARITY, d->hwirq));
	writel(vic.type[index], msm_vic_reg(VIC_INT_TYPE, d->hwirq));

	if (flow_type & IRQ_TYPE_EDGE_BOTH)
		irq_set_handler_locked(d, handle_edge_irq);
	else
		irq_set_handler_locked(d, handle_level_irq);

	return 0;
}

static const struct irq_chip msm_vic_chip = {
	.name		= "msm-vic",
	.irq_ack	= msm_vic_ack,
	.irq_mask	= msm_vic_mask,
	.irq_unmask	= msm_vic_unmask,
	.irq_set_type	= msm_vic_set_type,
	.flags		= IRQCHIP_SKIP_SET_WAKE | IRQCHIP_MASK_ON_SUSPEND,
};

static void __exception_irq_entry msm_vic_handle_irq(struct pt_regs *regs)
{
	u32 hwirq;

	for (;;) {
		/* The pending register only updates after VEC_RD is read. */
		readl_relaxed(vic.base + VIC_IRQ_VEC_RD);
		hwirq = readl_relaxed(vic.base + VIC_IRQ_VEC_PEND_RD);
		if (hwirq == VIC_NO_PENDING)
			break;

		generic_handle_domain_irq(vic.domain, hwirq);
	}
}

static int msm_vic_map(struct irq_domain *domain, unsigned int virq,
		       irq_hw_number_t hwirq)
{
	irq_set_chip_and_handler(virq, &msm_vic_chip, handle_level_irq);
	irq_set_probe(virq);

	return 0;
}

static const struct irq_domain_ops msm_vic_domain_ops = {
	.map	= msm_vic_map,
	.xlate	= irq_domain_xlate_twocell,
};

static int __init msm_vic_of_init(struct device_node *node,
				  struct device_node *parent)
{
	raw_spin_lock_init(&vic.lock);

	vic.base = of_iomap(node, 0);
	if (!vic.base) {
		pr_err("%pOF: unable to map registers\n", node);
		return -ENOMEM;
	}

	msm_vic_write_all(VIC_INT_TYPE, 0);
	msm_vic_write_all(VIC_INT_POLARITY, 0);
	msm_vic_write_all(VIC_INT_SELECT, 0);
	msm_vic_write_all(VIC_INT_EN, 0);

	/* Dispatch from software; the hardware vector table stays unused. */
	writel(0, vic.base + VIC_CONFIG);

	vic.domain = irq_domain_create_linear(of_fwnode_handle(node),
					      VIC_NUM_IRQS,
					      &msm_vic_domain_ops, NULL);
	if (!vic.domain) {
		pr_err("%pOF: unable to create irq domain\n", node);
		iounmap(vic.base);
		return -ENOMEM;
	}

	set_handle_irq(msm_vic_handle_irq);

	writel(VIC_MASTEREN_IRQ | VIC_MASTEREN_FIQ, vic.base + VIC_INT_MASTEREN);

	return 0;
}
IRQCHIP_DECLARE(msm7630_vic, "qcom,msm7630-vic", msm_vic_of_init);
