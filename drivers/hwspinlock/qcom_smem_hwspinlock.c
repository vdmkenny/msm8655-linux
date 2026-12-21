// SPDX-License-Identifier: GPL-2.0-only
/*
 * Locks the modem and the applications processor of the Qualcomm MSM7x30
 * family keep inside their shared memory. Each lock is a Dekker lock: one
 * request byte per processor and a byte that says who gives way.
 */

#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include "hwspinlock_internal.h"

#define SMEM_INITIALIZED	0xc0
#define SMEM_TOC		0xd0
#define SMEM_TOC_ENTRY		0x10
#define SMEM_TOC_ALLOCATED	0x0
#define SMEM_TOC_OFFSET		0x4
#define SMEM_TOC_SIZE		0x8
#define SMEM_TOC_AUX_BASE	0xc

#define SMEM_SPINLOCK_ARRAY	7
#define SMEM_DAL_AREA		404

#define SMEM_SPINLOCK_COUNT	8
#define SMEM_SPINLOCK_SIZE	4

#define DAL_CHUNK_SIZE		0x0
#define DAL_CHUNK_NAME		0x4
#define DAL_CHUNK_NAME_LEN	12
#define DAL_CHUNK_LOCK		0x10
#define DAL_CHUNK_HEADER	0x20

#define DEK_SELF		0x0
#define DEK_OTHER		0x1
#define DEK_NEXT_YIELD		0x2

#define DEK_YIELD_SELF		0

static int qcom_smem_hwspinlock_trylock(struct hwspinlock *lock)
{
	void __iomem *dek = lock->priv;

	if (!dek)
		return 0;

	writeb(1, dek + DEK_SELF);
	/* The request has to be visible before the other side is read. */
	mb();

	if (readb(dek + DEK_OTHER)) {
		writeb(0, dek + DEK_SELF);
		return 0;
	}

	writeb(DEK_YIELD_SELF, dek + DEK_NEXT_YIELD);

	return 1;
}

static void qcom_smem_hwspinlock_unlock(struct hwspinlock *lock)
{
	void __iomem *dek = lock->priv;

	writeb(0, dek + DEK_SELF);
}

static const struct hwspinlock_ops qcom_smem_hwspinlock_ops = {
	.trylock	= qcom_smem_hwspinlock_trylock,
	.unlock		= qcom_smem_hwspinlock_unlock,
};

static int qcom_smem_hwspinlock_item(void __iomem *base, resource_size_t size,
				     unsigned int item, u32 *offset, u32 *len)
{
	void __iomem *entry = base + SMEM_TOC + item * SMEM_TOC_ENTRY;

	if (!readl(entry + SMEM_TOC_ALLOCATED) ||
	    readl(entry + SMEM_TOC_AUX_BASE))
		return -ENOENT;

	*offset = readl(entry + SMEM_TOC_OFFSET);
	*len = readl(entry + SMEM_TOC_SIZE);
	if (*offset > size || *len > size - *offset)
		return -EINVAL;

	return 0;
}

static void __iomem *qcom_smem_hwspinlock_dal(void __iomem *base, u32 offset,
					      u32 len, const char *name)
{
	u32 end = offset + len;
	char chunk[DAL_CHUNK_NAME_LEN + 1] = {};
	u32 size;

	offset = ALIGN(offset, SZ_4K);

	while (offset + DAL_CHUNK_HEADER <= end) {
		size = readl(base + offset + DAL_CHUNK_SIZE);
		if (size < DAL_CHUNK_HEADER)
			break;

		memcpy_fromio(chunk, base + offset + DAL_CHUNK_NAME,
			      DAL_CHUNK_NAME_LEN);
		if (!strcmp(chunk, name))
			return base + offset + DAL_CHUNK_LOCK;

		if (size > end - offset)
			break;
		offset += size;
	}

	return NULL;
}

static int qcom_smem_hwspinlock_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hwspinlock_device *bank;
	struct resource res;
	void __iomem *base;
	const char *name;
	u32 offset, len;
	int names;
	int ret;
	int i;

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "no memory-region\n");

	if (resource_size(&res) < SMEM_TOC + (SMEM_DAL_AREA + 1) * SMEM_TOC_ENTRY)
		return -EINVAL;

	base = devm_ioremap(dev, res.start, resource_size(&res));
	if (!base)
		return -ENOMEM;

	if (readl(base + SMEM_INITIALIZED) != 1)
		return dev_err_probe(dev, -ENODEV,
				     "shared memory is not initialized\n");

	ret = qcom_smem_hwspinlock_item(base, resource_size(&res),
					SMEM_SPINLOCK_ARRAY, &offset, &len);
	if (ret || len < SMEM_SPINLOCK_COUNT * SMEM_SPINLOCK_SIZE)
		return dev_err_probe(dev, -ENODEV, "no lock array\n");

	names = of_property_count_strings(dev->of_node, "qcom,dal-lock-names");
	if (names < 0)
		names = 0;

	bank = devm_kzalloc(dev,
			    struct_size(bank, lock, SMEM_SPINLOCK_COUNT + names),
			    GFP_KERNEL);
	if (!bank)
		return -ENOMEM;

	for (i = 0; i < SMEM_SPINLOCK_COUNT; i++)
		bank->lock[i].priv = base + offset + i * SMEM_SPINLOCK_SIZE;

	ret = qcom_smem_hwspinlock_item(base, resource_size(&res),
					SMEM_DAL_AREA, &offset, &len);
	if (ret)
		len = 0;

	for (i = 0; i < names; i++) {
		of_property_read_string_index(dev->of_node,
					      "qcom,dal-lock-names", i, &name);

		bank->lock[SMEM_SPINLOCK_COUNT + i].priv =
			qcom_smem_hwspinlock_dal(base, offset, len, name);
		if (!bank->lock[SMEM_SPINLOCK_COUNT + i].priv)
			dev_warn(dev, "the modem has no lock named %s\n", name);
	}

	return devm_hwspin_lock_register(dev, bank, &qcom_smem_hwspinlock_ops,
					 0, SMEM_SPINLOCK_COUNT + names);
}

static const struct of_device_id qcom_smem_hwspinlock_of_match[] = {
	{ .compatible = "qcom,msm7630-smem-mutex" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_smem_hwspinlock_of_match);

static struct platform_driver qcom_smem_hwspinlock_driver = {
	.probe = qcom_smem_hwspinlock_probe,
	.driver = {
		.name = "qcom_smem_hwspinlock",
		.of_match_table = qcom_smem_hwspinlock_of_match,
	},
};
module_platform_driver(qcom_smem_hwspinlock_driver);

MODULE_DESCRIPTION("Qualcomm MSM7x30 shared memory locks");
MODULE_LICENSE("GPL");
