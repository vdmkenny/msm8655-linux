// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm proc_comm: synchronous two-word commands to the modem through
 * the start of the shared memory region.
 *
 * Copyright (C) 2007-2008 Google, Inc.
 * Copyright (c) 2009-2012, The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/soc/qcom/proc_comm.h>

#define APP_COMMAND		0x00
#define APP_STATUS		0x04
#define APP_DATA1		0x08
#define APP_DATA2		0x0c
#define MDM_STATUS		0x14
#define PCOM_REGION_SIZE	0x20

#define PCOM_CMD_IDLE		0
#define PCOM_CMD_DONE		1

#define PCOM_READY		1
#define PCOM_CMD_SUCCESS	3

#define PCOM_POLL_US		100
#define PCOM_TIMEOUT_US		(2 * USEC_PER_SEC)
#define PCOM_ATOMIC_POLL_US	5
#define PCOM_ATOMIC_TIMEOUT_US	(100 * USEC_PER_MSEC)

#define PCOM_RESTART_REASON	0x776655aa

struct qcom_proc_comm {
	void __iomem *base;
	struct regmap *ipc_regmap;
	u32 ipc_offset;
	u32 ipc_bit;
	struct mutex lock;	/* one command at a time */
};

static struct qcom_proc_comm *__pcom;

static int qcom_proc_comm_wait(struct qcom_proc_comm *pcom, u32 reg, u32 want,
			       bool atomic)
{
	u32 val;

	if (atomic)
		return readl_poll_timeout_atomic(pcom->base + reg, val,
						 val == want,
						 PCOM_ATOMIC_POLL_US,
						 PCOM_ATOMIC_TIMEOUT_US);

	return readl_poll_timeout(pcom->base + reg, val, val == want,
				  PCOM_POLL_US, PCOM_TIMEOUT_US);
}

static int qcom_proc_comm_run(struct qcom_proc_comm *pcom, u32 cmd, u32 *data1,
			      u32 *data2, bool atomic)
{
	int ret;

	ret = qcom_proc_comm_wait(pcom, MDM_STATUS, PCOM_READY, atomic);
	if (ret)
		return ret;

	writel(cmd, pcom->base + APP_COMMAND);
	writel(data1 ? *data1 : 0, pcom->base + APP_DATA1);
	writel(data2 ? *data2 : 0, pcom->base + APP_DATA2);

	regmap_write(pcom->ipc_regmap, pcom->ipc_offset, BIT(pcom->ipc_bit));

	ret = qcom_proc_comm_wait(pcom, APP_COMMAND, PCOM_CMD_DONE, atomic);
	if (ret)
		return ret;

	if (readl(pcom->base + APP_STATUS) == PCOM_CMD_SUCCESS) {
		if (data1)
			*data1 = readl(pcom->base + APP_DATA1);
		if (data2)
			*data2 = readl(pcom->base + APP_DATA2);
	} else {
		ret = -EIO;
	}

	writel(PCOM_CMD_IDLE, pcom->base + APP_COMMAND);

	return ret;
}

/**
 * qcom_proc_comm() - run a command on the modem
 * @cmd:	PCOM_* command
 * @data1:	first argument and result, may be NULL
 * @data2:	second argument and result, may be NULL
 *
 * Sleeps while the modem works.
 *
 * Return: 0 on success, -EPROBE_DEFER before the transport has probed,
 * -ETIMEDOUT if the modem does not answer, -EIO if it rejects the command.
 */
int qcom_proc_comm(u32 cmd, u32 *data1, u32 *data2)
{
	struct qcom_proc_comm *pcom = __pcom;
	int ret;

	if (!pcom)
		return -EPROBE_DEFER;

	mutex_lock(&pcom->lock);
	ret = qcom_proc_comm_run(pcom, cmd, data1, data2, false);
	mutex_unlock(&pcom->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(qcom_proc_comm);

/* The system is going down in atomic context, so the lock is left alone. */
static int qcom_proc_comm_restart(struct sys_off_data *data)
{
	u32 reason = PCOM_RESTART_REASON;

	qcom_proc_comm_run(data->cb_data, PCOM_RESET_CHIP, &reason, NULL, true);

	return NOTIFY_DONE;
}

static int qcom_proc_comm_power_off(struct sys_off_data *data)
{
	qcom_proc_comm_run(data->cb_data, PCOM_POWER_DOWN, NULL, NULL, true);

	return NOTIFY_DONE;
}

/* The modem's clock and regulator services share the node of the channel. */
static const char * const qcom_proc_comm_cells[] = {
	"qcom-proc-comm-clk",
	"qcom-proc-comm-regulator",
};

static void qcom_proc_comm_del_cell(void *data)
{
	platform_device_unregister(data);
}

static int qcom_proc_comm_add_cell(struct device *dev, const char *name)
{
	struct platform_device *cell;

	cell = platform_device_register_data(dev, name, PLATFORM_DEVID_NONE,
					     NULL, 0);
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	return devm_add_action_or_reset(dev, qcom_proc_comm_del_cell, cell);
}

static int qcom_proc_comm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct qcom_proc_comm *pcom;
	unsigned int ipc[2];
	struct resource res;
	u32 version = 0;
	unsigned int i;
	int ret;

	pcom = devm_kzalloc(dev, sizeof(*pcom), GFP_KERNEL);
	if (!pcom)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &pcom->lock);
	if (ret)
		return ret;

	ret = of_reserved_mem_region_to_resource(np, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "no memory-region\n");

	if (resource_size(&res) < PCOM_REGION_SIZE)
		return -EINVAL;

	pcom->base = devm_ioremap(dev, res.start, PCOM_REGION_SIZE);
	if (!pcom->base)
		return -ENOMEM;

	pcom->ipc_regmap = syscon_regmap_lookup_by_phandle_args(np, "qcom,ipc",
								ARRAY_SIZE(ipc),
								ipc);
	if (IS_ERR(pcom->ipc_regmap))
		return dev_err_probe(dev, PTR_ERR(pcom->ipc_regmap),
				     "failed to get qcom,ipc\n");

	pcom->ipc_offset = ipc[0];
	pcom->ipc_bit = ipc[1];

	ret = qcom_proc_comm_run(pcom, PCOM_GET_MODEM_VERSION, &version, NULL,
				 false);
	if (ret)
		dev_warn(dev, "modem does not answer: %d\n", ret);
	else
		dev_dbg(dev, "modem version %#x\n", version);

	ret = devm_register_restart_handler(dev, qcom_proc_comm_restart, pcom);
	if (ret)
		return ret;

	ret = devm_register_power_off_handler(dev, qcom_proc_comm_power_off,
					      pcom);
	if (ret)
		return ret;

	__pcom = pcom;

	for (i = 0; i < ARRAY_SIZE(qcom_proc_comm_cells); i++) {
		ret = qcom_proc_comm_add_cell(dev, qcom_proc_comm_cells[i]);
		if (ret) {
			__pcom = NULL;
			return ret;
		}
	}

	return 0;
}

static const struct of_device_id qcom_proc_comm_of_match[] = {
	{ .compatible = "qcom,msm7630-proc-comm" },
	{ }
};

static struct platform_driver qcom_proc_comm_driver = {
	.probe = qcom_proc_comm_probe,
	.driver = {
		.name = "qcom-proc-comm",
		.of_match_table = qcom_proc_comm_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init qcom_proc_comm_init(void)
{
	return platform_driver_register(&qcom_proc_comm_driver);
}
arch_initcall(qcom_proc_comm_init);
