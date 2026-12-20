/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_QCOM_PROC_COMM_H
#define __LINUX_SOC_QCOM_PROC_COMM_H

#include <linux/errno.h>
#include <linux/types.h>

#define PCOM_RESET_CHIP				3
#define PCOM_POWER_DOWN				10
#define PCOM_CLKCTL_RPC_ENABLE			20
#define PCOM_CLKCTL_RPC_DISABLE			21
#define PCOM_CLKCTL_RPC_SET_RATE		24
#define PCOM_CLKCTL_RPC_MIN_RATE		25
#define PCOM_CLKCTL_RPC_RATE			27
#define PCOM_CLKCTL_RPC_ENABLED			29
#define PCOM_VREG_SWITCH			30
#define PCOM_VREG_SET_LEVEL			31
#define PCOM_RPC_GPIO_TLMM_CONFIG_EX		37
#define PCOM_VREG_PULLDOWN			44
#define PCOM_GET_MODEM_VERSION			45
#define PCOM_CLKCTL_RPC_RESET_ASSERT		110
#define PCOM_CLKCTL_RPC_RESET_DEASSERT		111

#if IS_ENABLED(CONFIG_QCOM_PROC_COMM)
int qcom_proc_comm(u32 cmd, u32 *data1, u32 *data2);
#else
static inline int qcom_proc_comm(u32 cmd, u32 *data1, u32 *data2)
{
	return -ENODEV;
}
#endif

#endif
