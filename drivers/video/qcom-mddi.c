// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MDDI host controller
 *
 * Brings up the link to an MDDI display client and gives the client's
 * driver a regmap of the client registers. The pixel stream comes from the
 * display controller and does not pass through this driver.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>

#define MDDI_CMD			0x00
#define  MDDI_CMD_HIBERNATE		0x0300
#define  MDDI_CMD_HIBERNATE_AUTO	0x0301
#define  MDDI_CMD_RESET			0x0400
#define  MDDI_CMD_DISP_IGNORE		0x0501
#define  MDDI_CMD_SEND_REV_ENCAP	0x0600
#define  MDDI_CMD_GET_CLIENT_CAP	0x0601
#define  MDDI_CMD_GET_CLIENT_STATUS	0x0602
#define  MDDI_CMD_SEND_RTD		0x0700
#define  MDDI_CMD_LINK_ACTIVE		0x0900
#define  MDDI_CMD_PERIODIC_REV_ENCAP	0x0a00
#define  MDDI_CMD_FORCE_NEW_REV_PTR	0x0c00
#define MDDI_VERSION			0x04
#define MDDI_PRI_PTR			0x08
#define MDDI_BPS			0x10
#define MDDI_SPM			0x14
#define MDDI_INT			0x18
#define MDDI_INTEN			0x1c
#define  MDDI_INT_REV_DATA_AVAIL	BIT(2)
#define  MDDI_INT_PRI_UNDERFLOW		BIT(4)
#define  MDDI_INT_SEC_UNDERFLOW		BIT(5)
#define  MDDI_INT_REV_OVERFLOW		BIT(6)
#define  MDDI_INT_CRC_ERROR		BIT(7)
#define  MDDI_INT_PRI_OVERWRITE		BIT(9)
#define  MDDI_INT_SEC_OVERWRITE		BIT(10)
#define  MDDI_INT_REV_OVERWRITE		BIT(11)
#define  MDDI_INT_DMA_FAILURE		BIT(12)
#define  MDDI_INT_PRI_LINK_LIST_DONE	BIT(15)
#define  MDDI_INT_NO_CMD_PKTS_PEND	BIT(17)
#define  MDDI_INT_RTD_FAILURE		BIT(18)
#define  MDDI_INT_ERRORS \
	(MDDI_INT_PRI_UNDERFLOW | MDDI_INT_SEC_UNDERFLOW | \
	 MDDI_INT_REV_OVERFLOW | MDDI_INT_CRC_ERROR | \
	 MDDI_INT_PRI_OVERWRITE | MDDI_INT_SEC_OVERWRITE | \
	 MDDI_INT_REV_OVERWRITE | MDDI_INT_DMA_FAILURE | \
	 MDDI_INT_RTD_FAILURE)
#define MDDI_REV_PTR			0x20
#define MDDI_REV_SIZE			0x24
#define MDDI_STAT			0x28
#define  MDDI_STAT_LINK_ACTIVE		BIT(0)
#define  MDDI_STAT_IN_HIBERNATION	BIT(4)
#define  MDDI_STAT_RTD_MEAS_FAIL	BIT(11)
#define MDDI_REV_RATE_DIV		0x2c
#define MDDI_REV_CRC_ERR		0x30
#define MDDI_TA1_LEN			0x34
#define MDDI_TA2_LEN			0x38
#define MDDI_TEST			0x40
#define MDDI_REV_PKT_CNT		0x44
#define MDDI_DRIVE_HI			0x48
#define MDDI_DRIVE_LO			0x4c
#define  MDDI_DRIVE_LO_DEFAULT		0x0032
/* Placeholder: the value used while the client answers is not documented. */
#define  MDDI_DRIVE_LO_CLIENT_CAP	0x0050
#define MDDI_DISP_WAKE			0x50
#define MDDI_REV_ENCAP_SZ		0x54
#define MDDI_PAD_CTL			0x68
#define MDDI_DRIVER_START_CNT		0x6c
#define MDDI_CORE_VER			0x8c
#define MDDI_FIFO_ALLOC			0x90
#define MDDI_SF_LEN_CTL			0x94
#define MDDI_PAD_IO_CTL			0xa0
#define MDDI_PAD_CAL			0xa4

#define MDDI_REV_BUF_SIZE		0x60
#define MDDI_REV_ENCAP_SIZE		0x20
#define MDDI_TIMEOUT			msecs_to_jiffies(1000)
#define MDDI_READ_RETRIES		20
#define MDDI_RTD_RETRIES		4

#define MDDI_LIST_LAST			BIT(0)
#define MDDI_LIST_READ			BIT(4)

#define MDDI_PKT_CLIENT_CAP		66
#define MDDI_PKT_CLIENT_STATUS		70
#define MDDI_PKT_REG_ACCESS		146

#define MDDI_REG_ACCESS_COUNT		GENMASK(13, 0)
#define MDDI_REG_ACCESS_DIR		GENMASK(15, 14)
#define  MDDI_REG_ACCESS_WRITE		0
#define  MDDI_REG_ACCESS_READ		2
#define  MDDI_REG_ACCESS_RESPONSE	3

struct mddi_pkt_hdr {
	__le16 length;
	__le16 type;
	__le16 client_id;
} __packed;

struct mddi_client_status {
	struct mddi_pkt_hdr hdr;
	__le16 rev_link_request;
	u8 crc_errors;
	u8 capability_change;
	__le16 busy_flags;
	__le16 crc;
} __packed;

struct mddi_reg_access {
	struct mddi_pkt_hdr hdr;
	__le16 rw_info;
	__le32 addr;
	__le16 crc;
} __packed;

struct mddi_reg_access_resp {
	struct mddi_reg_access pkt;
	__le32 data;
} __packed;

/* One entry of the list of packets that the host transmits. */
struct mddi_list_entry {
	__le16 flags;
	__le16 header_count;
	__le16 data_count;
	__le32 data;
	__le32 next;
	__le16 reserved;
	struct mddi_reg_access pkt;
	__le16 pad;
	__le32 payload;
} __packed;

struct mddi {
	struct device *dev;
	void __iomem *base;
	struct clk *core_clk;
	struct clk *iface_clk;
	u32 core_ver;
	bool type2;
	struct mutex lock;	/* one exchange with the client at a time */
	spinlock_t irq_lock;	/* protects the interrupt enable register */
	struct completion list_done;
	struct completion rev_done;
	struct mddi_list_entry *entry;
	dma_addr_t entry_dma;
	void *rev_buf;
	dma_addr_t rev_dma;
};

static void mddi_irq_enable(struct mddi *mddi, u32 mask)
{
	unsigned long flags;

	spin_lock_irqsave(&mddi->irq_lock, flags);
	writel(readl(mddi->base + MDDI_INTEN) | mask, mddi->base + MDDI_INTEN);
	spin_unlock_irqrestore(&mddi->irq_lock, flags);
}

static void mddi_irq_disable(struct mddi *mddi, u32 mask)
{
	unsigned long flags;

	spin_lock_irqsave(&mddi->irq_lock, flags);
	writel(readl(mddi->base + MDDI_INTEN) & ~mask, mddi->base + MDDI_INTEN);
	spin_unlock_irqrestore(&mddi->irq_lock, flags);
}

static irqreturn_t mddi_isr(int irq, void *data)
{
	struct mddi *mddi = data;
	u32 status;
	u32 errors;

	status = readl(mddi->base + MDDI_INT) & readl(mddi->base + MDDI_INTEN);
	if (!status)
		return IRQ_NONE;

	writel(status, mddi->base + MDDI_INT);

	if (status & MDDI_INT_PRI_LINK_LIST_DONE) {
		mddi_irq_disable(mddi, MDDI_INT_PRI_LINK_LIST_DONE);
		complete(&mddi->list_done);
	}

	if (status & MDDI_INT_REV_DATA_AVAIL) {
		mddi_irq_disable(mddi, MDDI_INT_REV_DATA_AVAIL);
		complete(&mddi->rev_done);
	}

	errors = status & MDDI_INT_ERRORS;
	if (errors)
		dev_err_ratelimited(mddi->dev, "link error %#x\n", errors);

	if (status & MDDI_INT_RTD_FAILURE)
		mddi_irq_disable(mddi, MDDI_INT_RTD_FAILURE);

	return IRQ_HANDLED;
}

static int mddi_wake(struct mddi *mddi)
{
	u32 stat = readl(mddi->base + MDDI_STAT);

	if (!(stat & MDDI_STAT_IN_HIBERNATION))
		return 0;

	writel(MDDI_CMD_LINK_ACTIVE, mddi->base + MDDI_CMD);

	return readl_poll_timeout(mddi->base + MDDI_STAT, stat,
				  stat & MDDI_STAT_LINK_ACTIVE, 100, 100000);
}

static int mddi_send_reg_access(struct mddi *mddi, u32 reg, bool read, u32 val)
{
	struct mddi_list_entry *entry = mddi->entry;
	u32 dir = read ? MDDI_REG_ACCESS_READ : MDDI_REG_ACCESS_WRITE;
	u16 data_len = read ? 0 : sizeof(entry->payload);

	memset(entry, 0, sizeof(*entry));
	entry->flags = cpu_to_le16(MDDI_LIST_LAST | (read ? MDDI_LIST_READ : 0));
	entry->header_count = cpu_to_le16(sizeof(entry->pkt));
	entry->data_count = cpu_to_le16(data_len);
	entry->data = cpu_to_le32(mddi->entry_dma +
				  offsetof(struct mddi_list_entry, payload));
	entry->payload = cpu_to_le32(val);

	entry->pkt.hdr.length = cpu_to_le16(sizeof(entry->pkt) + data_len);
	entry->pkt.hdr.type = cpu_to_le16(MDDI_PKT_REG_ACCESS);
	entry->pkt.rw_info = cpu_to_le16(FIELD_PREP(MDDI_REG_ACCESS_DIR, dir) |
					 FIELD_PREP(MDDI_REG_ACCESS_COUNT, 1));
	entry->pkt.addr = cpu_to_le32(reg);

	reinit_completion(&mddi->list_done);
	writel(MDDI_INT_PRI_LINK_LIST_DONE, mddi->base + MDDI_INT);
	mddi_irq_enable(mddi, MDDI_INT_PRI_LINK_LIST_DONE);
	writel(mddi->entry_dma, mddi->base + MDDI_PRI_PTR);

	if (!wait_for_completion_timeout(&mddi->list_done, MDDI_TIMEOUT)) {
		mddi_irq_disable(mddi, MDDI_INT_PRI_LINK_LIST_DONE);
		return -ETIMEDOUT;
	}

	return 0;
}

/* The host needs the round trip delay to sample what the client sends. */
static void mddi_measure_rtd(struct mddi *mddi)
{
	u32 val;
	int i;

	for (i = 0; i < MDDI_RTD_RETRIES; i++) {
		writel(MDDI_INT_NO_CMD_PKTS_PEND, mddi->base + MDDI_INT);
		writel(MDDI_CMD_SEND_RTD, mddi->base + MDDI_CMD);

		if (!readl_poll_timeout(mddi->base + MDDI_INT, val,
					val & MDDI_INT_NO_CMD_PKTS_PEND,
					100, 20000) &&
		    !(readl(mddi->base + MDDI_STAT) & MDDI_STAT_RTD_MEAS_FAIL))
			return;

		usleep_range(1000, 2000);
	}

	dev_dbg(mddi->dev, "round trip delay measurement failed\n");
}

/* The client answers in the turn that a reverse encapsulation gives it. */
static int mddi_reverse_encap(struct mddi *mddi, u32 cmd)
{
	int ret;

	ret = mddi_wake(mddi);
	if (ret)
		return ret;

	if (!mddi->type2)
		mddi_measure_rtd(mddi);

	memset(mddi->rev_buf, 0, MDDI_REV_BUF_SIZE);
	writel(mddi->rev_dma, mddi->base + MDDI_REV_PTR);
	writel(MDDI_CMD_FORCE_NEW_REV_PTR, mddi->base + MDDI_CMD);

	reinit_completion(&mddi->rev_done);
	writel(MDDI_INT_REV_DATA_AVAIL, mddi->base + MDDI_INT);
	mddi_irq_enable(mddi, MDDI_INT_REV_DATA_AVAIL);
	writel(cmd, mddi->base + MDDI_CMD);

	if (!wait_for_completion_timeout(&mddi->rev_done, MDDI_TIMEOUT)) {
		mddi_irq_disable(mddi, MDDI_INT_REV_DATA_AVAIL);
		return -ETIMEDOUT;
	}

	if (readl(mddi->base + MDDI_REV_CRC_ERR)) {
		writel(0, mddi->base + MDDI_REV_CRC_ERR);
		return -EIO;
	}

	return 0;
}

static const struct mddi_pkt_hdr *mddi_find_rev_pkt(struct mddi *mddi, u16 type)
{
	u32 count = readl(mddi->base + MDDI_REV_PKT_CNT);
	const struct mddi_pkt_hdr *hdr;
	size_t pos = 0;
	u16 len;

	writel(0, mddi->base + MDDI_REV_PKT_CNT);

	while (count-- && pos + sizeof(*hdr) <= MDDI_REV_BUF_SIZE) {
		hdr = mddi->rev_buf + pos;
		len = le16_to_cpu(hdr->length);

		if (len < sizeof(*hdr) - sizeof(hdr->length) ||
		    pos + sizeof(hdr->length) + len > MDDI_REV_BUF_SIZE)
			break;

		if (le16_to_cpu(hdr->type) == type)
			return hdr;

		pos += sizeof(hdr->length) + len;
	}

	return NULL;
}

static int mddi_reg_write(void *context, unsigned int reg, unsigned int val)
{
	struct mddi *mddi = context;
	int ret;

	mutex_lock(&mddi->lock);
	ret = mddi_send_reg_access(mddi, reg, false, val);
	mutex_unlock(&mddi->lock);

	return ret;
}

static int mddi_reg_read(void *context, unsigned int reg, unsigned int *val)
{
	struct mddi *mddi = context;
	const struct mddi_reg_access_resp *resp;
	const struct mddi_pkt_hdr *hdr;
	int ret;
	int i;

	mutex_lock(&mddi->lock);

	ret = mddi_send_reg_access(mddi, reg, true, 0);
	if (ret)
		goto out;

	/* The client may not have the answer ready for the first turn. */
	for (i = 0; i < MDDI_READ_RETRIES; i++) {
		ret = mddi_reverse_encap(mddi, MDDI_CMD_SEND_REV_ENCAP);
		if (ret == -ETIMEDOUT)
			break;
		if (ret)
			continue;

		hdr = mddi_find_rev_pkt(mddi, MDDI_PKT_REG_ACCESS);
		if (hdr && le16_to_cpu(hdr->length) + sizeof(hdr->length) >=
		    sizeof(*resp)) {
			resp = container_of(hdr, struct mddi_reg_access_resp,
					    pkt.hdr);
			if (FIELD_GET(MDDI_REG_ACCESS_DIR,
				      le16_to_cpu(resp->pkt.rw_info)) ==
			    MDDI_REG_ACCESS_RESPONSE) {
				*val = le32_to_cpu(resp->data);
				goto out;
			}
		}

		ret = -EIO;
	}

out:
	mutex_unlock(&mddi->lock);

	return ret;
}

static const struct regmap_config mddi_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_read = mddi_reg_read,
	.reg_write = mddi_reg_write,
	.disable_locking = true,
};

/* The capability packet names the client and what it can display. */
static void mddi_log_client_cap(struct mddi *mddi)
{
	bool fifo_quirk = mddi->core_ver == 0x28 || mddi->core_ver == 0x30;
	const struct mddi_pkt_hdr *hdr;
	int ret;

	mutex_lock(&mddi->lock);

	writel(MDDI_REV_BUF_SIZE, mddi->base + MDDI_REV_ENCAP_SZ);
	writel(MDDI_CMD_HIBERNATE, mddi->base + MDDI_CMD);
	writel(MDDI_DRIVE_LO_CLIENT_CAP, mddi->base + MDDI_DRIVE_LO);
	if (fifo_quirk)
		writel(2, mddi->base + MDDI_FIFO_ALLOC);

	ret = mddi_reverse_encap(mddi, MDDI_CMD_GET_CLIENT_CAP);
	hdr = ret ? NULL : mddi_find_rev_pkt(mddi, MDDI_PKT_CLIENT_CAP);
	if (hdr) {
		print_hex_dump_debug("mddi client capability: ",
				     DUMP_PREFIX_OFFSET, 16, 1, hdr,
				     sizeof(hdr->length) +
				     le16_to_cpu(hdr->length), false);
	} else {
		dev_warn(mddi->dev, "no client capability packet: %d\n", ret);
	}

	if (fifo_quirk)
		writel(0, mddi->base + MDDI_FIFO_ALLOC);
	writel(MDDI_DRIVE_LO_DEFAULT, mddi->base + MDDI_DRIVE_LO);
	writel(MDDI_REV_ENCAP_SIZE, mddi->base + MDDI_REV_ENCAP_SZ);
	writel(MDDI_CMD_HIBERNATE_AUTO, mddi->base + MDDI_CMD);

	mutex_unlock(&mddi->lock);
}

static int mddi_client_status_show(struct seq_file *s, void *unused)
{
	struct mddi *mddi = s->private;
	const struct mddi_client_status *status;
	const struct mddi_pkt_hdr *hdr;
	int ret;

	mutex_lock(&mddi->lock);

	ret = mddi_reverse_encap(mddi, MDDI_CMD_GET_CLIENT_STATUS);
	if (ret)
		goto out;

	hdr = mddi_find_rev_pkt(mddi, MDDI_PKT_CLIENT_STATUS);
	if (!hdr || le16_to_cpu(hdr->length) + sizeof(hdr->length) <
	    sizeof(*status)) {
		ret = -EIO;
		goto out;
	}

	status = container_of(hdr, struct mddi_client_status, hdr);
	seq_printf(s, "reverse link request: %u\n",
		   le16_to_cpu(status->rev_link_request));
	seq_printf(s, "crc errors: %u\n", status->crc_errors);
	seq_printf(s, "capability change: %#x\n", status->capability_change);
	seq_printf(s, "busy flags: %#x\n", le16_to_cpu(status->busy_flags));

out:
	mutex_unlock(&mddi->lock);

	return ret;
}
DEFINE_SHOW_ATTRIBUTE(mddi_client_status);

static void mddi_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void mddi_hw_init(struct mddi *mddi)
{
	writel(MDDI_CMD_RESET, mddi->base + MDDI_CMD);
	writel(0x0001, mddi->base + MDDI_VERSION);
	writel(0x3c00, mddi->base + MDDI_BPS);
	writel(0x0003, mddi->base + MDDI_SPM);
	writel(mddi->type2 ? 0x00c8 : 0x0005, mddi->base + MDDI_TA1_LEN);
	writel(0x001a, mddi->base + MDDI_TA2_LEN);
	writel(0x0096, mddi->base + MDDI_DRIVE_HI);
	writel(MDDI_DRIVE_LO_DEFAULT, mddi->base + MDDI_DRIVE_LO);
	writel(0x003c, mddi->base + MDDI_DISP_WAKE);
	writel(0x0004, mddi->base + MDDI_REV_RATE_DIV);
	if (mddi->type2)
		writel(1, mddi->base + MDDI_SF_LEN_CTL);
	writel(MDDI_REV_BUF_SIZE, mddi->base + MDDI_REV_SIZE);
	writel(MDDI_REV_ENCAP_SIZE, mddi->base + MDDI_REV_ENCAP_SZ);
	writel(MDDI_CMD_PERIODIC_REV_ENCAP, mddi->base + MDDI_CMD);

	if (!readl(mddi->base + MDDI_PAD_CTL)) {
		writel(0x00008000, mddi->base + MDDI_PAD_CTL);
		udelay(5);
	}
	writel(mddi->type2 ? 0x402a850f : 0x000a850f,
	       mddi->base + MDDI_PAD_CTL);
	writel(0x00320000, mddi->base + MDDI_PAD_IO_CTL);
	writel(mddi->type2 ? 0x40884020 : 0x00220020,
	       mddi->base + MDDI_PAD_CAL);

	mddi->core_ver = readl(mddi->base + MDDI_CORE_VER) & 0xffff;
	if (mddi->core_ver > 0x08 && mddi->core_ver < 0x19)
		writel(0x0002, mddi->base + MDDI_TEST);

	writel(0x00060006, mddi->base + MDDI_DRIVER_START_CNT);
	writel(MDDI_CMD_HIBERNATE_AUTO, mddi->base + MDDI_CMD);
	writel(MDDI_CMD_DISP_IGNORE, mddi->base + MDDI_CMD);

	writel(0, mddi->base + MDDI_INTEN);
	writel(~0, mddi->base + MDDI_INT);
}

static void mddi_power_down(void *data)
{
	struct mddi *mddi = data;

	writel(0, mddi->base + MDDI_INTEN);
	writel(MDDI_CMD_RESET, mddi->base + MDDI_CMD);
	writel(0, mddi->base + MDDI_PAD_CTL);
}

static int mddi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dentry *debugfs;
	struct regmap *regmap;
	struct mddi *mddi;
	struct clk *clk;
	u32 type = 1;
	int irq;
	int ret;

	mddi = devm_kzalloc(dev, sizeof(*mddi), GFP_KERNEL);
	if (!mddi)
		return -ENOMEM;

	mddi->dev = dev;
	spin_lock_init(&mddi->irq_lock);
	init_completion(&mddi->list_done);
	init_completion(&mddi->rev_done);

	ret = devm_mutex_init(dev, &mddi->lock);
	if (ret)
		return ret;

	mddi->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mddi->base))
		return PTR_ERR(mddi->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	mddi->entry = dmam_alloc_coherent(dev, sizeof(*mddi->entry),
					  &mddi->entry_dma, GFP_KERNEL);
	if (!mddi->entry)
		return -ENOMEM;

	mddi->rev_buf = dmam_alloc_coherent(dev, MDDI_REV_BUF_SIZE,
					    &mddi->rev_dma, GFP_KERNEL);
	if (!mddi->rev_buf)
		return -ENOMEM;

	mddi->iface_clk = devm_clk_get_enabled(dev, "iface");
	if (IS_ERR(mddi->iface_clk))
		return dev_err_probe(dev, PTR_ERR(mddi->iface_clk),
				     "no interface clock\n");

	clk = devm_clk_get_optional_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no bus clock\n");

	mddi->core_clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(mddi->core_clk))
		return dev_err_probe(dev, PTR_ERR(mddi->core_clk),
				     "no core clock\n");

	device_property_read_u32(dev, "qcom,mddi-type", &type);
	if (type != 1 && type != 2)
		return dev_err_probe(dev, -EINVAL, "unsupported MDDI type %u\n",
				     type);
	mddi->type2 = type == 2;

	mddi_hw_init(mddi);

	ret = devm_add_action_or_reset(dev, mddi_power_down, mddi);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, irq, mddi_isr, 0, dev_name(dev), mddi);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the interrupt\n");

	writel(MDDI_INT_ERRORS, mddi->base + MDDI_INTEN);
	writel(MDDI_CMD_LINK_ACTIVE, mddi->base + MDDI_CMD);

	dev_dbg(dev, "core version %#x\n", mddi->core_ver);
	mddi_log_client_cap(mddi);

	regmap = devm_regmap_init(dev, NULL, mddi, &mddi_regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("client_status", 0400, debugfs, mddi,
			    &mddi_client_status_fops);
	ret = devm_add_action_or_reset(dev, mddi_debugfs_remove, debugfs);
	if (ret)
		return ret;

	return devm_of_platform_populate(dev);
}

static const struct of_device_id mddi_of_match[] = {
	{ .compatible = "qcom,msm7630-mddi" },
	{ }
};
MODULE_DEVICE_TABLE(of, mddi_of_match);

static struct platform_driver mddi_driver = {
	.probe = mddi_probe,
	.driver = {
		.name = "qcom-mddi",
		.of_match_table = mddi_of_match,
	},
};
module_platform_driver(mddi_driver);

MODULE_DESCRIPTION("Qualcomm MDDI host controller driver");
MODULE_LICENSE("GPL");
