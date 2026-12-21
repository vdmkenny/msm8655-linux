// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 I2C controller
 *
 * One controller drives a primary and an auxiliary bus, selected by a
 * register bit. The modem can use the controller as well.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/hwspinlock.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/spinlock.h>

#define I2C_WRITE_DATA			0x00
#define  I2C_WRITE_DATA_ADDR_BYTE	BIT(8)
#define  I2C_WRITE_DATA_LAST_BYTE	BIT(9)
#define I2C_CLK_CTL			0x04
#define  I2C_CLK_CTL_FS_DIV		GENMASK(7, 0)
#define  I2C_CLK_CTL_HS_DIV		GENMASK(10, 8)
#define I2C_STATUS			0x08
#define  I2C_STATUS_WR_BUFFER_FULL	BIT(0)
#define  I2C_STATUS_RD_BUFFER_FULL	BIT(1)
#define  I2C_STATUS_BUS_ERROR		BIT(2)
#define  I2C_STATUS_PACKET_NACKED	BIT(3)
#define  I2C_STATUS_ARB_LOST		BIT(4)
#define  I2C_STATUS_INVALID_WRITE	BIT(5)
#define  I2C_STATUS_FAILED		GENMASK(7, 6)
#define  I2C_STATUS_ERRORS		GENMASK(7, 2)
#define  I2C_STATUS_BUS_ACTIVE		BIT(8)
#define  I2C_STATUS_BUS_MASTER		BIT(9)
#define  I2C_STATUS_RX_DATA_STATE	GENMASK(12, 11)
#define  I2C_STATUS_LOW_CLK_STATE	GENMASK(14, 13)
#define I2C_READ_DATA			0x0c
#define I2C_INTERFACE_SELECT		0x10

#define MSM_I2C_HS_DIV			3
#define MSM_I2C_NUM_BUSES		2
#define MSM_I2C_POLL_TIMEOUT_US		250000
#define MSM_I2C_RX_STATE_TIMEOUT_US	2000
#define MSM_I2C_MODEM_LOCK_MS		1000

struct msm_i2c;

struct msm_i2c_bus {
	struct i2c_adapter adap;
	struct msm_i2c *i2c;
	u32 index;
};

struct msm_i2c {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	int irq;
	u32 setup_delay_us;
	struct msm_i2c_bus bus[MSM_I2C_NUM_BUSES];
	struct mutex bus_lock;	/* one transfer at a time on either bus */
	struct hwspinlock *hwlock;
	spinlock_t lock;	/* protects the state of the message in flight */
	struct completion done;
	struct i2c_msg *msg;
	unsigned int pos;
	bool last_msg;
	bool stop_sent;
	int err;
};

/*
 * A byte written while the controller holds the clock low without stretching
 * it gets less than the data setup time a target needs.
 */
static void msm_i2c_write_data(struct msm_i2c *i2c, u32 data)
{
	u32 status = readl(i2c->base + I2C_STATUS);

	if (FIELD_GET(I2C_STATUS_LOW_CLK_STATE, status) == 3)
		udelay(i2c->setup_delay_us);

	writel(data, i2c->base + I2C_WRITE_DATA);
}

static int msm_i2c_status_to_errno(u32 status)
{
	if (status & I2C_STATUS_ARB_LOST)
		return -EAGAIN;
	if (status & I2C_STATUS_PACKET_NACKED)
		return -ENXIO;

	return -EIO;
}

/* Later interrupts find no message and leave the result alone. */
static void msm_i2c_finish(struct msm_i2c *i2c, int err)
{
	i2c->err = err;
	i2c->msg = NULL;
	complete(&i2c->done);
}

static void msm_i2c_read_isr(struct msm_i2c *i2c, u32 status)
{
	struct i2c_msg *msg = i2c->msg;

	if (!(status & I2C_STATUS_RD_BUFFER_FULL)) {
		if (msg->len == 1 && !i2c->stop_sent &&
		    FIELD_GET(I2C_STATUS_RX_DATA_STATE, status) == 3) {
			writel(I2C_WRITE_DATA_LAST_BYTE,
			       i2c->base + I2C_WRITE_DATA);
			i2c->stop_sent = true;
		}
		return;
	}

	if (i2c->pos == msg->len) {
		msm_i2c_finish(i2c, -EIO);
		return;
	}

	/* The stop has to be requested before the second to last byte is taken. */
	if (msg->len - i2c->pos == 2)
		writel(I2C_WRITE_DATA_LAST_BYTE, i2c->base + I2C_WRITE_DATA);

	msg->buf[i2c->pos++] = readl(i2c->base + I2C_READ_DATA);
	if (i2c->pos == msg->len)
		msm_i2c_finish(i2c, 0);
}

static void msm_i2c_write_isr(struct msm_i2c *i2c, u32 status)
{
	struct i2c_msg *msg = i2c->msg;
	u32 data;

	if (status & I2C_STATUS_WR_BUFFER_FULL) {
		msm_i2c_finish(i2c, -EIO);
		return;
	}

	if (i2c->pos == msg->len) {
		msm_i2c_finish(i2c, 0);
		return;
	}

	data = msg->buf[i2c->pos++];
	if (i2c->pos == msg->len && i2c->last_msg)
		data |= I2C_WRITE_DATA_LAST_BYTE;

	msm_i2c_write_data(i2c, data);
}

static irqreturn_t msm_i2c_isr(int irq, void *data)
{
	struct msm_i2c *i2c = data;
	u32 status;

	spin_lock(&i2c->lock);

	status = readl(i2c->base + I2C_STATUS);

	if (!i2c->msg) {
		spin_unlock(&i2c->lock);
		return IRQ_NONE;
	}

	if (status & I2C_STATUS_ERRORS)
		msm_i2c_finish(i2c, msm_i2c_status_to_errno(status));
	else if (i2c->msg->flags & I2C_M_RD)
		msm_i2c_read_isr(i2c, status);
	else
		msm_i2c_write_isr(i2c, status);

	spin_unlock(&i2c->lock);

	return IRQ_HANDLED;
}

static int msm_i2c_wait_clear(struct msm_i2c_bus *bus, u32 mask)
{
	struct msm_i2c *i2c = bus->i2c;
	u32 status;
	int ret;

	ret = readl_poll_timeout(i2c->base + I2C_STATUS, status,
				 !(status & mask), 100,
				 MSM_I2C_POLL_TIMEOUT_US);
	if (!ret)
		return 0;

	i2c_recover_bus(&bus->adap);

	status = readl(i2c->base + I2C_STATUS);

	return status & mask ? -EBUSY : 0;
}

static void msm_i2c_start_msg(struct msm_i2c *i2c, struct i2c_msg *msg,
			      bool only_msg, bool last_msg)
{
	u32 data = I2C_WRITE_DATA_ADDR_BYTE | i2c_8bit_addr_from_msg(msg);
	unsigned long flags;
	u32 status;
	int ret;

	if (only_msg && !msg->len)
		data |= I2C_WRITE_DATA_LAST_BYTE;

	spin_lock_irqsave(&i2c->lock, flags);

	i2c->msg = msg;
	i2c->pos = 0;
	i2c->last_msg = last_msg;
	i2c->stop_sent = false;
	i2c->err = 0;
	reinit_completion(&i2c->done);

	msm_i2c_write_data(i2c, data);

	spin_unlock_irqrestore(&i2c->lock, flags);

	if (!(msg->flags & I2C_M_RD) || msg->len != 1)
		return;

	/*
	 * A one byte read needs its stop as soon as the data phase starts, or
	 * the controller clocks in a second byte. A slow target may not get
	 * there in time; the interrupt handler then sends the stop.
	 */
	ret = readl_poll_timeout_atomic(i2c->base + I2C_STATUS, status,
					FIELD_GET(I2C_STATUS_RX_DATA_STATE,
						  status) == 3,
					1, MSM_I2C_RX_STATE_TIMEOUT_US);
	if (ret)
		return;

	spin_lock_irqsave(&i2c->lock, flags);
	if (i2c->msg == msg && !i2c->stop_sent) {
		writel(I2C_WRITE_DATA_LAST_BYTE, i2c->base + I2C_WRITE_DATA);
		i2c->stop_sent = true;
	}
	spin_unlock_irqrestore(&i2c->lock, flags);
}

/* The modem drives the same controller and holds the lock for a transfer. */
static int msm_i2c_lock_modem(struct msm_i2c *i2c)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(MSM_I2C_MODEM_LOCK_MS);

	if (!i2c->hwlock)
		return 0;

	while (hwspin_trylock_raw(i2c->hwlock)) {
		if (time_after(jiffies, timeout))
			return -EBUSY;

		usleep_range(100, 200);
	}

	return 0;
}

static int msm_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct msm_i2c_bus *bus = i2c_get_adapdata(adap);
	struct msm_i2c *i2c = bus->i2c;
	bool wait_idle = true;
	unsigned long flags;
	int ret;
	int i;

	ret = clk_prepare_enable(i2c->clk);
	if (ret)
		return ret;

	mutex_lock(&i2c->bus_lock);

	ret = msm_i2c_lock_modem(i2c);
	if (ret)
		goto unlock;

	writel(bus->index, i2c->base + I2C_INTERFACE_SELECT);
	enable_irq(i2c->irq);

	for (i = 0; i < num; i++) {
		if (wait_idle) {
			ret = msm_i2c_wait_clear(bus, I2C_STATUS_BUS_ACTIVE);
			if (ret)
				break;
		}

		ret = msm_i2c_wait_clear(bus, I2C_STATUS_WR_BUFFER_FULL);
		if (ret)
			break;

		msm_i2c_start_msg(i2c, &msgs[i], num == 1, i == num - 1);

		if (!wait_for_completion_timeout(&i2c->done, adap->timeout)) {
			spin_lock_irqsave(&i2c->lock, flags);
			i2c->msg = NULL;
			spin_unlock_irqrestore(&i2c->lock, flags);

			writel(I2C_WRITE_DATA_LAST_BYTE,
			       i2c->base + I2C_WRITE_DATA);
			usleep_range(100, 200);
			readl(i2c->base + I2C_READ_DATA);
			readl(i2c->base + I2C_STATUS);
			ret = -ETIMEDOUT;
			break;
		}

		ret = i2c->err;
		if (ret)
			break;

		wait_idle = msgs[i].flags & I2C_M_RD;
	}

	spin_lock_irqsave(&i2c->lock, flags);
	i2c->msg = NULL;
	spin_unlock_irqrestore(&i2c->lock, flags);

	disable_irq(i2c->irq);
	if (i2c->hwlock)
		hwspin_unlock_raw(i2c->hwlock);
unlock:
	mutex_unlock(&i2c->bus_lock);
	clk_disable_unprepare(i2c->clk);

	return ret ?: num;
}

static u32 msm_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_adapter_quirks msm_i2c_quirks = {
	.flags = I2C_AQ_NO_ZERO_LEN_READ,
};

static const struct i2c_algorithm msm_i2c_algo = {
	.xfer = msm_i2c_xfer,
	.functionality = msm_i2c_func,
};

static void msm_i2c_prepare_recovery(struct i2c_adapter *adap)
{
	struct msm_i2c_bus *bus = i2c_get_adapdata(adap);
	struct msm_i2c *i2c = bus->i2c;
	u32 status;

	disable_irq(i2c->irq);

	status = readl(i2c->base + I2C_STATUS);

	if (status & I2C_STATUS_RD_BUFFER_FULL) {
		writel(I2C_WRITE_DATA_LAST_BYTE, i2c->base + I2C_WRITE_DATA);
		readl(i2c->base + I2C_READ_DATA);
	}

	if (status & I2C_STATUS_BUS_MASTER)
		writel(I2C_WRITE_DATA_LAST_BYTE | 0xff,
		       i2c->base + I2C_WRITE_DATA);
}

static void msm_i2c_unprepare_recovery(struct i2c_adapter *adap)
{
	struct msm_i2c_bus *bus = i2c_get_adapdata(adap);

	usleep_range(10, 20);
	enable_irq(bus->i2c->irq);
}

static const struct i2c_bus_recovery_info msm_i2c_recovery_info = {
	.recover_bus = i2c_generic_scl_recovery,
	.prepare_recovery = msm_i2c_prepare_recovery,
	.unprepare_recovery = msm_i2c_unprepare_recovery,
};

static int msm_i2c_set_clk_ctl(struct msm_i2c *i2c, u32 bus_hz)
{
	unsigned long rate = clk_get_rate(i2c->clk);
	u32 div;

	if (!bus_hz || bus_hz > I2C_MAX_FAST_MODE_FREQ)
		return -EINVAL;

	div = rate / (2 * bus_hz);
	if (div < 3 || div - 3 > FIELD_MAX(I2C_CLK_CTL_FS_DIV))
		return -EINVAL;

	i2c->setup_delay_us = USEC_PER_SEC / bus_hz / 2 + 1;

	writel(FIELD_PREP(I2C_CLK_CTL_HS_DIV, MSM_I2C_HS_DIV) |
	       FIELD_PREP(I2C_CLK_CTL_FS_DIV, div - 3),
	       i2c->base + I2C_CLK_CTL);

	return 0;
}

static void msm_i2c_put_node(void *data)
{
	of_node_put(data);
}

static int msm_i2c_add_bus(struct msm_i2c *i2c, struct device_node *np)
{
	struct msm_i2c_bus *bus;
	u32 index;
	int ret;

	ret = of_property_read_u32(np, "reg", &index);
	if (ret)
		return ret;

	if (index >= MSM_I2C_NUM_BUSES || i2c->bus[index].i2c)
		return -EINVAL;

	bus = &i2c->bus[index];
	bus->i2c = i2c;
	bus->index = index;

	bus->adap.owner = THIS_MODULE;
	bus->adap.algo = &msm_i2c_algo;
	bus->adap.quirks = &msm_i2c_quirks;
	if (of_property_present(np, "scl-gpios")) {
		bus->adap.bus_recovery_info =
			devm_kmemdup(i2c->dev, &msm_i2c_recovery_info,
				     sizeof(msm_i2c_recovery_info), GFP_KERNEL);
		if (!bus->adap.bus_recovery_info)
			return -ENOMEM;
	}

	bus->adap.dev.parent = i2c->dev;
	device_set_node(&bus->adap.dev, of_fwnode_handle(of_node_get(np)));
	bus->adap.timeout = HZ;
	snprintf(bus->adap.name, sizeof(bus->adap.name), "%s bus %u",
		 dev_name(i2c->dev), index);
	i2c_set_adapdata(&bus->adap, bus);

	ret = devm_add_action_or_reset(i2c->dev, msm_i2c_put_node, np);
	if (ret)
		return ret;

	return devm_i2c_add_adapter(i2c->dev, &bus->adap);
}

static int msm_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm_i2c *i2c;
	u32 bus_hz = I2C_MAX_STANDARD_MODE_FREQ;
	int hwlock;
	int ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	i2c->dev = dev;
	spin_lock_init(&i2c->lock);
	init_completion(&i2c->done);

	ret = devm_mutex_init(dev, &i2c->bus_lock);
	if (ret)
		return ret;

	if (device_property_present(dev, "hwlocks")) {
		hwlock = of_hwspin_lock_get_id(dev->of_node, 0);
		if (hwlock < 0)
			return dev_err_probe(dev, hwlock,
					     "failed to get the modem lock\n");

		i2c->hwlock = devm_hwspin_lock_request_specific(dev, hwlock);
		if (!i2c->hwlock)
			return -ENXIO;
	}

	i2c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);

	i2c->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(i2c->clk))
		return dev_err_probe(dev, PTR_ERR(i2c->clk), "no clock\n");

	i2c->irq = platform_get_irq(pdev, 0);
	if (i2c->irq < 0)
		return i2c->irq;

	of_property_read_u32(dev->of_node, "clock-frequency", &bus_hz);

	ret = clk_prepare_enable(i2c->clk);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable the clock\n");

	ret = msm_i2c_set_clk_ctl(i2c, bus_hz);
	clk_disable_unprepare(i2c->clk);
	if (ret)
		return dev_err_probe(dev, ret, "cannot run the bus at %u Hz\n",
				     bus_hz);

	ret = devm_request_irq(dev, i2c->irq, msm_i2c_isr, IRQF_NO_AUTOEN,
			       dev_name(dev), i2c);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the interrupt\n");

	for_each_available_child_of_node_scoped(dev->of_node, np) {
		ret = msm_i2c_add_bus(i2c, np);
		if (ret)
			return dev_err_probe(dev, ret, "cannot add %pOFn\n", np);
	}

	return 0;
}

static const struct of_device_id msm_i2c_of_match[] = {
	{ .compatible = "qcom,msm7630-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_i2c_of_match);

static struct platform_driver msm_i2c_driver = {
	.probe = msm_i2c_probe,
	.driver = {
		.name = "i2c-msm",
		.of_match_table = msm_i2c_of_match,
	},
};
module_platform_driver(msm_i2c_driver);

MODULE_DESCRIPTION("Qualcomm MSM7x30 I2C controller driver");
MODULE_LICENSE("GPL");
