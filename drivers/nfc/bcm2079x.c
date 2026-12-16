// SPDX-License-Identifier: GPL-2.0
/*
 * Broadcom BCM2079x NFC controller framed transport driver.
 *
 * Port of the downstream 3.4 driver (drivers/nfc/bcm2079x.c in the
 * hammerhead vendor kernel) to mainline APIs, preserving the exact
 * userspace ABI kern-nexus depends on:
 *
 *   - miscdevice /dev/bcm2079x
 *   - one whole framed packet per read() (4-byte header, then payload)
 *   - poll() reports a packet when the IRQ counter is non-zero
 *   - _IO(0xFA, 0x01) POWER_CTL: ven gpio = arg
 *   - _IO(0xFA, 0x05) WAKE_CTL:   wake gpio = arg
 *   - _IO(0xFA, 0x02) CHANGE_ADDR (kept for ABI completeness)
 *
 * This is deliberately NOT an NFC-core (NCI) driver: protocol logic
 * lives in userspace (kern nfc_nci.c), as on the downstream kernel
 * where CONFIG_NFC was off and this driver was the whole transport.
 *
 * Original Copyright (C) 2012 Broadcom Corporation (GPL-2.0).
 * Assisted-by: LLM
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>

#define BCMNFC_MAGIC	0xFA
#define BCMNFC_POWER_CTL		_IO(BCMNFC_MAGIC, 0x01)
#define BCMNFC_CHANGE_ADDR		_IO(BCMNFC_MAGIC, 0x02)
#define BCMNFC_READ_FULL_PACKET		_IO(BCMNFC_MAGIC, 0x03)
#define BCMNFC_SET_WAKE_ACTIVE_STATE	_IO(BCMNFC_MAGIC, 0x04)
#define BCMNFC_WAKE_CTL			_IO(BCMNFC_MAGIC, 0x05)
#define BCMNFC_READ_MULTI_PACKETS	_IO(BCMNFC_MAGIC, 0x06)
#define BCMNFC_SET_CLIENT_ADDR		_IO(BCMNFC_MAGIC, 0x07)

#define MAX_BUFFER_SIZE		780

#define PACKET_HEADER_SIZE_NCI	4
#define PACKET_HEADER_SIZE_HCI	3
#define PACKET_TYPE_NCI		16
#define PACKET_TYPE_HCIEV	4

struct bcm2079x_dev {
	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	struct i2c_client *client;
	struct miscdevice misc;
	struct gpio_desc *ven_gpio;
	struct gpio_desc *wake_gpio;
	bool irq_enabled;
	spinlock_t irq_enabled_lock;
	unsigned int count_irq;
};

static void bcm2079x_disable_irq(struct bcm2079x_dev *bcm2079x_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&bcm2079x_dev->irq_enabled_lock, flags);
	if (bcm2079x_dev->irq_enabled) {
		disable_irq_nosync(bcm2079x_dev->client->irq);
		bcm2079x_dev->irq_enabled = false;
	}
	spin_unlock_irqrestore(&bcm2079x_dev->irq_enabled_lock, flags);
}

static void bcm2079x_enable_irq(struct bcm2079x_dev *bcm2079x_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&bcm2079x_dev->irq_enabled_lock, flags);
	if (!bcm2079x_dev->irq_enabled) {
		bcm2079x_dev->irq_enabled = true;
		enable_irq(bcm2079x_dev->client->irq);
		enable_irq_wake(bcm2079x_dev->client->irq);
	}
	spin_unlock_irqrestore(&bcm2079x_dev->irq_enabled_lock, flags);
}

/*
 * The alias address 0x79, when sent as a 7-bit address from the host
 * processor will match the first byte (highest 2 bits) of the default
 * client address (0x1FA) programmed in bcm20791. When used together
 * with the first byte (0xFA) of the byte sequence below, it can be
 * used to address the chip in a system that does not support
 * 10-bit addressing and change the default address to 0x38.
 */
#define ALIAS_ADDRESS	0x79

static int change_client_addr(struct bcm2079x_dev *bcm2079x_dev, int addr)
{
	struct i2c_client *client = bcm2079x_dev->client;
	char addr_data[] = {
		0xFA, 0xF2, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 0x2A
	};
	int ret, i;

	client->addr = ALIAS_ADDRESS;
	client->flags &= ~I2C_CLIENT_TEN;

	addr_data[5] = addr & 0xFF;
	ret = 0;
	for (i = 1; i < (int)sizeof(addr_data) - 1; ++i)
		ret += addr_data[i];
	addr_data[sizeof(addr_data) - 1] = (ret & 0xFF);

	ret = i2c_master_send(client, addr_data, sizeof(addr_data));
	if (ret != (int)sizeof(addr_data)) {
		client->addr = ALIAS_ADDRESS;
		client->flags &= ~I2C_CLIENT_TEN;
		ret = i2c_master_send(client, addr_data, sizeof(addr_data));
	}
	client->addr = addr_data[5];

	dev_info(&client->dev, "client address changed to 0x%04x, ret = %d\n",
		 client->addr, ret);
	return (ret == (int)sizeof(addr_data) ? 0 : -EIO);
}

static irqreturn_t bcm2079x_dev_irq_handler(int irq, void *dev_id)
{
	struct bcm2079x_dev *bcm2079x_dev = dev_id;
	unsigned long flags;

	spin_lock_irqsave(&bcm2079x_dev->irq_enabled_lock, flags);
	bcm2079x_dev->count_irq++;
	spin_unlock_irqrestore(&bcm2079x_dev->irq_enabled_lock, flags);
	wake_up(&bcm2079x_dev->read_wq);

	return IRQ_HANDLED;
}

static __poll_t bcm2079x_dev_poll(struct file *filp, poll_table *wait)
{
	struct bcm2079x_dev *bcm2079x_dev = filp->private_data;
	__poll_t mask = 0;
	unsigned long flags;

	poll_wait(filp, &bcm2079x_dev->read_wq, wait);

	spin_lock_irqsave(&bcm2079x_dev->irq_enabled_lock, flags);
	if (bcm2079x_dev->count_irq > 0) {
		bcm2079x_dev->count_irq--;
		mask |= EPOLLIN | EPOLLRDNORM;
	}
	spin_unlock_irqrestore(&bcm2079x_dev->irq_enabled_lock, flags);

	return mask;
}

static ssize_t bcm2079x_dev_read(struct file *filp, char __user *buf,
				 size_t count, loff_t *offset)
{
	struct bcm2079x_dev *bcm2079x_dev = filp->private_data;
	unsigned char tmp[MAX_BUFFER_SIZE];
	int total = 0, len = 0, ret;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	mutex_lock(&bcm2079x_dev->read_mutex);

	/* Read the first 4 bytes to include the length of the packet. */
	ret = i2c_master_recv(bcm2079x_dev->client, tmp, 4);
	if (ret == 4) {
		total = ret;
		switch (tmp[0]) {
		case PACKET_TYPE_NCI:
			len = tmp[PACKET_HEADER_SIZE_NCI - 1];
			break;
		case PACKET_TYPE_HCIEV:
			len = tmp[PACKET_HEADER_SIZE_HCI - 1];
			if (len == 0)
				total--;
			else
				len--;
			break;
		default:
			len = 0;
			break;
		}

		if (len > 0 && (len + total) <= (int)count) {
			ret = i2c_master_recv(bcm2079x_dev->client, tmp + total, len);
			if (ret == len)
				total += len;
		}
	}

	mutex_unlock(&bcm2079x_dev->read_mutex);

	if (total > (int)count || copy_to_user(buf, tmp, total)) {
		dev_err(&bcm2079x_dev->client->dev,
			"failed to copy to user space, total = %d\n", total);
		total = -EFAULT;
	}

	return total;
}

static ssize_t bcm2079x_dev_write(struct file *filp, const char __user *buf,
				  size_t count, loff_t *offset)
{
	struct bcm2079x_dev *bcm2079x_dev = filp->private_data;
	char tmp[MAX_BUFFER_SIZE];
	int ret;

	if (count > MAX_BUFFER_SIZE) {
		dev_err(&bcm2079x_dev->client->dev, "write too large\n");
		return -ENOMEM;
	}

	if (copy_from_user(tmp, buf, count)) {
		dev_err(&bcm2079x_dev->client->dev,
			"failed to copy from user space\n");
		return -EFAULT;
	}

	mutex_lock(&bcm2079x_dev->read_mutex);
	ret = i2c_master_send(bcm2079x_dev->client, tmp, count);
	mutex_unlock(&bcm2079x_dev->read_mutex);

	if (ret != (int)count) {
		dev_err(&bcm2079x_dev->client->dev, "i2c write failed: %d\n", ret);
		ret = -EIO;
	}

	return ret;
}

static int bcm2079x_dev_open(struct inode *inode, struct file *filp)
{
	struct bcm2079x_dev *bcm2079x_dev = container_of(filp->private_data,
							 struct bcm2079x_dev,
							 misc);

	filp->private_data = bcm2079x_dev;
	bcm2079x_dev->count_irq = 0;
	bcm2079x_enable_irq(bcm2079x_dev);
	return 0;
}

static long bcm2079x_dev_unlocked_ioctl(struct file *filp,
					unsigned int cmd, unsigned long arg)
{
	struct bcm2079x_dev *bcm2079x_dev = filp->private_data;

	switch (cmd) {
	case BCMNFC_READ_FULL_PACKET:
	case BCMNFC_READ_MULTI_PACKETS:
	case BCMNFC_SET_WAKE_ACTIVE_STATE:
	case BCMNFC_SET_CLIENT_ADDR:
		break;
	case BCMNFC_CHANGE_ADDR:
		return change_client_addr(bcm2079x_dev, arg);
	case BCMNFC_POWER_CTL:
		gpiod_set_value(bcm2079x_dev->ven_gpio, arg);
		break;
	case BCMNFC_WAKE_CTL:
		gpiod_set_value(bcm2079x_dev->wake_gpio, arg);
		break;
	default:
		dev_err(&bcm2079x_dev->client->dev,
			"%s, unknown cmd (%x, %lx)\n", __func__, cmd, arg);
		return 0;
	}

	return 0;
}

static const struct file_operations bcm2079x_dev_fops = {
	.owner = THIS_MODULE,
	.poll = bcm2079x_dev_poll,
	.read = bcm2079x_dev_read,
	.write = bcm2079x_dev_write,
	.open = bcm2079x_dev_open,
	.unlocked_ioctl = bcm2079x_dev_unlocked_ioctl,
};

static int bcm2079x_probe(struct i2c_client *client)
{
	struct bcm2079x_dev *bcm2079x_dev;
	int ret;

	bcm2079x_dev = devm_kzalloc(&client->dev, sizeof(*bcm2079x_dev),
				    GFP_KERNEL);
	if (!bcm2079x_dev)
		return -ENOMEM;

	bcm2079x_dev->client = client;

	bcm2079x_dev->ven_gpio = devm_gpiod_get(&client->dev, "ven",
						GPIOD_OUT_LOW);
	if (IS_ERR(bcm2079x_dev->ven_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(bcm2079x_dev->ven_gpio),
				     "failed to get ven gpio\n");

	bcm2079x_dev->wake_gpio = devm_gpiod_get(&client->dev, "wake",
						 GPIOD_OUT_LOW);
	if (IS_ERR(bcm2079x_dev->wake_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(bcm2079x_dev->wake_gpio),
				     "failed to get wake gpio\n");

	if (!client->irq)
		return -ENODEV;

	/* Downstream probe power sequencing: enable pulse, then off. */
	gpiod_set_value(bcm2079x_dev->ven_gpio, 1);
	msleep(50);
	gpiod_set_value(bcm2079x_dev->ven_gpio, 0);
	gpiod_set_value(bcm2079x_dev->wake_gpio, 0);

	init_waitqueue_head(&bcm2079x_dev->read_wq);
	mutex_init(&bcm2079x_dev->read_mutex);
	spin_lock_init(&bcm2079x_dev->irq_enabled_lock);

	bcm2079x_dev->misc.minor = MISC_DYNAMIC_MINOR;
	bcm2079x_dev->misc.name = "bcm2079x";
	bcm2079x_dev->misc.fops = &bcm2079x_dev_fops;

	ret = misc_register(&bcm2079x_dev->misc);
	if (ret) {
		dev_err(&client->dev, "misc_register failed\n");
		return ret;
	}

	bcm2079x_dev->irq_enabled = true;
	ret = devm_request_irq(&client->dev, client->irq,
			       bcm2079x_dev_irq_handler,
			       IRQF_TRIGGER_RISING, client->name,
			       bcm2079x_dev);
	if (ret) {
		dev_err(&client->dev, "request_irq failed\n");
		misc_deregister(&bcm2079x_dev->misc);
		return ret;
	}
	bcm2079x_disable_irq(bcm2079x_dev);

	i2c_set_clientdata(client, bcm2079x_dev);
	dev_info(&client->dev, "bcm2079x framed transport probed\n");
	return 0;
}

static void bcm2079x_remove(struct i2c_client *client)
{
	struct bcm2079x_dev *bcm2079x_dev = i2c_get_clientdata(client);

	misc_deregister(&bcm2079x_dev->misc);
	/* devm frees irq, gpios and the device struct */
}

static const struct i2c_device_id bcm2079x_id[] = {
	{ "bcm2079x", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bcm2079x_id);

static const struct of_device_id bcm2079x_of_match[] = {
	{ .compatible = "bcm,bcm2079x" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm2079x_of_match);

static struct i2c_driver bcm2079x_driver = {
	.driver = {
		.name = "bcm2079x",
		.of_match_table = bcm2079x_of_match,
	},
	.probe = bcm2079x_probe,
	.remove = bcm2079x_remove,
	.id_table = bcm2079x_id,
};
module_i2c_driver(bcm2079x_driver);

MODULE_AUTHOR("Broadcom");
MODULE_DESCRIPTION("NFC bcm2079x framed transport driver");
MODULE_LICENSE("GPL");
