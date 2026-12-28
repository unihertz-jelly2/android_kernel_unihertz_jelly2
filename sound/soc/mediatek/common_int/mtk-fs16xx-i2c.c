// SPDX-License-Identifier: GPL-2.0
/*
 * Raw I2C access to the FourSemi FS16xx speaker amplifier.
 *
 * The vendor library (libfs1860.so) sets the chip up itself through
 * /dev/smartpa_i2c, the way it does on the stock Jelly 2 kernel:
 * ioctl(I2C_SLAVE_FORCE) picks the address, read() and write() are
 * single I2C messages.
 */
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "mtk-soc-speaker-amp.h"

#define FS16XX_ADDR_BASE	0x34
#define FS16XX_MAX_XFER		8192
#define FS16XX_REG_ID		0x03

static struct i2c_client *fs16xx_client;
static DEFINE_MUTEX(fs16xx_lock);
static u16 fs16xx_addr = FS16XX_ADDR_BASE;

static int fs16xx_xfer(u8 *buf, u16 len, u16 flags)
{
	struct i2c_msg msg = {
		.flags = flags,
		.len = len,
		.buf = buf,
	};
	int ret;

	mutex_lock(&fs16xx_lock);
	msg.addr = fs16xx_addr;
	ret = i2c_transfer(fs16xx_client->adapter, &msg, 1);
	mutex_unlock(&fs16xx_lock);

	if (ret == 1)
		return len;
	return ret < 0 ? ret : -EIO;
}

static ssize_t fs16xx_read(struct file *file, char __user *ubuf,
			   size_t count, loff_t *pos)
{
	u8 *buf;
	int ret;

	if (!count)
		return 0;
	count = min_t(size_t, count, FS16XX_MAX_XFER);
	buf = kzalloc(count, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	ret = fs16xx_xfer(buf, count, I2C_M_RD);
	if (ret > 0 && copy_to_user(ubuf, buf, ret))
		ret = -EFAULT;
	kfree(buf);
	return ret;
}

static ssize_t fs16xx_write(struct file *file, const char __user *ubuf,
			    size_t count, loff_t *pos)
{
	u8 *buf;
	int ret;

	if (!count)
		return 0;
	if (count > FS16XX_MAX_XFER)
		return -EINVAL;
	buf = memdup_user(ubuf, count);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	ret = fs16xx_xfer(buf, count, 0);
	kfree(buf);
	return ret;
}

static long fs16xx_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	/* the stock driver answers 0 to everything else as well */
	if (cmd == I2C_SLAVE_FORCE && (arg & ~3UL) == FS16XX_ADDR_BASE) {
		mutex_lock(&fs16xx_lock);
		fs16xx_addr = arg;
		mutex_unlock(&fs16xx_lock);
	}
	return 0;
}

static const struct file_operations fs16xx_fops = {
	.owner = THIS_MODULE,
	.open = nonseekable_open,
	.llseek = no_llseek,
	.read = fs16xx_read,
	.write = fs16xx_write,
	.unlocked_ioctl = fs16xx_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = fs16xx_ioctl,
#endif
};

static struct miscdevice fs16xx_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "smartpa_i2c",
	.fops = &fs16xx_fops,
};

int mtk_fs16xx_i2c_add(struct i2c_client *client)
{
	int id, ret;

	if (fs16xx_client)
		return -EBUSY;

	/* registers are 16 bit, high byte first */
	id = i2c_smbus_read_word_swapped(client, FS16XX_REG_ID);
	if (id < 0)
		dev_warn(&client->dev, "fs16xx: no answer (%d)\n", id);
	else
		dev_info(&client->dev, "fs16xx: device id 0x%04x\n", id);

	fs16xx_client = client;
	ret = misc_register(&fs16xx_misc);
	if (ret) {
		dev_err(&client->dev, "fs16xx: misc_register failed %d\n", ret);
		fs16xx_client = NULL;
	}
	return ret;
}

void mtk_fs16xx_i2c_del(struct i2c_client *client)
{
	if (fs16xx_client != client)
		return;
	misc_deregister(&fs16xx_misc);
	fs16xx_client = NULL;
}
