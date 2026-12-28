// SPDX-License-Identifier: GPL-2.0
/*
 * O2Micro OZ8806 battery fuel gauge driver for the Unihertz Titan Pocket.
 *
 * Clean-room replacement for the Agold/O2Micro "coulomb" driver in the
 * stock kernel. Register layout, scaling and battery tables were recovered
 * from the stock 4.14.186 kernel binary (afe_read_* / bmu_* functions).
 *
 * The chip keeps a coulomb counter (CAR) that the stock driver uses as the
 * remaining capacity in mAh, so state of charge is CAR / design capacity,
 * re-anchored to 100% at end of charge and to 0% at end of discharge, and
 * seeded from the OCV table when the counter holds nothing sensible.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power/oz8806_battery.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define OZ8806_REG_CHIP_ID	0x00
#define OZ8806_REG_OP_CTRL	0x09
#define OZ8806_REG_TEMP		0x0c
#define OZ8806_REG_VOLT		0x0e
#define OZ8806_REG_OCV		0x10
#define OZ8806_REG_CURR		0x12
#define OZ8806_REG_CAR		0x14

#define OZ8806_OP_CTRL_SLEEP	BIT(6)
#define OZ8806_OP_CTRL_ACTIVE	0x20	/* single cell, awake */
#define OZ8806_OP_CTRL_PWRDOWN	0x60	/* single cell, sleep */

/* Values from the stock kernel's config_data (Jelly 2 battery) */
#define OZ8806_RSENSE_MOHM	10
#define OZ8806_CAR_LSB		5	/* uVh */
#define OZ8806_CURR_LSB		781	/* 7.8125 uV, x100 */
#define OZ8806_VOLT_LSB		250	/* 2.5 mV, x100 */
#define OZ8806_NTC_REF_MV	1800
#define OZ8806_DESIGN_MAH	2040
#define OZ8806_CV_MV		4400
#define OZ8806_EOC_MA		300
/* This kernel charges to 4350 mV, not to the 4400 mV of stock */
#define OZ8806_FULL_MV		4300
#define OZ8806_EOD_MV		3200

#define OZ8806_POLL_MS		10000
#define OZ8806_ANCHOR_POLLS	3	/* consecutive polls before re-anchoring */
#define OZ8806_IDLE_MA		20

/* A full battery stays at 100% on the charger until it is down to this */
#define OZ8806_HOLD_SOC		95
/* Then the shown percentage follows the real one, one percent per step */
#define OZ8806_STEP_MS		20000

struct oz8806_lut {
	int x;
	int y;
};

/* Open-circuit voltage (mV) -> state of charge (%) */
static const struct oz8806_lut oz8806_ocv[] = {
	{3101, 0}, {3515, 2}, {3610, 3}, {3673, 5}, {3688, 6}, {3688, 8},
	{3689, 9}, {3689, 11}, {3697, 12}, {3710, 14}, {3720, 16}, {3729, 17},
	{3737, 19}, {3742, 20}, {3748, 22}, {3754, 23}, {3760, 25}, {3766, 27},
	{3772, 28}, {3777, 30}, {3782, 31}, {3787, 33}, {3793, 34}, {3798, 36},
	{3804, 38}, {3810, 39}, {3816, 41}, {3822, 42}, {3829, 44}, {3837, 45},
	{3844, 47}, {3853, 48}, {3861, 50}, {3871, 52}, {3882, 53}, {3895, 55},
	{3909, 56}, {3927, 58}, {3945, 59}, {3961, 61}, {3973, 62}, {3982, 64},
	{3994, 66}, {4014, 67}, {4040, 69}, {4058, 70}, {4067, 72}, {4083, 73},
	{4100, 75}, {4117, 77}, {4134, 78}, {4152, 80}, {4169, 81}, {4186, 83},
	{4204, 84}, {4222, 86}, {4240, 88}, {4258, 89}, {4276, 91}, {4294, 92},
	{4312, 94}, {4330, 95}, {4348, 97}, {4367, 98}, {4393, 100},
};

/* NTC resistance (ohm) -> temperature (degC) */
static const struct oz8806_lut oz8806_ntc[] = {
	{721, 115}, {755, 113}, {908, 105}, {1024, 100}, {1158, 95},
	{1314, 90}, {1496, 85}, {1710, 80}, {1962, 75}, {2261, 70},
	{2615, 65}, {3039, 60}, {3547, 55}, {4160, 50}, {4903, 45},
	{5809, 40}, {6921, 35}, {8295, 30}, {10000, 25}, {12133, 20},
	{14820, 15}, {18234, 10}, {22594, 5}, {28223, 0}, {35548, -5},
	{45168, -10}, {57926, -15}, {75021, -20},
};

struct oz8806 {
	struct i2c_client *client;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;

	u32 ntc_pullup_ohm;
	int volt_mv;
	int curr_ma;
	int car_mah;
	int temp_dc;	/* tenths of a degree C */
	int full_polls;
	int empty_polls;
	int soc;	/* the percentage shown to user space */
	s64 soc_ms;	/* boot time of its last step */
	bool full;	/* full since the last charge, soc may be ahead */
	bool valid;
#ifdef CONFIG_BATTERY_OZ8806_MTK_FEED
	int fed_capacity;	/* last capacity the "battery" supply was told of */
#endif
};

#ifdef CONFIG_BATTERY_OZ8806_MTK_FEED
/* Set once the gauge is registered; the phone has one and it never goes away. */
static struct oz8806 *oz8806_feed;
#endif

static int oz8806_lut_interp(const struct oz8806_lut *t, int n, int x)
{
	int i;

	if (x <= t[0].x)
		return t[0].y;
	if (x >= t[n - 1].x)
		return t[n - 1].y;
	for (i = 1; i < n; i++) {
		if (x <= t[i].x)
			return t[i - 1].y + (x - t[i - 1].x) *
			       (t[i].y - t[i - 1].y) / (t[i].x - t[i - 1].x);
	}
	return t[n - 1].y;
}

static int oz8806_read_s16(struct oz8806 *oz, u8 reg, s16 *val)
{
	int i, ret;

	/* The stock driver retries every access; the bus is shared and noisy */
	for (i = 0; i < 8; i++) {
		ret = i2c_smbus_read_word_data(oz->client, reg);
		if (ret >= 0) {
			*val = (s16)ret;
			return 0;
		}
		msleep(5);
	}
	return ret;
}

static int oz8806_raw_to_mv(s16 raw)
{
	return (raw / 16) * OZ8806_VOLT_LSB / 100;
}

static int oz8806_write_car(struct oz8806 *oz, int mah)
{
	s16 raw = mah * OZ8806_RSENSE_MOHM / OZ8806_CAR_LSB;

	return i2c_smbus_write_word_data(oz->client, OZ8806_REG_CAR, (u16)raw);
}

static int oz8806_wake(struct oz8806 *oz)
{
	int ctrl = i2c_smbus_read_byte_data(oz->client, OZ8806_REG_OP_CTRL);

	if (ctrl < 0)
		return ctrl;
	if (ctrl & OZ8806_OP_CTRL_SLEEP)
		return i2c_smbus_write_byte_data(oz->client, OZ8806_REG_OP_CTRL,
						 OZ8806_OP_CTRL_ACTIVE);
	return 0;
}

/*
 * Once charging has stopped the battery feeds a few mA, and one mAh below the
 * design capacity already rounds down to 99%. Do not let the percentage (and
 * the charging LED with it) flip between 99 and 100 on the charger.
 */
static void oz8806_update_soc(struct oz8806 *oz, bool plugged)
{
	int soc = clamp(oz->car_mah * 100 / OZ8806_DESIGN_MAH, 0, 100);
	s64 now = ktime_to_ms(ktime_get_boottime());
	s64 steps;

	if (!oz->valid) {
		/* first reading: a full battery was full before the reboot too */
		oz->full = soc >= 99;
		oz->soc = soc;
		oz->soc_ms = now;
	}

	if (soc >= 100)
		oz->full = true;

	if (oz->full && soc < 100) {
		if (plugged && soc >= OZ8806_HOLD_SOC) {
			soc = 100;
		} else {
			steps = div_s64(now - oz->soc_ms, OZ8806_STEP_MS);
			if (soc > 0 && oz->soc - soc > steps) {
				if (!steps)
					return;
				soc = oz->soc - (int)steps;
			} else {
				/* the charger may be reported only later in boot */
				oz->full = soc >= 99;
			}
		}
	}

	WRITE_ONCE(oz->soc, soc);
	oz->soc_ms = now;
}

/* plugged: ask for it before taking the lock, it may call back into us */
static int oz8806_update(struct oz8806 *oz, bool plugged)
{
	s16 v, c, car, t;
	int ret, ntc_mv;

	ret = oz8806_read_s16(oz, OZ8806_REG_VOLT, &v);
	if (!ret)
		ret = oz8806_read_s16(oz, OZ8806_REG_CURR, &c);
	if (!ret)
		ret = oz8806_read_s16(oz, OZ8806_REG_CAR, &car);
	if (!ret)
		ret = oz8806_read_s16(oz, OZ8806_REG_TEMP, &t);
	if (ret) {
		dev_warn_ratelimited(&oz->client->dev, "read failed: %d\n", ret);
		return ret;
	}

	oz->volt_mv = oz8806_raw_to_mv(v);
	oz->curr_ma = c * OZ8806_CURR_LSB / OZ8806_RSENSE_MOHM / 100 / 4;
	oz->car_mah = car * OZ8806_CAR_LSB / OZ8806_RSENSE_MOHM;

	ntc_mv = oz8806_raw_to_mv(t);
	if (ntc_mv > 0 && ntc_mv < OZ8806_NTC_REF_MV) {
		int r = ntc_mv * oz->ntc_pullup_ohm / (OZ8806_NTC_REF_MV - ntc_mv);

		oz->temp_dc = 10 * oz8806_lut_interp(oz8806_ntc,
						     ARRAY_SIZE(oz8806_ntc), r);
	} else {
		oz->temp_dc = 250;	/* NTC open/shorted: stock assumes 25C */
	}

	/* End of charge: near CV voltage with taper current below threshold */
	if (oz->volt_mv >= OZ8806_FULL_MV &&
	    oz->curr_ma > 0 && oz->curr_ma < OZ8806_EOC_MA)
		oz->full_polls++;
	else
		oz->full_polls = 0;

	/* End of discharge: under cut-off voltage while discharging */
	if (oz->volt_mv < OZ8806_EOD_MV && oz->curr_ma < 0)
		oz->empty_polls++;
	else
		oz->empty_polls = 0;

	if (oz->full_polls >= OZ8806_ANCHOR_POLLS &&
	    oz->car_mah < OZ8806_DESIGN_MAH) {
		oz8806_write_car(oz, OZ8806_DESIGN_MAH);
		oz->car_mah = OZ8806_DESIGN_MAH;
	} else if (oz->empty_polls >= OZ8806_ANCHOR_POLLS && oz->car_mah > 0) {
		oz8806_write_car(oz, 0);
		oz->car_mah = 0;
	} else if (oz->car_mah > OZ8806_DESIGN_MAH) {
		oz8806_write_car(oz, OZ8806_DESIGN_MAH);
		oz->car_mah = OZ8806_DESIGN_MAH;
	}

	oz8806_update_soc(oz, plugged);
	oz->valid = true;
	return 0;
}

static void oz8806_seed_car(struct oz8806 *oz)
{
	s16 car, ocv;
	int mah, soc;

	if (oz8806_read_s16(oz, OZ8806_REG_CAR, &car))
		return;
	mah = car * OZ8806_CAR_LSB / OZ8806_RSENSE_MOHM;
	if (mah > 0 && mah <= OZ8806_DESIGN_MAH + OZ8806_DESIGN_MAH / 20) {
		dev_info(&oz->client->dev, "using retained capacity %d mAh\n", mah);
		return;
	}

	if (oz8806_read_s16(oz, OZ8806_REG_OCV, &ocv))
		return;
	soc = oz8806_lut_interp(oz8806_ocv, ARRAY_SIZE(oz8806_ocv),
				oz8806_raw_to_mv(ocv));
	mah = OZ8806_DESIGN_MAH * soc / 100;
	dev_info(&oz->client->dev, "seeding capacity from OCV %d mV: %d%% (%d mAh)\n",
		 oz8806_raw_to_mv(ocv), soc, mah);
	oz8806_write_car(oz, mah);
}

static int oz8806_capacity(struct oz8806 *oz)
{
	return oz->soc;
}

#ifdef CONFIG_BATTERY_OZ8806_MTK_FEED
/*
 * As on stock, the phone has one battery supply: MediaTek's "battery", which
 * reports its capacity and charge from this gauge (mtk_battery.c asks through
 * oz8806_battery_read()). Tell that supply when the percentage moves, so user
 * space hears of it from the supply it is listening to.
 */
int oz8806_battery_read(struct oz8806_reading *r)
{
	struct oz8806 *oz = READ_ONCE(oz8806_feed);
	int car;

	if (!oz)
		return -ENODEV;

	/* No lock: single ints, and callers must not wait for the i2c polling */
	if (!READ_ONCE(oz->valid))
		return -EAGAIN;
	car = READ_ONCE(oz->car_mah);
	r->capacity = READ_ONCE(oz->soc);
	r->charge_now_mah = max(car, 0);
	r->charge_full_mah = OZ8806_DESIGN_MAH;
	r->temp_dc = READ_ONCE(oz->temp_dc);
	return 0;
}
EXPORT_SYMBOL_GPL(oz8806_battery_read);

static void oz8806_feed_changed(struct oz8806 *oz)
{
	struct power_supply *bat;
	int cap;

	mutex_lock(&oz->lock);
	cap = oz->valid ? oz8806_capacity(oz) : -1;
	mutex_unlock(&oz->lock);
	if (cap < 0 || cap == oz->fed_capacity)
		return;

	bat = power_supply_get_by_name("battery");
	if (!bat)
		return;
	oz->fed_capacity = cap;
	power_supply_changed(bat);
	power_supply_put(bat);
}
#else
static void oz8806_feed_changed(struct oz8806 *oz)
{
}
#endif

static void oz8806_work(struct work_struct *work)
{
	struct oz8806 *oz = container_of(work, struct oz8806, work.work);
	bool plugged = power_supply_is_system_supplied() > 0;

	mutex_lock(&oz->lock);
	oz8806_update(oz, plugged);
	mutex_unlock(&oz->lock);

	oz8806_feed_changed(oz);
	schedule_delayed_work(&oz->work, msecs_to_jiffies(OZ8806_POLL_MS));
}

static int oz8806_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct oz8806 *oz = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&oz->lock);
	if (!oz->valid) {
		mutex_unlock(&oz->lock);
		return -EAGAIN;
	}

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (oz->curr_ma > OZ8806_IDLE_MA)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (oz->curr_ma < -OZ8806_IDLE_MA)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (oz8806_capacity(oz) >= 100)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LIPO;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = oz->volt_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = oz->curr_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = oz8806_capacity(oz);
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = max(oz->car_mah, 0) * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = OZ8806_DESIGN_MAH * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = OZ8806_CV_MV * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = OZ8806_EOD_MV * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = oz->temp_dc;
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&oz->lock);
	return ret;
}

static enum power_supply_property oz8806_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_TEMP,
};

static const struct power_supply_desc oz8806_desc = {
	.name		= "oz8806-battery",
#ifdef CONFIG_BATTERY_OZ8806_MTK_FEED
	/*
	 * Not a second battery: user space lists every supply of type Battery
	 * and would show two. The readings stay here for inspection.
	 */
	.type		= POWER_SUPPLY_TYPE_UNKNOWN,
#else
	.type		= POWER_SUPPLY_TYPE_BATTERY,
#endif
	.properties	= oz8806_props,
	.num_properties	= ARRAY_SIZE(oz8806_props),
	.get_property	= oz8806_get_property,
};

static int oz8806_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct power_supply_config cfg = {};
	struct oz8806 *oz;
	int chip_id, ret;
	bool plugged;

	oz = devm_kzalloc(&client->dev, sizeof(*oz), GFP_KERNEL);
	if (!oz)
		return -ENOMEM;

	oz->client = client;
	mutex_init(&oz->lock);
	INIT_DELAYED_WORK(&oz->work, oz8806_work);
	i2c_set_clientdata(client, oz);

	oz->ntc_pullup_ohm = 120000;
	of_property_read_u32(client->dev.of_node, "o2micro,ntc-pullup-ohm",
			     &oz->ntc_pullup_ohm);

	chip_id = i2c_smbus_read_byte_data(client, OZ8806_REG_CHIP_ID);
	if (chip_id < 0) {
		dev_err(&client->dev, "no response from gauge: %d\n", chip_id);
		return chip_id;
	}

	ret = oz8806_wake(oz);
	if (ret)
		dev_warn(&client->dev, "wake failed: %d\n", ret);
	oz8806_seed_car(oz);

	cfg.drv_data = oz;
	cfg.of_node = client->dev.of_node;
	oz->psy = devm_power_supply_register(&client->dev, &oz8806_desc, &cfg);
	if (IS_ERR(oz->psy))
		return PTR_ERR(oz->psy);

	plugged = power_supply_is_system_supplied() > 0;
	mutex_lock(&oz->lock);
	oz8806_update(oz, plugged);
	mutex_unlock(&oz->lock);
	schedule_delayed_work(&oz->work, msecs_to_jiffies(OZ8806_POLL_MS));

	dev_info(&client->dev, "OZ8806 id 0x%02x: %d mV, %d mA, %d%%\n",
		 chip_id, oz->volt_mv, oz->curr_ma, oz8806_capacity(oz));
#ifdef CONFIG_BATTERY_OZ8806_MTK_FEED
	oz->fed_capacity = -1;
	WRITE_ONCE(oz8806_feed, oz);
#endif
	return 0;
}

static int oz8806_remove(struct i2c_client *client)
{
	struct oz8806 *oz = i2c_get_clientdata(client);

#ifdef CONFIG_BATTERY_OZ8806_MTK_FEED
	WRITE_ONCE(oz8806_feed, NULL);
#endif
	cancel_delayed_work_sync(&oz->work);
	return 0;
}

static void oz8806_shutdown(struct i2c_client *client)
{
	struct oz8806 *oz = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&oz->work);
	/* Keep coulomb counting but drop the chip to its low-power state */
	i2c_smbus_write_byte_data(client, OZ8806_REG_OP_CTRL,
				  OZ8806_OP_CTRL_PWRDOWN);
}

static int __maybe_unused oz8806_suspend(struct device *dev)
{
	struct oz8806 *oz = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&oz->work);
	return 0;
}

static int __maybe_unused oz8806_resume(struct device *dev)
{
	struct oz8806 *oz = dev_get_drvdata(dev);

	oz8806_wake(oz);
	schedule_delayed_work(&oz->work, 0);
	return 0;
}

static SIMPLE_DEV_PM_OPS(oz8806_pm_ops, oz8806_suspend, oz8806_resume);

static const struct of_device_id oz8806_of_match[] = {
	{ .compatible = "mediatek,coulomb" },	/* node name used by stock dtbo */
	{ .compatible = "o2micro,oz8806" },
	{ }
};
MODULE_DEVICE_TABLE(of, oz8806_of_match);

static const struct i2c_device_id oz8806_id[] = {
	{ "oz8806", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, oz8806_id);

static struct i2c_driver oz8806_driver = {
	.driver = {
		.name		= "oz8806",
		.of_match_table	= oz8806_of_match,
		.pm		= &oz8806_pm_ops,
	},
	.probe		= oz8806_probe,
	.remove		= oz8806_remove,
	.shutdown	= oz8806_shutdown,
	.id_table	= oz8806_id,
};
module_i2c_driver(oz8806_driver);

MODULE_DESCRIPTION("O2Micro OZ8806 fuel gauge (Titan Pocket)");
MODULE_LICENSE("GPL v2");
