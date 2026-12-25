// SPDX-License-Identifier: GPL-2.0-only
/*
 * MPS MP2762A / MP2650 2S buck-boost charger (OnePlus 8T / 9R).
 *
 * Exposes status, adjustable float voltage,
 * charge current, input current limit and charge_behaviour, and implements charge start/end thresholds in
 * kernel by polling the fuel gauge referenced by "mps,fuel-gauge".
 * The OTG boost is exposed as a 5 V regulator for the Type-C connector.
 * Float voltage and charge current default to what the pack's fuel gauge asks for.
 */
#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/workqueue.h>

#define MP2762_REG_ILIM		0x00	/* input current limit, 50 mA/LSB */
#define MP2762_REG_ICHG		0x02	/* charge current, 50 mA/LSB */
#define MP2762_CUR_MASK		GENMASK(6, 0)
#define MP2762_CUR_STEP_UA	50000
#define MP2762_ICHG_MAX_UA	5000000
#define MP2762_ILIM_MAX_UA	6350000
#define MP2762_REG_VFLOAT	0x04	/* bits 6:1, per cell 3712.5 mV + 12.5 mV/LSB */
#define MP2762_VFLOAT_MASK	GENMASK(6, 1)
#define MP2762_REG_IOTG		0x07	/* OTG output current limit, 250 mA/LSB */
#define MP2762_IOTG_MASK	GENMASK(3, 0)
#define MP2762_IOTG_STEP_UA	250000
#define MP2762_REG_CTRL		0x08
#define MP2762_OTG_EN		BIT(5)
#define MP2762_CHG_EN		BIT(4)
/*
 * 1: the OTG/CMIN pin acts as the OTG enable input and must be driven high,
 * 0: OTG is controlled by OTG_EN alone. Nothing on this board drives the pin.
 */
#define MP2762_OTG_PIN_SEL	BIT(2)
#define MP2762_REG_STAT		0x13
#define MP2762_STAT_PG		BIT(1)
#define MP2762_STAT_CHG		GENMASK(3, 2)
#define MP2762_CHG_NONE		0
#define MP2762_CHG_PRE		1
#define MP2762_CHG_FAST		2
#define MP2762_CHG_DONE		3
#define MP2762_REG_FAULT	0x14

#define MP2762_CELLS		2
#define MP2762_VCELL_MIN_UV	3712500
#define MP2762_VCELL_STEP_UV	12500
#define MP2762_VPACK_MIN_UV	7425000	/* register min: 3.7125 V per cell */
#define MP2762_VPACK_MAX_UV	9000000	/* register max: 4.5 V per cell (VFLOAT code 63) */
#define MP2762_POLL_MS		30000

static uint vfloat_uv = 8900000;
module_param(vfloat_uv, uint, 0444);
MODULE_PARM_DESC(vfloat_uv, "Initial pack float voltage in uV (default 8900000 = 4.45 V/cell, the pack charging voltage the bq28z610 gauge asks for; max 9000000)");

static uint ichg_ua = 3000000;
module_param(ichg_ua, uint, 0444);
MODULE_PARM_DESC(ichg_ua, "Initial charge current in uA (default 3000000 = the charging current the bq28z610 gauge asks for; max 5000000)");

static uint ilim_ua = 6350000;
module_param(ilim_ua, uint, 0444);
MODULE_PARM_DESC(ilim_ua, "Initial input current limit in uA (default 6350000 = chip max; lowered to the USB PD / Type-C current of mps,input-port)");

static uint start_threshold = 75;
module_param(start_threshold, uint, 0444);
MODULE_PARM_DESC(start_threshold, "Initial capacity % at or below which charging resumes");

static uint end_threshold = 80;
module_param(end_threshold, uint, 0444);
MODULE_PARM_DESC(end_threshold, "Initial capacity % at or above which charging stops (100 = off)");

struct mp2762 {
	struct i2c_client *client;
	struct power_supply *psy;
	struct power_supply *gauge;
	struct power_supply *input;	/* Type-C port (tcpm), NULL until found */
	bool no_input;			/* no mps,input-port in DT */
	u32 ilim_eff;			/* ILIM actually written */
	struct notifier_block nb;
	struct delayed_work work;
	struct mutex lock;
	u32 vfloat_uv;
	u32 ichg_ua;
	u32 ilim_ua;
	u32 start;
	u32 end;
	bool user_inhibit;
	bool thr_inhibit;
};

static int mp2762_read(struct mp2762 *mp, u8 reg)
{
	return i2c_smbus_read_byte_data(mp->client, reg);
}

static int mp2762_update(struct mp2762 *mp, u8 reg, u8 mask, u8 val)
{
	int ret = mp2762_read(mp, reg);

	if (ret < 0)
		return ret;
	if ((ret & mask) == (val & mask))
		return 0;
	return i2c_smbus_write_byte_data(mp->client, reg, (ret & ~mask) | (val & mask));
}

/* Caller holds mp->lock. Re-applied on every poll in case the chip reset. */
static int mp2762_apply(struct mp2762 *mp)
{
	u32 code = (mp->vfloat_uv / MP2762_CELLS - MP2762_VCELL_MIN_UV) / MP2762_VCELL_STEP_UV;
	union power_supply_propval cur;
	u32 ilim = mp->ilim_ua;
	int ret;

	/*
	 * Never draw more than the source agreed to: a PD adapter may cut its
	 * output when the sink exceeds the contract. CURRENT_MAX is 0 when the
	 * port has no PD contract and only default USB Rp; then keep ILIM and
	 * rely on the chip input voltage regulation (REG01).
	 */
	if (mp->input &&
	    !power_supply_get_property(mp->input, POWER_SUPPLY_PROP_CURRENT_MAX, &cur) &&
	    cur.intval >= MP2762_CUR_STEP_UA && cur.intval < ilim)
		ilim = cur.intval;
	if (ilim != mp->ilim_eff) {
		dev_info(&mp->client->dev, "input current limit %u uA\n", ilim);
		mp->ilim_eff = ilim;
	}

	ret = mp2762_update(mp, MP2762_REG_ILIM, MP2762_CUR_MASK, ilim / MP2762_CUR_STEP_UA);
	if (ret)
		return ret;
	ret = mp2762_update(mp, MP2762_REG_ICHG, MP2762_CUR_MASK, mp->ichg_ua / MP2762_CUR_STEP_UA);
	if (ret)
		return ret;
	ret = mp2762_update(mp, MP2762_REG_VFLOAT, MP2762_VFLOAT_MASK, code << 1);
	if (ret)
		return ret;
	return mp2762_update(mp, MP2762_REG_CTRL, MP2762_CHG_EN,
			     (mp->user_inhibit || mp->thr_inhibit) ? 0 : MP2762_CHG_EN);
}

static int mp2762_otg_enable(struct regulator_dev *rdev)
{
	struct mp2762 *mp = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&mp->lock);
	ret = mp2762_update(mp, MP2762_REG_CTRL, MP2762_OTG_EN | MP2762_OTG_PIN_SEL, MP2762_OTG_EN);
	mutex_unlock(&mp->lock);
	return ret;
}

static int mp2762_otg_disable(struct regulator_dev *rdev)
{
	struct mp2762 *mp = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&mp->lock);
	ret = mp2762_update(mp, MP2762_REG_CTRL, MP2762_OTG_EN | MP2762_OTG_PIN_SEL,
			    MP2762_OTG_PIN_SEL);
	mutex_unlock(&mp->lock);
	return ret;
}

static int mp2762_otg_is_enabled(struct regulator_dev *rdev)
{
	struct mp2762 *mp = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&mp->lock);
	ret = mp2762_read(mp, MP2762_REG_CTRL);
	mutex_unlock(&mp->lock);
	return ret < 0 ? ret : !!(ret & MP2762_OTG_EN);
}

static int mp2762_otg_set_current_limit(struct regulator_dev *rdev, int min_uA, int max_uA)
{
	struct mp2762 *mp = rdev_get_drvdata(rdev);
	u32 code = min_t(u32, max_uA / MP2762_IOTG_STEP_UA, MP2762_IOTG_MASK);
	int ret;

	if (code * MP2762_IOTG_STEP_UA < min_uA)
		return -EINVAL;
	mutex_lock(&mp->lock);
	ret = mp2762_update(mp, MP2762_REG_IOTG, MP2762_IOTG_MASK, code);
	mutex_unlock(&mp->lock);
	return ret;
}

static int mp2762_otg_get_current_limit(struct regulator_dev *rdev)
{
	struct mp2762 *mp = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&mp->lock);
	ret = mp2762_read(mp, MP2762_REG_IOTG);
	mutex_unlock(&mp->lock);
	return ret < 0 ? ret : (ret & MP2762_IOTG_MASK) * MP2762_IOTG_STEP_UA;
}

static const struct regulator_ops mp2762_otg_ops = {
	.enable = mp2762_otg_enable,
	.disable = mp2762_otg_disable,
	.is_enabled = mp2762_otg_is_enabled,
	.set_current_limit = mp2762_otg_set_current_limit,
	.get_current_limit = mp2762_otg_get_current_limit,
};

static const struct regulator_desc mp2762_otg_desc = {
	.name = "mp2762-otg-vbus",
	.of_match = of_match_ptr("usb-otg-vbus"),
	.ops = &mp2762_otg_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.n_voltages = 1,
	.fixed_uV = 5000000,	/* REG06 default */
};

static void mp2762_poll(struct work_struct *work)
{
	struct mp2762 *mp = container_of(work, struct mp2762, work.work);
	union power_supply_propval cap;
	bool changed = false;

	mutex_lock(&mp->lock);
	if (!mp->input && !mp->no_input) {
		struct power_supply *in =
			power_supply_get_by_reference(dev_fwnode(&mp->client->dev), "mps,input-port");

		if (IS_ERR(in)) {
			WRITE_ONCE(mp->no_input, true);
		} else if (in) {
			WRITE_ONCE(mp->input, in);
			dev_info(&mp->client->dev, "input supply %s\n", in->desc->name);
		}
	}
	if (mp->gauge && !power_supply_get_property(mp->gauge, POWER_SUPPLY_PROP_CAPACITY, &cap)) {
		bool inhibit = mp->thr_inhibit;

		if (mp->end >= 100)
			inhibit = false;
		else if (cap.intval >= mp->end)
			inhibit = true;
		else if (cap.intval <= mp->start)
			inhibit = false;
		if (inhibit != mp->thr_inhibit) {
			mp->thr_inhibit = inhibit;
			changed = true;
			dev_info(&mp->client->dev, "capacity %d%%: charging %s\n",
				 cap.intval, inhibit ? "stopped" : "resumed");
		}
	}
	if (mp2762_apply(mp))
		dev_warn_ratelimited(&mp->client->dev, "failed to apply settings\n");
	mutex_unlock(&mp->lock);

	if (changed)
		power_supply_changed(mp->psy);
	schedule_delayed_work(&mp->work, msecs_to_jiffies(MP2762_POLL_MS));
}

/* Re-apply right away when the PD contract changes. */
static int mp2762_psy_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct mp2762 *mp = container_of(nb, struct mp2762, nb);
	struct power_supply *psy = data;
	struct power_supply *in = READ_ONCE(mp->input);

	/* Until the port is found, any new or changed supply may be it. */
	if (psy && (psy == in || (!in && !READ_ONCE(mp->no_input))))
		mod_delayed_work(system_wq, &mp->work, 0);
	return NOTIFY_OK;
}

static enum power_supply_property mp2762_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int mp2762_get(struct power_supply *psy, enum power_supply_property psp,
		      union power_supply_propval *val)
{
	struct mp2762 *mp = power_supply_get_drvdata(psy);
	int st, ret = 0;

	mutex_lock(&mp->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		st = mp2762_read(mp, MP2762_REG_STAT);
		if (st < 0) {
			ret = st;
			break;
		}
		if (psp == POWER_SUPPLY_PROP_ONLINE) {
			val->intval = !!(st & MP2762_STAT_PG);
		} else if (psp == POWER_SUPPLY_PROP_CHARGE_TYPE) {
			switch (FIELD_GET(MP2762_STAT_CHG, st)) {
			case MP2762_CHG_PRE:
				val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
				break;
			case MP2762_CHG_FAST:
				val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
				break;
			default:
				val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			}
		} else if (!(st & MP2762_STAT_PG)) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		} else {
			switch (FIELD_GET(MP2762_STAT_CHG, st)) {
			case MP2762_CHG_PRE:
			case MP2762_CHG_FAST:
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
				break;
			case MP2762_CHG_DONE:
				val->intval = POWER_SUPPLY_STATUS_FULL;
				break;
			default:
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
			}
		}
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		st = mp2762_read(mp, MP2762_REG_FAULT);
		if (st < 0) {
			ret = st;
			break;
		}
		if (st & BIT(3))
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else if ((st & GENMASK(5, 4)) == BIT(5))
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if ((st & GENMASK(5, 4)) == GENMASK(5, 4))
			val->intval = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
		else if ((st & GENMASK(2, 0)) == BIT(2))
			val->intval = POWER_SUPPLY_HEALTH_HOT;
		else if ((st & GENMASK(2, 0)) == BIT(0))
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = mp->user_inhibit ? POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE
					       : POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		st = mp2762_read(mp, MP2762_REG_VFLOAT);
		if (st < 0) {
			ret = st;
			break;
		}
		val->intval = (MP2762_VCELL_MIN_UV +
			       FIELD_GET(MP2762_VFLOAT_MASK, st) * MP2762_VCELL_STEP_UV) * MP2762_CELLS;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		st = mp2762_read(mp, psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ?
				 MP2762_REG_ILIM : MP2762_REG_ICHG);
		if (st < 0) {
			ret = st;
			break;
		}
		val->intval = (st & MP2762_CUR_MASK) * MP2762_CUR_STEP_UA;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = mp->start;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = mp->end;
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&mp->lock);
	return ret;
}

static int mp2762_set(struct power_supply *psy, enum power_supply_property psp,
		      const union power_supply_propval *val)
{
	struct mp2762 *mp = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&mp->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
			mp->user_inhibit = false;
		else if (val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
			mp->user_inhibit = true;
		else
			ret = -EINVAL;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (val->intval < MP2762_VPACK_MIN_UV || val->intval > MP2762_VPACK_MAX_UV)
			ret = -EINVAL;
		else
			mp->vfloat_uv = val->intval;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (val->intval < MP2762_CUR_STEP_UA || val->intval > MP2762_ICHG_MAX_UA)
			ret = -EINVAL;
		else
			mp->ichg_ua = val->intval;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (val->intval < MP2762_CUR_STEP_UA || val->intval > MP2762_ILIM_MAX_UA)
			ret = -EINVAL;
		else
			mp->ilim_ua = val->intval;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval >= mp->end)
			ret = -EINVAL;
		else
			mp->start = val->intval;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval <= mp->start || val->intval > 100)
			ret = -EINVAL;
		else
			mp->end = val->intval;
		break;
	default:
		ret = -EINVAL;
	}
	if (!ret)
		ret = mp2762_apply(mp);
	mutex_unlock(&mp->lock);

	if (!ret)
		mod_delayed_work(system_wq, &mp->work, 0);
	return ret;
}

static int mp2762_writeable(struct power_supply *psy, enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT ||
	       psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static const struct power_supply_desc mp2762_desc = {
	.name = "mp2762-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = mp2762_props,
	.num_properties = ARRAY_SIZE(mp2762_props),
	.get_property = mp2762_get,
	.set_property = mp2762_set,
	.property_is_writeable = mp2762_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

static int mp2762_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = {};
	struct regulator_config rcfg = {};
	struct regulator_dev *rdev;
	struct mp2762 *mp;
	int ret;

	mp = devm_kzalloc(dev, sizeof(*mp), GFP_KERNEL);
	if (!mp)
		return -ENOMEM;
	mp->client = client;
	mutex_init(&mp->lock);
	i2c_set_clientdata(client, mp);

	ret = mp2762_read(mp, MP2762_REG_STAT);
	if (ret < 0)
		return dev_err_probe(dev, ret, "chip not responding\n");

	mp->vfloat_uv = clamp_t(u32, vfloat_uv, MP2762_VPACK_MIN_UV, MP2762_VPACK_MAX_UV);
	mp->ichg_ua = clamp_t(u32, ichg_ua, MP2762_CUR_STEP_UA, MP2762_ICHG_MAX_UA);
	mp->ilim_ua = clamp_t(u32, ilim_ua, MP2762_CUR_STEP_UA, MP2762_ILIM_MAX_UA);
	mp->end = min_t(u32, end_threshold, 100);
	mp->start = start_threshold < mp->end ? start_threshold : mp->end - 1;

	mp->gauge = devm_power_supply_get_by_reference(dev, "mps,fuel-gauge");
	if (IS_ERR(mp->gauge)) {
		dev_warn(dev, "no fuel gauge, thresholds disabled\n");
		mp->gauge = NULL;
	} else if (!mp->gauge) {
		return -EPROBE_DEFER;
	}

	cfg.drv_data = mp;
	cfg.fwnode = dev_fwnode(dev);
	mp->psy = devm_power_supply_register(dev, &mp2762_desc, &cfg);
	if (IS_ERR(mp->psy))
		return dev_err_probe(dev, PTR_ERR(mp->psy), "failed to register psy\n");

	rcfg.dev = dev;
	rcfg.driver_data = mp;
	rdev = devm_regulator_register(dev, &mp2762_otg_desc, &rcfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev), "failed to register OTG regulator\n");

	ret = devm_delayed_work_autocancel(dev, &mp->work, mp2762_poll);
	if (ret)
		return ret;

	mutex_lock(&mp->lock);
	ret = mp2762_apply(mp);
	mutex_unlock(&mp->lock);
	if (ret)
		return dev_err_probe(dev, ret, "failed to apply settings\n");

	mp->nb.notifier_call = mp2762_psy_notify;
	ret = power_supply_reg_notifier(&mp->nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register psy notifier\n");
	dev_info(dev, "float %u uV, ichg %u uA, ilim %u uA, thresholds %u-%u%%\n", mp->vfloat_uv,
		 mp->ichg_ua, mp->ilim_ua, mp->start, mp->end);
	schedule_delayed_work(&mp->work, 0);
	return 0;
}

/* Leave the charger enabled when the driver goes away. */
static void mp2762_remove(struct i2c_client *client)
{
	struct mp2762 *mp = i2c_get_clientdata(client);

	power_supply_unreg_notifier(&mp->nb);
	cancel_delayed_work_sync(&mp->work);
	if (mp->input)
		power_supply_put(mp->input);
	mp2762_update(mp, MP2762_REG_CTRL, MP2762_CHG_EN | MP2762_OTG_EN | MP2762_OTG_PIN_SEL,
		      MP2762_CHG_EN | MP2762_OTG_PIN_SEL);
}

static const struct of_device_id mp2762_of_match[] = {
	{ .compatible = "mps,mp2762" },
	{ .compatible = "mps,mp2650" },
	{ }
};
MODULE_DEVICE_TABLE(of, mp2762_of_match);

static const struct i2c_device_id mp2762_id[] = {
	{ "mp2762" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mp2762_id);

static struct i2c_driver mp2762_driver = {
	.driver = {
		.name = "mp2762-charger",
		.of_match_table = mp2762_of_match,
	},
	.probe = mp2762_probe,
	.remove = mp2762_remove,
	.id_table = mp2762_id,
};
module_i2c_driver(mp2762_driver);

MODULE_DESCRIPTION("MPS MP2762A/MP2650 2S charger driver");
MODULE_LICENSE("GPL");
