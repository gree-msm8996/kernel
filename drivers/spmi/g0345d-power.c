// SPDX-License-Identifier: GPL-2.0
/* RAM diagnostic. Fixed read list only, no PMIC writes or IRQ requests. */
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

struct probe_state {
	struct delayed_work work;
	struct platform_device *sdev;
	struct regmap *map;
	unsigned int samples;
	struct power_supply *psy;
	struct mutex lock;
	s8 cal[6];
	int uv, ua;
	unsigned long expires;
	bool valid;
};

static enum power_supply_property props[] = {
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_STATUS,
};

static int battery_get(struct power_supply *psy, enum power_supply_property prop,
		       union power_supply_propval *v)
{
	struct probe_state *p = power_supply_get_drvdata(psy);
	int rc = 0;

	mutex_lock(&p->lock);
	if (!p->valid || time_after_eq(jiffies, p->expires)) {
		rc = -ENODATA;
		goto out;
	}
	switch (prop) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		v->intval = p->uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		v->intval = p->ua;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		/* Net cell direction only. Do not infer termination or full SOC. */
		if (p->ua < -50000)
			v->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (p->ua > 50000)
			v->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			v->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	default:
		rc = -EINVAL;
	}
out:
	mutex_unlock(&p->lock);
	return rc;
}

static const struct power_supply_desc battery_desc = {
	.name = "g0345d-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = props,
	.num_properties = ARRAY_SIZE(props),
	.get_property = battery_get,
};

static void publish(struct probe_state *p, u8 en, const u8 *b)
{
	int i = (p->cal[5] & 1) ? 1 : 3;

	mutex_lock(&p->lock);
	p->valid = en == 0x80 && b[0] == b[2] && b[1] == b[3];
	if (p->valid) {
		p->uv = (b[0] + 2) * 39000 * (100 + p->cal[0] * 32 / 128) / 100;
		/* P8 IBAT is discharge-positive. Linux expects charge-positive. */
		p->ua = -(((s8)b[1] * 39000 + p->cal[i + 1] * 1200) *
			  (100 + p->cal[i] * 32 / 128) / 100);
		p->expires = jiffies + 13 * HZ;
	}
	mutex_unlock(&p->lock);
	power_supply_changed(p->psy);
}

static void power_sample(struct work_struct *work)
{
	struct probe_state *p = container_of(to_delayed_work(work), struct probe_state, work);
	struct platform_device *s = p->sdev;
	u8 usb, chg, bat, soc[2], icl1, icl2, rt, bcl_en, vfloat, bcl[4];
	int rc;
	u16 addr;

#define SAMPLE(a, b, n) do { addr = (a); rc = regmap_bulk_read(p->map, addr, (b), n); if (rc) goto fail; } while (0)
	SAMPLE(0x1310, &usb, 1);
	SAMPLE(0x100e, &chg, 1);
	SAMPLE(0x1210, &bat, 1);
	SAMPLE(0x4009, soc, 2);
	SAMPLE(0x1307, &icl1, 1);
	SAMPLE(0x1309, &icl2, 1);
	SAMPLE(0x1010, &rt, 1);
	SAMPLE(0x4246, &bcl_en, 1);
	SAMPLE(0x4254, bcl, 4);
	SAMPLE(0x10f4, &vfloat, 1);
#undef SAMPLE
	dev_info(&s->dev, "P8POWER n=%u usb=%02x chg=%02x bat=%02x soc=%02x/%02x\n",
		 ++p->samples, usb, chg, bat, soc[0], soc[1]);
	dev_info(&s->dev, "P8ICL n=%u icl1=%02x icl2=%02x rt=%02x\n",
		 p->samples, icl1, icl2, rt);
	dev_info(&s->dev, "P8BCL n=%u en=%02x vbat=%02x/%02x ibat=%02x/%02x\n",
		 p->samples, bcl_en, bcl[0], bcl[2], bcl[1], bcl[3]);
	dev_info(&s->dev, "L060VFLOAT n=%u cfg=%02x\n", p->samples, vfloat);
	publish(p, bcl_en, bcl);
	schedule_delayed_work(&p->work, 10 * HZ);
	return;
fail:
	publish(p, 0, bcl);
	dev_err(&s->dev, "P8POWER stopped addr=%04x rc=%d\n", addr, rc);
}

static int power_probe(struct platform_device *s)
{
	struct probe_state *p;
	struct power_supply_config cfg = {};
	u8 id[2], bcl_id[2], bcl_en, bcl_cal[6];
	int rc;

	if (!of_machine_is_compatible("gree,g0345d") || !dev_get_regmap(s->dev.parent, NULL) || !of_device_is_compatible(s->dev.parent->of_node, "qcom,spmi-pmic"))
		return -ENODEV;
	rc = regmap_bulk_read(dev_get_regmap(s->dev.parent, NULL), 0x104, id, 2);
	if (rc)
		return dev_err_probe(&s->dev, rc, "P8POWER identity read failed\n");
	dev_info(&s->dev, "P8POWER type=%02x subtype=%02x\n", id[0], id[1]);
	if (id[0] != 0x51 || (id[1] != 0x13 && id[1] != 0x0a))
		return -ENODEV;
	rc = regmap_bulk_read(dev_get_regmap(s->dev.parent, NULL), 0x4204, bcl_id, 2);
	if (rc)
		return dev_err_probe(&s->dev, rc, "P8BCL identity read failed\n");
	rc = regmap_bulk_read(dev_get_regmap(s->dev.parent, NULL), 0x4246, &bcl_en, 1);
	if (rc)
		return dev_err_probe(&s->dev, rc, "P8BCL enable read failed\n");
	rc = regmap_bulk_read(dev_get_regmap(s->dev.parent, NULL), 0x4260, bcl_cal, 6);
	if (rc)
		return dev_err_probe(&s->dev, rc, "P8BCL cal read failed\n");
	dev_info(&s->dev, "P8BCLCAL id=%02x/%02x en=%02x cal=%02x,%02x,%02x,%02x,%02x,%02x\n",
		 bcl_id[0], bcl_id[1], bcl_en,
		 bcl_cal[0], bcl_cal[1], bcl_cal[2], bcl_cal[3], bcl_cal[4], bcl_cal[5]);
	p = devm_kzalloc(&s->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->sdev = s;
	p->map = dev_get_regmap(s->dev.parent, NULL);
	if (bcl_id[0] != 0x0d || bcl_id[1] != 0x0b || bcl_en != 0x80)
		return -ENODEV;
	memcpy(p->cal, bcl_cal, sizeof(bcl_cal));
	mutex_init(&p->lock);
	cfg.drv_data = p;
	p->psy = devm_power_supply_register(&s->dev, &battery_desc, &cfg);
	if (IS_ERR(p->psy))
		return PTR_ERR(p->psy);
	INIT_DELAYED_WORK(&p->work, power_sample);
	dev_set_drvdata(&s->dev, p);
	schedule_delayed_work(&p->work, 5 * HZ);
	return 0;
}

static void power_remove(struct platform_device *s)
{
	struct probe_state *p = dev_get_drvdata(&s->dev);

	cancel_delayed_work_sync(&p->work);
}
static const struct of_device_id power_ids[] = {
	{ .compatible = "gree,g0345d-power-ro" }, {}
};
static struct platform_driver power_driver = {
	.driver = { .name = "g0345d-power-ro", .of_match_table = power_ids },
	.probe = power_probe,
	.remove = power_remove,
};
module_platform_driver(power_driver);
MODULE_LICENSE("GPL");
