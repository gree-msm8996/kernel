#include <linux/suspend.h>
// SPDX-License-Identifier: GPL-2.0
/* RAM diagnostic. One-shot 500 mA USB2 configured test, masked bit only. */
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
	int percent; bool valid,changed,used,eligible,retry,dropped,resumed,waiting; bool unplugged,plug_pending; unsigned long plug_after,settle,wait_end; unsigned int rearms; u64 deadline_ns;
 struct delayed_work guard;
 unsigned long until;
 int budget; struct notifier_block pm_nb;
};

static enum power_supply_property props[] = {
	POWER_SUPPLY_PROP_CAPACITY, POWER_SUPPLY_PROP_VOLTAGE_NOW,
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
	case POWER_SUPPLY_PROP_CAPACITY: if (p->percent < 0) rc=-ENODATA; else v->intval=p->percent; break; case POWER_SUPPLY_PROP_VOLTAGE_NOW:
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

static void sdp_auto(struct probe_state *p);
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
 if(bcl_en==0x80 && (bcl[0]!=bcl[2] || bcl[1]!=bcl[3])){
  dev_info(&s->dev,"L087 BCL torn pair, verifying again\n");
  SAMPLE(0x4246, &bcl_en, 1);
  SAMPLE(0x4254, bcl, 4);
 }

	SAMPLE(0x10f4, &vfloat, 1);
#undef SAMPLE
 {
  unsigned int cmd=0,cfg=0,rt=0,chg=0,icl=0,r07=0,r08=0,r0a=0,r0b=0,r10=0,f2=0,f6=0;
  if(!regmap_read(p->map,0x1340,&cmd) && !regmap_read(p->map,0x13f4,&cfg))
   dev_info(&s->dev,"L076 USB n=%u cmd=%02x cfg=%02x\n",p->samples+1,cmd,cfg);
  regmap_read(p->map,0x1010,&rt);
  regmap_read(p->map,0x100e,&chg);
  regmap_read(p->map,0x1309,&icl);
  regmap_read(p->map,0x1307,&r07);
  regmap_read(p->map,0x1308,&r08);
  regmap_read(p->map,0x130a,&r0a);
  regmap_read(p->map,0x130b,&r0b);
  regmap_read(p->map,0x1310,&r10);
  regmap_read(p->map,0x13f2,&f2);
  regmap_read(p->map,0x13f6,&f6);
  dev_info(&s->dev,"L108 CHG n=%u cmd=%02x cfg=%02x rt=%02x chg=%02x icl=%02x r07=%02x r08=%02x r0a=%02x r0b=%02x r10=%02x f2=%02x f6=%02x\n",
   p->samples+1,cmd,cfg,rt,chg,icl,r07,r08,r0a,r0b,r10,f2,f6);
 }

	dev_info(&s->dev, "P8POWER n=%u usb=%02x chg=%02x bat=%02x soc=%02x/%02x\n",
		 ++p->samples, usb, chg, bat, soc[0], soc[1]);
	dev_info(&s->dev, "P8ICL n=%u icl1=%02x icl2=%02x rt=%02x\n",
		 p->samples, icl1, icl2, rt);
	dev_info(&s->dev, "P8BCL n=%u en=%02x vbat=%02x/%02x ibat=%02x/%02x\n",
		 p->samples, bcl_en, bcl[0], bcl[2], bcl[1], bcl[3]);
	dev_info(&s->dev, "L060VFLOAT n=%u cfg=%02x\n", p->samples, vfloat);
	mutex_lock(&p->lock); p->percent = soc[0]==soc[1] ? DIV_ROUND_CLOSEST((int)soc[0]*100,255) : -1; mutex_unlock(&p->lock); publish(p, bcl_en, bcl);
 sdp_auto(p);
	schedule_delayed_work(&p->work, 10 * HZ);
	return;
fail:
	publish(p, 0, bcl);
	dev_err(&s->dev, "P8POWER stopped addr=%04x rc=%d\n", addr, rc);
}


/* Temporary USB2 SDP diagnostic. No high-current mode, override or voltage changes. */
static enum power_supply_property usb_props[] = { POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT };
static void sdp_restore(struct probe_state *p)
{
 unsigned int cmd;
 if (!p->changed) return;
 if (!regmap_update_bits(p->map,0x1340,BIT(1),0) &&
     !regmap_read(p->map,0x1340,&cmd) && !(cmd & BIT(1))) {
  p->changed=false;
  dev_info(&p->sdev->dev,"L076 restored cmd=%02x\n",cmd);
 } else {
  dev_err(&p->sdev->dev,"L076 restore failed\n");
  mod_delayed_work(system_wq,&p->guard,HZ);
 }
}
static bool sdp_ok(struct probe_state *p,unsigned int expected)
{
 unsigned int cmd,cfg,usb,bat,icl,chg,rt;
 if(regmap_read(p->map,0x1010,&rt) || regmap_read(p->map,0x1340,&cmd) || regmap_read(p->map,0x13f4,&cfg) ||
    regmap_read(p->map,0x1310,&usb) || regmap_read(p->map,0x1210,&bat) ||
    regmap_read(p->map,0x1309,&icl) || regmap_read(p->map,0x100e,&chg)){
  dev_err(&p->sdev->dev,"L076 status read failed\n");
  return false;
 }
 /* Start only from the measured USB2 baseline. Keep fast phase,
  * no hold-off and unchanged battery and charger real-time flags.
  * Allow the observed transition only after changing the selector. */
 if(p->budget!=500000 || cmd!=expected || cfg!=0x19 || usb!=4 || bat || rt!=0x10 ||
    (expected==8 && (icl!=0x16 || chg!=0x85)) ||
    (expected==10 && ((icl!=0x16 && icl!=0x26) ||
                      (chg!=0x85 && chg!=0x05))) ||
    (expected!=8 && expected!=10)){
  dev_err(&p->sdev->dev,"L076 check cmd=%02x cfg=%02x usb=%02x bat=%02x icl=%02x chg=%02x rt=%02x budget=%d\n",
   cmd,cfg,usb,bat,icl,chg,rt,p->budget);
  return false;
 }
 return true;
}
static void sdp_guard(struct work_struct *work)
{
 struct probe_state *p=container_of(to_delayed_work(work),struct probe_state,guard);
 mutex_lock(&p->lock);
 if(p->changed){
  if(!p->valid || time_after_eq(jiffies,p->expires) || p->uv<=3500000 || p->uv>=4200000 || time_after_eq(jiffies,p->until) || ktime_get_boottime_ns()>=p->deadline_ns || !sdp_ok(p,0x0a)) sdp_restore(p);
  else schedule_delayed_work(&p->guard,HZ);
 }
 mutex_unlock(&p->lock);
}
static int usb_get(struct power_supply *psy,enum power_supply_property prop,union power_supply_propval *v)
{
 struct probe_state *p=power_supply_get_drvdata(psy);
 v->intval=READ_ONCE(p->budget);
 return 0;
}
/* Arm only after removal of the PC budget and a new 500 mA
 * configuration. A fault on a still configured port stays latched. */
static void sdp_reconnect(struct probe_state *p, int ua)
{
 if (!p->eligible || p->waiting || p->retry)
  return;
 if (p->budget==500000 && ua>=0 && ua<500000 && (p->changed || p->used))
  p->unplugged=true;
 if (p->budget!=500000 && ua==500000 && !p->changed) {
  p->unplugged=false;
  p->resumed=false;
  p->used=false;
  p->plug_after=jiffies+5*HZ;
  p->plug_pending=true;
  dev_info(&p->sdev->dev,"L109 pc replug armed\n");
 }
}
static void sdp_budget(struct probe_state *p,int ua)
{
 sdp_reconnect(p,ua);
 if(p->retry && !ua)p->dropped=true;
 if(p->resumed && ua!=500000)p->used=true;
 if(p->waiting && (!ua || time_after_eq(jiffies,p->wait_end)))p->waiting=false;
 if(p->waiting && ua==500000){
  p->waiting=false;
  p->settle=jiffies+12*HZ;
  p->resumed=true;
  p->used=false;
  dev_info(&p->sdev->dev,"L076 late USB reconfiguration\n");
 }
 if (p->plug_pending && ua!=500000) { p->plug_pending=false; }
 p->budget=ua;
 dev_info(&p->sdev->dev,"L076 budget=%d\n",ua);
 if(ua!=500000)sdp_restore(p);
}
static int usb_set(struct power_supply *psy,enum power_supply_property prop,const union power_supply_propval *v)
{
 struct probe_state *p=power_supply_get_drvdata(psy);
 if(prop!=POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)return -EINVAL;
 mutex_lock(&p->lock);
 sdp_budget(p,v->intval);
 mutex_unlock(&p->lock);
 return 0;
}
static const struct power_supply_desc sdp_desc={
 .name="g0345d-sdp",.type=POWER_SUPPLY_TYPE_USB,
 .properties=usb_props,.num_properties=ARRAY_SIZE(usb_props),
 .get_property=usb_get,.set_property=usb_set
};
static ssize_t pulse_store(struct device *dev,struct device_attribute *attr,const char *buf,size_t count)
{
 struct probe_state *p=dev_get_drvdata(dev);
 int rc=-EPERM;
 mutex_lock(&p->lock);
 if(sysfs_streq(buf,"stop")){
  p->unplugged=false; p->plug_pending=false; p->waiting=false; p->retry=false; p->used=true;
  sdp_restore(p);
  rc=p->changed?-EIO:0;
 } else if(sysfs_streq(buf,"test_drop")){
  p->unplugged=false; p->plug_pending=false; p->waiting=false; p->retry=false; p->used=true;
  sdp_budget(p,0);
  rc=p->changed?-EIO:0;
 }
 mutex_unlock(&p->lock);
 return rc?rc:count;
}
static void sdp_auto(struct probe_state *p)
{
 struct device *dev=&p->sdev->dev;
 int rc;
 mutex_lock(&p->lock);
 /* A fresh validated battery sample renews only an existing SDP
  * selection. Expired leases never renew. No fallback to high current. */
 if(p->changed && p->eligible && p->budget==500000 && p->valid &&
    time_before(jiffies,p->expires) && time_before(jiffies,p->until) &&
    ktime_get_boottime_ns()<p->deadline_ns && p->uv>3500000 && p->uv<4200000 &&
    sdp_ok(p,10)){
  p->until=jiffies+30*HZ;
  p->deadline_ns=ktime_get_boottime_ns()+30ULL*NSEC_PER_SEC;
 }
 if(p->eligible && (!p->plug_pending || time_after_eq(jiffies,p->plug_after)) && p->budget==500000 && !p->used && p->valid &&
           time_before(jiffies,p->expires) && p->uv>3500000 && p->uv<4200000 &&
           p->samples>=3 && (!p->resumed || (time_after_eq(jiffies,p->settle) && (time_before(jiffies,p->until) && ktime_get_boottime_ns()<p->deadline_ns))) && sdp_ok(p,8)){
  p->unplugged=false; p->plug_pending=false; p->waiting=false; p->retry=false; p->used=true;
  if(!p->resumed){
   p->until=jiffies+30*HZ;
   p->deadline_ns=ktime_get_boottime_ns()+30ULL*NSEC_PER_SEC;
  } else {
   p->rearms++;
   dev_info(dev,"L076 rearm attempt=%u\n",p->rearms);
  }
  p->changed=true;
  schedule_delayed_work(&p->guard,HZ);
  rc=regmap_update_bits(p->map,0x1340,BIT(1),BIT(1));
  if(rc)dev_err(dev,"L076 command failed rc=%d\n",rc);
  if(rc || !sdp_ok(p,10)){sdp_restore(p);}
  else dev_info(dev,"L076 USB2 configured auto cmd=0a\n");
 }
 mutex_unlock(&p->lock);
}
static DEVICE_ATTR_WO(pulse);
static void sdp_shutdown(struct platform_device *s)
{
 struct probe_state *p=dev_get_drvdata(&s->dev);
 if (!p || of_device_is_compatible(s->dev.of_node, "gree,g0345d-pmic3-ro")) return;
 mutex_lock(&p->lock);
 p->unplugged=false; p->plug_pending=false; p->waiting=false; p->retry=false; p->used=true;
 sdp_restore(p);
 mutex_unlock(&p->lock);
}

static int sdp_pm(struct notifier_block *nb,unsigned long event,void *unused)
{
 struct probe_state *p=container_of(nb,struct probe_state,pm_nb);
 bool failed;
 if(event==PM_POST_SUSPEND){
  mutex_lock(&p->lock);
  if(p->retry && p->dropped && !p->changed && p->budget!=500000){
   p->waiting=true;
   p->wait_end=jiffies+5*HZ;
  }
  if(p->retry && p->dropped && !p->changed && p->budget==500000){
   p->settle=jiffies+12*HZ;
   p->resumed=true;
   p->used=false;
   dev_info(&p->sdev->dev,"L076 reconfigured, waiting for fresh sample\n");
  }
  p->retry=false;
  mutex_unlock(&p->lock);
  return NOTIFY_OK;
 }
 if(event!=PM_SUSPEND_PREPARE)return NOTIFY_DONE;
 mutex_lock(&p->lock);
 p->waiting=false;
 p->retry=p->changed && p->rearms<3 && (time_before(jiffies,p->until) && ktime_get_boottime_ns()<p->deadline_ns) && sdp_ok(p,10);
 p->dropped=false;
 p->used=true;
 sdp_restore(p);
 if(p->changed)p->retry=false;
 failed=p->changed;
 mutex_unlock(&p->lock);
 return failed ? NOTIFY_BAD : NOTIFY_OK;
}
static void sdp_unregister(void *data)
{
 struct probe_state *p=data;
 unregister_pm_notifier(&p->pm_nb);
}

/* G0345D PMI8994 pmic@3: safe torch (0xd300, <=100mA) and ERM vibrator (0xc000, <=500ms). */
#include <linux/leds.h>
struct g3_pmic3 {
 struct device *dev;
 struct regmap *map;
 struct mutex lock;
 struct delayed_work vibe_off;
 struct delayed_work torch_keep;
 unsigned int torch_val;
 struct led_classdev torch;
 struct led_classdev vibe;
 bool has_hap;
 bool has_flash;
 char last_dbg[256];
};
static struct g3_pmic3 *g3_pmic3_inst;
static ssize_t hap_dbg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct g3_pmic3 *m = g3_pmic3_inst;
 u8 hi[128]={};
 int pos=0, i;
 if (!m || !m->has_hap) return -ENODEV;
 for (i=0; i<128; i+=16) regmap_bulk_read(m->map, 0xc080+i, hi+i, 16);
 for (i=0; i<128; i+=16)
  pos += sysfs_emit_at(buf, pos, "%02x: %*phN\n", 0x80+i, 16, hi+i);
 pos += sysfs_emit_at(buf, pos, "last=%s\n", m->last_dbg);
 return pos;
}
static DEVICE_ATTR_RO(hap_dbg);
static void g3_hap_stop(struct g3_pmic3 *m)
{
 if (!m->has_hap) return;
 regmap_write(m->map, 0xc070, 0x00);
 regmap_write(m->map, 0xc046, 0x00);
}
static void g3_hap_work(struct work_struct *w)
{
 struct g3_pmic3 *m = container_of(to_delayed_work(w), struct g3_pmic3, vibe_off);
 mutex_lock(&m->lock);
 g3_hap_stop(m);
 mutex_unlock(&m->lock);
}
static void g3_hap_pulse(struct g3_pmic3 *m, unsigned int ms)
{
 if (!m->has_hap) return;
 if (ms == 0) {
  cancel_delayed_work_sync(&m->vibe_off);
  mutex_lock(&m->lock);
  g3_hap_stop(m);
  mutex_unlock(&m->lock);
  return;
 }
 if (ms < 10) ms = 10;
 if (ms > 500) ms = 500;
 cancel_delayed_work_sync(&m->vibe_off);
 mutex_lock(&m->lock);
 int rc_sc, rc_act, rc_vm, rc_en, rc_pl;
 rc_sc = regmap_write(m->map, 0xc05b, 0x01);
 regmap_write(m->map, 0xc05b, 0x00);
 regmap_write(m->map, 0xc048, 0x01); /* EN_CTL3 / ERM */
 rc_act = regmap_write(m->map, 0xc04c, 0x01); /* ACT_TYPE = ERM */
 rc_vm = regmap_write(m->map, 0xc051, 0x38); /* VMAX_CFG = 28<<1 ~= 3.25V */
 regmap_write(m->map, 0xc052, 0x01); /* ILIM_CFG */
 rc_en = regmap_write(m->map, 0xc046, 0x80); /* EN_CTL = HAP_EN */
 rc_pl = regmap_write(m->map, 0xc070, 0x80); /* PLAY_REG = PLAY */
 {
  u8 st[4]={}, cfg[16]={}, pl[4]={};
  unsigned int r70=0;
  regmap_read(m->map, 0xc070, &r70);
  regmap_bulk_read(m->map, 0xc00a, st, 4);
  regmap_bulk_read(m->map, 0xc046, cfg, 16);
  regmap_bulk_read(m->map, 0xc070, pl, 4);
  snprintf(m->last_dbg, sizeof(m->last_dbg), "rc=%d,%d,%d,%d,%d r70=%02x st=%*phN cfg=%*phN pl=%*phN",
   rc_sc, rc_act, rc_vm, rc_en, rc_pl, r70, 4, st, 16, cfg, 4, pl);
 }
 mutex_unlock(&m->lock);
 dev_info(m->dev, "L118 vibe pulse %u ms %s\n", ms, m->last_dbg);
 schedule_delayed_work(&m->vibe_off, msecs_to_jiffies(ms));
}
static int g3_vibe_set(struct led_classdev *cdev, enum led_brightness b)
{
 struct g3_pmic3 *m = container_of(cdev, struct g3_pmic3, vibe);
 g3_hap_pulse(m, b ? (unsigned int)b : 0);
 return 0;
}
static ssize_t torch_dbg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct g3_pmic3 *m = g3_pmic3_inst;
 u8 sts[8]={}, cfg[16]={};
 if (!m || !m->has_flash) return -ENODEV;
 regmap_bulk_read(m->map, 0xd308, sts, 8);
 regmap_bulk_read(m->map, 0xd340, cfg, 16);
 return sysfs_emit(buf, "sts=%*phN cfg=%*phN\n", 8, sts, 16, cfg);
}
static DEVICE_ATTR_RO(torch_dbg);
static void g3_torch_keep_work(struct work_struct *w)
{
 struct g3_pmic3 *m = container_of(to_delayed_work(w), struct g3_pmic3, torch_keep);
 mutex_lock(&m->lock);
 if (m->has_flash && m->torch_val > 0) {
  regmap_write(m->map, 0xd340, 0x7f);
  regmap_write(m->map, 0xd347, 0xc0);
  schedule_delayed_work(&m->torch_keep, msecs_to_jiffies(600));
 }
 mutex_unlock(&m->lock);
}
static int g3_torch_set(struct led_classdev *cdev, enum led_brightness b)
{
 struct g3_pmic3 *m = container_of(cdev, struct g3_pmic3, torch);
 unsigned int val = (unsigned int)b;
 if (!m->has_flash) return -ENODEV;
 if (val > 8) val = 8; /* cap ~100 mA */
 cancel_delayed_work_sync(&m->torch_keep);
 mutex_lock(&m->lock);
 m->torch_val = val;
 if (val == 0) {
  regmap_write(m->map, 0xd347, 0x00); /* FLASH_LED_STROBE_CTRL off */
  regmap_write(m->map, 0xd346, 0x60); /* FLASH_MODULE_ENABLE_CTRL off */
  regmap_write(m->map, 0xd342, 0x00); /* FLASH_LED0_CURRENT */
  regmap_write(m->map, 0xd343, 0x00); /* FLASH_LED1_CURRENT */
 } else {
  regmap_write(m->map, 0xd340, 0x7f); /* FLASH_SAFETY_TIMER max (1.28s) */
  regmap_write(m->map, 0xd348, 0x00); /* FLASH_LED_TMR_CTRL continuous */
  regmap_write(m->map, 0xd342, val);  /* FLASH_LED0_CURRENT (12.5mA/step) */
  regmap_write(m->map, 0xd343, val);  /* FLASH_LED1_CURRENT (12.5mA/step) */
  regmap_write(m->map, 0xd346, 0xe0); /* FLASH_MODULE_ENABLE_CTRL: BIT(7) | 0x60 */
  regmap_write(m->map, 0xd347, 0xc0); /* FLASH_LED_STROBE_CTRL: LED0 + LED1 SW strobe */
  schedule_delayed_work(&m->torch_keep, msecs_to_jiffies(600));
 }
 mutex_unlock(&m->lock);
 dev_info(m->dev, "L123 torch=%u\n", val);
 return 0;
}
static int g3_pmic3_probe(struct platform_device *s, struct regmap *pm)
{
 struct g3_pmic3 *m;
 u8 hid[2]={}, fid[2]={};
 int rc;
 m = devm_kzalloc(&s->dev, sizeof(*m), GFP_KERNEL);
 if (!m) return -ENOMEM;
 m->dev = &s->dev;
 m->map = pm;
 mutex_init(&m->lock);
 INIT_DELAYED_WORK(&m->vibe_off, g3_hap_work);
 INIT_DELAYED_WORK(&m->torch_keep, g3_torch_keep_work);
 regmap_bulk_read(pm, 0xc004, hid, 2);
 regmap_bulk_read(pm, 0xd304, fid, 2);
 m->has_hap = (hid[0] == 0x15 && hid[1] == 0x09);
 m->has_flash = (fid[0] == 0x18 && fid[1] == 0x01);
 g3_pmic3_inst = m;
 dev_info(&s->dev, "L111 pmic3 hap=%d(%02x/%02x) flash=%d(%02x/%02x)\n",
  m->has_hap, hid[0], hid[1], m->has_flash, fid[0], fid[1]);
 if (m->has_hap) {
  g3_hap_stop(m);
  m->vibe.name = "g0345d:vibrator";
  m->vibe.max_brightness = 500;
  m->vibe.brightness_set_blocking = g3_vibe_set;
  rc = devm_led_classdev_register(&s->dev, &m->vibe);
  if (rc) dev_err(&s->dev, "L111 vibe led rc=%d\n", rc);
  else device_create_file(m->vibe.dev, &dev_attr_hap_dbg);
 }
 if (m->has_flash) {
  regmap_write(pm, 0xd347, 0x00);
  m->torch.name = "g0345d:torch";
  m->torch.max_brightness = 8;
  m->torch.brightness_set_blocking = g3_torch_set;
  rc = devm_led_classdev_register(&s->dev, &m->torch);
  if (rc) dev_err(&s->dev, "L111 torch led rc=%d\n", rc);
  else device_create_file(m->torch.dev, &dev_attr_torch_dbg);
 }
 if (!m->has_hap && !m->has_flash) return -ENODEV;
 return 0;
}

static int power_probe(struct platform_device *s)
{
	struct probe_state *p;
	struct power_supply_config cfg = {};
	u8 id[2], bcl_id[2], bcl_en, bcl_cal[6];
	int rc;

	if (!of_machine_is_compatible("gree,g0345d") || !dev_get_regmap(s->dev.parent, NULL) || !of_device_is_compatible(s->dev.parent->of_node, "qcom,spmi-pmic"))
		return -ENODEV;
	if (of_device_is_compatible(s->dev.of_node, "gree,g0345d-pmic3-ro")) {
		struct regmap *pm = dev_get_regmap(s->dev.parent, NULL);
		return g3_pmic3_probe(s, pm);
	}
	if (0)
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
	INIT_DELAYED_WORK(&p->guard,sdp_guard);
 if(id[1]==0x13){
  struct power_supply *usb=devm_power_supply_register(&s->dev,&sdp_desc,&cfg);
  if(IS_ERR(usb))return PTR_ERR(usb);
  p->pm_nb.notifier_call=sdp_pm;
  rc=register_pm_notifier(&p->pm_nb);
  if(rc)return rc;
  rc=devm_add_action_or_reset(&s->dev,sdp_unregister,p);
  if(rc)return rc;
  p->eligible=true;
  rc=device_create_file(&s->dev,&dev_attr_pulse);
  if(rc)return rc;
 }
 schedule_delayed_work(&p->work, 5 * HZ);
	return 0;
}

static void power_remove(struct platform_device *s)
{
	struct probe_state *p = dev_get_drvdata(&s->dev);

	device_remove_file(&s->dev,&dev_attr_pulse);
 sdp_shutdown(s);
 cancel_delayed_work_sync(&p->guard);
 cancel_delayed_work_sync(&p->work);
}
static const struct of_device_id power_ids[] = {
	{ .compatible = "gree,g0345d-power-ro" }, { .compatible = "gree,g0345d-pmic3-ro" }, {}
};
static struct platform_driver power_driver = {
	.driver = { .name = "g0345d-power-ro", .of_match_table = power_ids },
	.probe = power_probe,
	.remove = power_remove,
 .shutdown = sdp_shutdown,
};
module_platform_driver(power_driver);
MODULE_LICENSE("GPL");
