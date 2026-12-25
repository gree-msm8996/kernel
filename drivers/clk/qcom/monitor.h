// SPDX-License-Identifier: GPL-2.0-only
/* MMCC only. Never touch the MDSS or SMMU register apertures here. */
static ssize_t handoff_status_show(struct device *dev,
 struct device_attribute *attr, char *buf)
{
 struct regmap *map=dev_get_regmap(dev,NULL);
 static const struct { const char *name; unsigned int reg; } regs[]={
  {"parent",0x247c},{"mdss",0x2304},{"noc",0x2474},{"iface",0x2308},
  {"axi",0x2310},{"core",0x231c},{"pixel",0x2314},{"byte",0x233c},
  {"vsync",0x2328},{"smmu_ahb",0x2454},{"smmu_axi",0x2458},
  {"gx",0x4024},{"gpu",0x4034}
 };
 int i,n=0,ret;
 unsigned int val;
 if(!map)return -ENODEV;
 for(i=0;i<ARRAY_SIZE(regs);i++){
  ret=regmap_read(map,regs[i].reg,&val);
  if(ret)return ret;
  n+=sysfs_emit_at(buf,n,"%s=%08x ",regs[i].name,val);
 }
 return n+sysfs_emit_at(buf,n,"\n");
}
static DEVICE_ATTR_RO(handoff_status);
static struct attribute *handoff_attrs[]={&dev_attr_handoff_status.attr,NULL};
static const struct attribute_group handoff_group={.attrs=handoff_attrs};
