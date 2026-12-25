// SPDX-License-Identifier: GPL-2.0-only
/* MSM8996 TSENS0 diagnostic. No interrupt, threshold or power control. */
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

struct g0345d_tsens {
	void __iomem *tm;
	void __iomem *srot;
	struct device *dev;
	struct delayed_work work;
	unsigned int samples;
};

/* MSM8996 V2 field definitions from drivers/thermal/qcom/tsens-v2.c. */
static bool tmon_active(u32 version, u32 ctrl)
{
	return version >> 28 == 2 && (ctrl & (BIT(21) | BIT(1) | BIT(0))) ==
		(BIT(21) | BIT(0));
}

static bool tmon_read_sensor(struct g0345d_tsens *t, u32 ctrl, unsigned int id, int *mc)
{
	u32 raw[3] = { 0 };
	int i;

	if (!(ctrl & BIT(3 + id)))
		return false;
	for (i = 0; i < 3; ++i) {
		u32 status = readl(t->tm + 0xa0 + 4 * id);

		raw[i] = status & 0xfff;
		if (status & BIT(21)) {
			*mc = sign_extend32(raw[i], 11) * 100;
			return true;
		}
	}
	if (raw[0] == raw[1]) {
		*mc = sign_extend32(raw[1], 11) * 100;
		return true;
	}
	if (raw[1] == raw[2]) {
		*mc = sign_extend32(raw[2], 11) * 100;
		return true;
	}
	return false;
}

static ssize_t tmon_read(struct g0345d_tsens *t, char *buf, size_t size)
{
	/* Mainline CPU thermal zones first, followed by OEM limits-info IDs. */
	static const u8 ids[] = { 3, 5, 8, 10, 4, 6, 9, 11 };
	u32 ver = readl(t->srot);
	u32 ctrl = readl(t->srot + 0x04);
	ssize_t len;
	int i;

	len = scnprintf(buf, size, "ver=0x%x ctrl=0x%x", ver, ctrl);
	if (!tmon_active(ver, ctrl))
		return len + scnprintf(buf + len, size - len, " unavailable\n");
	len += scnprintf(buf + len, size - len, " mC");
	for (i = 0; i < ARRAY_SIZE(ids); ++i) {
		unsigned int id = ids[i];
		int mc;

		if (tmon_read_sensor(t, ctrl, id, &mc))
			len += scnprintf(buf + len, size - len, " s%u=%d", id, mc);
		else
			len += scnprintf(buf + len, size - len, " s%u=NA", id);
	}
	return len + scnprintf(buf + len, size - len, "\n");
}

static ssize_t cpu_tsens_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return tmon_read(dev_get_drvdata(dev), buf, PAGE_SIZE);
}
static DEVICE_ATTR_RO(cpu_tsens);

static void tmon_sample(struct work_struct *work)
{
	struct g0345d_tsens *t = container_of(to_delayed_work(work), struct g0345d_tsens, work);
	char buf[192];

	tmon_read(t, buf, sizeof(buf));
	dev_info(t->dev, "G0345D TSENS0 n=%u %s", ++t->samples, buf);
	if (t->samples < 180)
		schedule_delayed_work(&t->work, msecs_to_jiffies(5000));
}

static int tmon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *tm, *srot;
	struct g0345d_tsens *t;
	u32 count;
	int ret;

	if (!of_machine_is_compatible("gree,g0345d") ||
	    !of_device_is_compatible(dev->of_node, "qcom,tsens-v2") ||
	    of_property_read_u32(dev->of_node, "#qcom,sensors", &count) || count != 13)
		return -ENODEV;
	tm = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	srot = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!tm || !srot || tm->start != 0x4a9000 || srot->start != 0x4a8000 ||
	    resource_size(tm) != 0x1000 || resource_size(srot) != 0x1000)
		return -ENODEV;
	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;
	t->srot = devm_ioremap_resource(dev, srot);
	if (IS_ERR(t->srot))
		return PTR_ERR(t->srot);
	t->tm = devm_ioremap_resource(dev, tm);
	if (IS_ERR(t->tm))
		return PTR_ERR(t->tm);
	platform_set_drvdata(pdev, t);
	ret = devm_delayed_work_autocancel(dev, &t->work, tmon_sample);
	if (ret)
		return ret;
	ret = device_create_file(dev, &dev_attr_cpu_tsens);
	if (ret)
		return ret;
	dev_info(dev, "G0345D TSENS0 read-only, first sample after 15s\n");
	schedule_delayed_work(&t->work, msecs_to_jiffies(15000));
	return 0;
}

static void tmon_remove(struct platform_device *pdev)
{
	device_remove_file(&pdev->dev, &dev_attr_cpu_tsens);
}

static const struct of_device_id tmon_match[] = {
	{ .compatible = "qcom,msm8996-tsens" },
	{ }
};
static struct platform_driver tmon_driver = {
	.probe = tmon_probe,
	.remove = tmon_remove,
	.driver = {
		.name = "g0345d-tsens-ro",
		.of_match_table = tmon_match,
	},
};
builtin_platform_driver(tmon_driver);
