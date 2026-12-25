// SPDX-License-Identifier: GPL-2.0-only
/* FT8716 inherited video-mode backlight, RAM trial only. No PHY or rail setup.
 * Register layout: msm dsi.xml (6G shift 4), downstream mdss_dsi_host.c
 * mdss_dsi_cmd_dma_tpg_tx. FIFO only: never submit a memory DMA address.
 */
#include <linux/backlight.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define REV 0x000
#define CTRL 0x004
#define STAT 0x008
#define AH 0x024
#define AV 0x028
#define DMA_CTL 0x03c
#define LEN 0x04c
#define TRIG 0x084
#define SEND 0x090
#define INTR 0x110
#define TPG 0x15c
#define FIFO 0x17c
#define FLUSH_FIFO 0x1ec
#define IRQ_MASKS (BIT(1)|BIT(9)|BIT(17)|BIT(21)|BIT(25))
#define VIDEO BIT(16)
#define CMD BIT(0)
#define MAX_LEVEL 234

struct handoff {
	void __iomem *base;
	int last;
	bool fault;
};

static int span(u32 v)
{
	return (v >> 16) - (v & 0xffff);
}

static bool active(void __iomem *b)
{
	return readl(b + REV) == 0x10040001 &&
		(readl(b + CTRL) & 0x1f3) == 0x1f3 &&
		span(readl(b + AH)) == 1080 && span(readl(b + AV)) == 2160 &&
		!(readl(b + DMA_CTL) & BIT(31)) && !(readl(b + TPG) & ~BIT(2)) &&
		!(readl(b + STAT) & 7);
}

static int set_level(struct backlight_device *bd)
{
	struct handoff *h = bl_get_data(bd);
	void __iomem *b = h->base;
	int level = backlight_get_brightness(bd), rc;
	u32 ctrl, dma, trigger, len, masks, val, tpg;

	if (h->fault || !active(b))
		return -EIO;
	if (level < 0 || level > MAX_LEVEL)
		return -EINVAL;
	tpg = readl(b + TPG);
	ctrl = readl(b + CTRL);
	dma = readl(b + DMA_CTL);
	trigger = readl(b + TRIG);
	len = readl(b + LEN);
	masks = readl(b + INTR) & IRQ_MASKS;
	/* Wait for a fresh video completion. Acknowledge only owned events. */
	writel(masks | VIDEO | BIT(17), b + INTR);
	rc = readl_poll_timeout(b + INTR, val, val & VIDEO, 30, 60000);
	writel(masks | VIDEO, b + INTR);
	if (rc)
		goto end;
	writel(ctrl | BIT(2), b + CTRL);
	writel((trigger & ~7U) | 4, b + TRIG);
	writel(dma | BIT(26) | BIT(28), b + DMA_CTL);
	writel(masks | CMD | BIT(1), b + INTR);
	writel((3 << 16) | BIT(2) | BIT(1), b + TPG);
	/* VC0, DCS short write with one parameter, last packet. */
	writel(0x80150051 | (level << 8), b + FIFO);
	writel(0, b + FIFO);
	writel(4, b + LEN);
	writel(1, b + SEND);
	rc = readl_poll_timeout(b + INTR, val, val & CMD, 20, 80000);
	writel(1, b + FLUSH_FIFO);
	writel(0, b + FLUSH_FIFO);
	writel(tpg, b + TPG);
	writel(masks | CMD, b + INTR);
	writel(len, b + LEN);
	writel(dma, b + DMA_CTL);
	writel(trigger, b + TRIG);
	writel(ctrl, b + CTRL);
	if (!rc && (readl(b + CTRL) != ctrl || readl(b + DMA_CTL) != dma ||
		    readl(b + TRIG) != trigger || readl(b + TPG) != tpg ||
		    (readl(b + INTR) & IRQ_MASKS) != masks))
		rc = -EIO;
end:
	if (rc)
		h->fault = true;
	else
		h->last = level;
	dev_info(&bd->dev, "L063 level=%d rc=%d irq=%08x stat=%08x\n",
		 level, rc, val, readl(b + STAT));
	return rc;
}

static int last_level(struct backlight_device *bd)
{
	struct handoff *h = bl_get_data(bd);
	return h->last;
}

static const struct backlight_ops ops = {
	.update_status = set_level,
	.get_brightness = last_level,
};

static int handoff_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW, .max_brightness = MAX_LEVEL,
		.brightness = 64,
	};
	struct handoff *h;
	struct backlight_device *bd;
	struct resource *res;
	void __iomem *b;

	if (!of_machine_is_compatible("gree,g0345d") || IS_ENABLED(CONFIG_DRM_MSM_KMS))
		return -ENODEV;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x994000 || resource_size(res) != 0x400)
		return -EINVAL;
	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	b = devm_ioremap_resource(dev, res);
	if (IS_ERR(b))
		return PTR_ERR(b);
	h->base = b;
	h->last = -ENODATA;
	dev_info(dev, "L063 rev=%08x ctrl=%08x stat=%08x h=%08x v=%08x dma=%08x trig=%08x tpg=%08x irq=%08x\n",
		 readl(b + REV), readl(b + CTRL), readl(b + STAT), readl(b + AH),
		 readl(b + AV), readl(b + DMA_CTL), readl(b + TRIG), readl(b + TPG), readl(b + INTR));
	if (!active(b))
		return -ENODEV;
	bd = devm_backlight_device_register(dev, "g0345d-dcs", dev, h, &ops, &props);
	return PTR_ERR_OR_ZERO(bd);
}

static const struct of_device_id ids[] = {
	{ .compatible = "gree,g0345d-dcs-handoff" }, {}
};
static struct platform_driver handoff_driver = {
	.driver = { .name = "g0345d-dcs", .of_match_table = ids },
	.probe = handoff_probe,
};
builtin_platform_driver(handoff_driver);
MODULE_LICENSE("GPL");
