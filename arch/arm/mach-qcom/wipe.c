// SPDX-License-Identifier: GPL-2.0-only
/*
 * Early-boot RAM wipe for MSM8974 hammerhead.
 *
 * Booted with "wipe=" on the command line, or with a valid poweroff
 * marker in the persistent RAM tail, this runs from mm_core_init()
 * before memblock_free_all() hands pages to the buddy allocator.  It
 * zeroes every free memblock page (lowmem and highmem) plus CMA areas
 * that have no devices attached yet, then either continues booting for
 * "wipe=test" or powers off from kernel_init() for a wipe boot.
 *
 * Hardware-protected no-map regions (TZ, modem, ADSP, WCNSS, Venus,
 * SMEM, RFSA, RMTFS) are skipped by memblock iteration.  The poweroff
 * marker page at 0x100F0000 is reserved from the board DTS.
 */

#define pr_fmt(fmt) "wipe: " fmt

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/highmem.h>
#include <linux/cma.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/mmzone.h>
#include <linux/processor.h>
#include <linux/panic_notifier.h>
#include <linux/preempt.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/qcom_wipe.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/leds.h>
#include <linux/led-class-multicolor.h>

#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
#include <linux/blkdev.h>
#include <linux/file.h>
#include <linux/fs.h>
#endif

#include <asm/barrier.h>
#include <asm/cacheflush.h>
#include <asm/irqflags.h>

#define WIPE_MODE_NONE		0
#define WIPE_MODE_ALL		1
#define WIPE_MODE_TEST		2
#define WIPE_MODE_INFO		3

#define TLMM_PS_HOLD_PHYS	0xfd510820UL

#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
/*
 * A poweroff writes this marker into the persistent RAM tail the
 * bootloader preserves across a warm reset (ram console uses the first
 * 256 KiB; the whole 1 MiB is reserved).  The next boot sees it at
 * mm_core_init(), wipes and powers off before userspace exists.
 * Software reboot can also be told "recovery" to boot the wipe image.
 */
#define KRUX_MARKER_PHYS	0x100f0000UL
#define KRUX_MARKER_MAGIC	0x4b525857	/* "KRXW" */

struct krux_wipe_marker {
	u32 magic;
	u32 magic_inv;
	u32 seq;
	u32 crc;
};

static bool wipe_from_marker;

static struct krux_wipe_marker *krux_marker(void)
{
	return (struct krux_wipe_marker *)__va(KRUX_MARKER_PHYS);
}

static u32 krux_crc32(const void *buf, size_t len)
{
	const u8 *p = buf;
	u32 crc = 0xffffffff;
	int i;

	while (len--) {
		crc ^= *p++;
		for (i = 0; i < 8; i++)
			crc = (crc >> 1) ^ (0xedb88320 & -(crc & 1));
	}
	return ~crc;
}

static bool krux_marker_valid(void)
{
	struct krux_wipe_marker *m = krux_marker();

	return m->magic == KRUX_MARKER_MAGIC &&
	       m->magic_inv == ~KRUX_MARKER_MAGIC &&
	       m->crc == krux_crc32(m, offsetof(struct krux_wipe_marker, crc));
}

static void krux_marker_write(u32 magic)
{
	struct krux_wipe_marker *m;

	/* A migrating task between the write and flush could leave the
	 * marker half-flushed on one CPU; pin this CPU across the update. */
	preempt_disable();
	m = krux_marker();
	m->magic = magic;
	m->magic_inv = ~magic;
	m->seq++;
	m->crc = krux_crc32(m, offsetof(struct krux_wipe_marker, crc));
	/* The reset does not flush the cache; push it to DRAM ourselves. */
	flush_cache_all();
	dsb();
	isb();
	preempt_enable();
}

/* Panic/oops with the wipe kernel: mark and restart warm into recovery so
 * the next boot is the wipe boot (never leave the seed in RAM after a kernel
 * panic, and never boot Android with it).  Registered only with the
 * poweroff-wipe config; panic_timeout is a fallback if the notifier cannot
 * restart. */
static int qcom_wipe_panic_notify(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	(void)nb;
	(void)event;
	(void)data;
	if (wipe_from_marker)
		return NOTIFY_DONE;
	pr_crit("panic: marking RAM and restarting into recovery\n");
	krux_marker_write(KRUX_MARKER_MAGIC);
	reboot_mode = REBOOT_WARM;
	kernel_restart("recovery");
	return NOTIFY_DONE;
}

static struct notifier_block qcom_wipe_panic_nb = {
	.notifier_call = qcom_wipe_panic_notify,
};

static int __init qcom_wipe_panic_init(void)
{
	atomic_notifier_chain_register(&panic_notifier_list, &qcom_wipe_panic_nb);
	return 0;
}
late_initcall(qcom_wipe_panic_init);

static void wipe_arm(void)
{
	krux_marker_write(KRUX_MARKER_MAGIC);
	pr_crit("marker armed (userspace)\n");
}

static ssize_t wipe_arm_store(struct kobject *kobj,
			      struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	if (count && buf[0] == '1')
		wipe_arm();
	return count;
}

static struct kobj_attribute wipe_arm_attr =
	__ATTR(arm, 0200, NULL, wipe_arm_store);

static int __init wipe_sysfs_init(void)
{
	struct kobject *kobj;
	int rc;

	kobj = kobject_create_and_add("wipe", kernel_kobj);
	if (!kobj)
		return -ENOMEM;
	rc = sysfs_create_file(kobj, &wipe_arm_attr.attr);
	if (rc)
		kobject_put(kobj);
	return rc;
}
device_initcall(wipe_sysfs_init);
#endif /* CONFIG_QCOM_RAM_WIPE_ON_POWEROFF */

static int wipe_mode;
static int wipe_verify;
static unsigned long wipe_test_mb;
static bool wipe_limited;
static phys_addr_t wipe_budget;
static phys_addr_t wipe_done;
static int wipe_poweroff_pending;
static int wipe_bad_pages;

bool qcom_wipe_from_marker(void)
{
#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
	return wipe_from_marker;
#else
	return false;
#endif
}

static int __init wipe_setup(char *str)
{
	if (!str || !*str)
		return 1;

	if (!strcmp(str, "1") || !strcmp(str, "all")) {
		wipe_mode = WIPE_MODE_ALL;
		return 1;
	}
	if (!strcmp(str, "verify")) {
		wipe_mode = WIPE_MODE_ALL;
		wipe_verify = 1;
		return 1;
	}
	if (!strcmp(str, "info")) {
		wipe_mode = WIPE_MODE_INFO;
		return 1;
	}
	if (!strncmp(str, "test", 4)) {
		wipe_mode = WIPE_MODE_TEST;
		if (str[4] == ':') {
			wipe_test_mb = simple_strtoul(str + 5, NULL, 0);
			if (wipe_test_mb) {
				wipe_limited = true;
				wipe_budget = (phys_addr_t)wipe_test_mb << 20;
			}
		}
		return 1;
	}

	pr_err("unknown mode '%s'\n", str);
	return 1;
}
early_param("wipe", wipe_setup);

static void wipe_phys_range(phys_addr_t start, phys_addr_t end)
{
	phys_addr_t low_end = __pa(high_memory);
	phys_addr_t p, e, le;

	p = PAGE_ALIGN(start);
	e = end & PAGE_MASK;
	if (p >= e)
		return;

	if (wipe_limited) {
		if (!wipe_budget)
			return;
		if (e - p > wipe_budget)
			e = p + wipe_budget;
		wipe_budget -= e - p;
	}
	wipe_done += e - p;

	if (p < low_end) {
		le = min(e, low_end);
		memset(__va(p), 0, le - p);
		p = le;
	}
	while (p < e) {
		clear_highpage(pfn_to_page(PFN_DOWN(p)));
		p += PAGE_SIZE;
	}
}

static void wipe_free_ranges(void)
{
	u64 i;
	phys_addr_t start, end;

	for_each_free_mem_range(i, NUMA_NO_NODE, MEMBLOCK_NONE,
				&start, &end, NULL)
		wipe_phys_range(start, end);
}

#ifdef CONFIG_CMA
static int wipe_cma_area(struct cma *cma, void *data)
{
	phys_addr_t base = cma_get_base(cma);
	unsigned long size = cma_get_size(cma);

	wipe_phys_range(base, base + size);
	return 0;
}
#endif

static void wipe_all(void)
{
	wipe_free_ranges();
#ifdef CONFIG_CMA
	cma_for_each_area(wipe_cma_area, NULL);
#endif
	pr_info("%llu MB wiped\n",
		(unsigned long long)(wipe_done >> 20));
}

static int wipe_check_page(unsigned long pfn)
{
	const u8 *v = kmap_local_page(pfn_to_page(pfn));
	int bad = memchr_inv(v, 0, PAGE_SIZE) != NULL;

	kunmap_local(v);
	return bad;
}

static int wipe_check_range(phys_addr_t start, phys_addr_t end)
{
	phys_addr_t p = PAGE_ALIGN(start);
	phys_addr_t e = end & PAGE_MASK;
	int bad = 0;

	if (p >= e)
		return 0;
	bad += wipe_check_page(PFN_DOWN(p));
	if (e - p > PAGE_SIZE && wipe_check_page(PFN_DOWN(e - 1)))
		bad++;
	if (e - p > 2 * PAGE_SIZE && wipe_check_page(PFN_DOWN(p + ((e - p) >> 1))))
		bad++;
	return bad;
}

static void wipe_check_free_ranges(void)
{
	u64 i;
	phys_addr_t start, end;

	for_each_free_mem_range(i, NUMA_NO_NODE, MEMBLOCK_NONE,
				&start, &end, NULL)
		wipe_bad_pages += wipe_check_range(start, end);
}

#ifdef CONFIG_CMA
static int wipe_check_cma_area(struct cma *cma, void *data)
{
	phys_addr_t base = cma_get_base(cma);
	unsigned long size = cma_get_size(cma);

	wipe_bad_pages += wipe_check_range(base, base + size);
	return 0;
}
#endif

static void wipe_verify_all(void)
{
	wipe_bad_pages = 0;
	wipe_check_free_ranges();
#ifdef CONFIG_CMA
	cma_for_each_area(wipe_check_cma_area, NULL);
#endif
	if (wipe_bad_pages)
		pr_err("verification FAILED (%d sampled pages non-zero)\n",
		       wipe_bad_pages);
	else
		pr_info("verification OK\n");
}

void __init qcom_wipe_early(void)
{
#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
	if (!wipe_mode && krux_marker_valid()) {
		wipe_from_marker = true;
		wipe_mode = WIPE_MODE_ALL;
		pr_crit("poweroff marker found, wiping this boot\n");
	}
#endif
	if (!wipe_mode)
		return;

	local_irq_disable();
	local_fiq_disable();

	pr_crit("start (mode %d, test %lu MB, verify %d)\n",
		wipe_mode, wipe_test_mb, wipe_verify);

	if (wipe_mode == WIPE_MODE_INFO) {
		pr_info("memory %llu MB, reserved %llu MB\n",
			(unsigned long long)(memblock_phys_mem_size() >> 20),
			(unsigned long long)(memblock_reserved_size() >> 20));
		return;
	}

	wipe_all();
	flush_cache_all();
	dsb();
	isb();

	if (wipe_verify)
		wipe_verify_all();

	if (wipe_mode == WIPE_MODE_TEST) {
		pr_crit("test complete, continuing boot\n");
		return;
	}

	wipe_poweroff_pending = 1;
}

#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
#ifdef CONFIG_BLOCK
static int wipe_bcb_holder;

static void wipe_clear_bcb(void)
{
	static const dev_t misc_dev = MKDEV(179, 15); /* mmcblk0p15 */
	struct file *bdev_file;
	int ret;

	bdev_file = bdev_file_open_by_dev(misc_dev, BLK_OPEN_WRITE,
					  &wipe_bcb_holder, NULL);
	if (IS_ERR(bdev_file)) {
		pr_crit("cannot open misc partition for BCB clear: %ld\n",
			PTR_ERR(bdev_file));
		return;
	}

	ret = blkdev_issue_zeroout(file_bdev(bdev_file), 0, 4,
				   GFP_KERNEL, 0);
	fput(bdev_file);
	if (ret)
		pr_crit("BCB clear write failed: %d\n", ret);
	else
		pr_crit("cleared bootloader control block\n");
}
#else
static void wipe_clear_bcb(void) { }
#endif

void qcom_wipe_on_poweroff(void)
{
	pr_crit("marking RAM and restarting into recovery\n");
	krux_marker_write(KRUX_MARKER_MAGIC);
	/*
	 * ARM defaults to REBOOT_HARD, which makes the PM8941 PON driver
	 * configure the PMIC for a hard reset; that drops the bootloader's
	 * warm-boot restart reason (IMEM 0x77665502) and boots the normal
	 * partition instead of recovery.  The 3.4 port explicitly selected
	 * PON_POWER_OFF_WARM_RESET here, so request a warm restart just as
	 * it did.
	 */
	reboot_mode = REBOOT_WARM;
	kernel_restart("recovery");
}

/*
 * Find the PM8941 SPMI regmap via the PON node (mirror
 * pm8941-pwrkey: the regmap lives on the SPMI slave device, the
 * PON node carries the peripheral base in its reg property).
 */
static struct regmap *qcom_wipe_pmic_regmap(unsigned int *base_out)
{
	struct device_node *np;
	struct platform_device *pon_pdev;
	struct regmap *map;

	np = of_find_compatible_node(NULL, NULL, "qcom,pm8941-pon");
	if (!np) {
		pr_crit("pon: node not found\n");
		return NULL;
	}
	pon_pdev = of_find_device_by_node(np);
	if (!pon_pdev) {
		pr_crit("pon: device not found\n");
		return NULL;
	}
	map = dev_get_regmap(&pon_pdev->dev, NULL);
	if (!map && pon_pdev->dev.parent)
		map = dev_get_regmap(pon_pdev->dev.parent, NULL);
	if (!map) {
		pr_crit("pon: no regmap\n");
		return NULL;
	}
	if (of_property_read_u32(np, "reg", base_out))
		*base_out = 0x800;
	return map;
}

/*
 * Program PM8941 PON PS_HOLD type=SHUTDOWN (mirror pm8941-pwrkey's
 * reboot notifier) before dropping PS_HOLD in the wipe boot.  The
 * notifier normally does this on SYS_POWER_OFF, but if the pwrkey
 * probe is deferred past this early point the type is left at
 * WARM_RESET from the intercept restart and the PMIC warm-resets
 * into the normal partition instead of staying off (observed:
 * wipe boot -> Android).  Best-effort; errors only leave the
 * notifier's own programming in place.
 */
static void qcom_wipe_pshold_shutdown(void)
{
	struct regmap *map;
	unsigned int base, rev = 0, enreg;
	int ret;

	map = qcom_wipe_pmic_regmap(&base);
	if (!map)
		return;
	ret = regmap_read(map, base + 0x01, &rev);	/* PON_REV2 */
	enreg = (ret == 0 && rev == 0) ? 0x5a : 0x5b;
	regmap_update_bits(map, base + enreg, BIT(7), 0);
	usleep_range(100, 1000);
	regmap_update_bits(map, base + 0x5a, 0x0f, 4);	/* PON_PS_HOLD_TYPE_SHUTDOWN */
	regmap_update_bits(map, base + enreg, BIT(7), BIT(7));
	{
		unsigned int ctl = 0, enval = 0;

		regmap_read(map, base + 0x5a, &ctl);
		regmap_read(map, base + enreg, &enval);
		pr_crit("pon: ps_hold ctl=0x%x enreg=0x%x rev=%u\n", ctl, enval, rev);
	}
	pr_crit("pon: ps_hold type programmed to shutdown\n");
}

/*
 * Completion blink on the notification LED (PM8941 LPG tri-LED
 * channels 5/6/7 at 0xb500/0xb600/0xb700, routed by TRI_LED_EN_CTL
 * at 0xd046): the userspace pattern set before POWER_OFF does not
 * survive the warm reset (LK/driver reprobe resets the LPG), so
 * signal "wipe done" here, after the wipe, before power-off.
 * Direct regmap toggles (PWM mode): value=0x1ff (9-bit max),
 * ENABLE_CONTROL = TRISTATE|SRC_PWM|(OUTPUT when on), then SYNC.
 */
static void qcom_wipe_led_blink(void)
{
#if IS_ENABLED(CONFIG_LEDS_CLASS_MULTICOLOR)
	struct device_node *np;
	struct platform_device *pon_pdev;
	struct led_classdev *cdev;
	struct led_classdev_mc *mc;
	struct led_lookup_data lookup = { };
	int i;

	np = of_find_compatible_node(NULL, NULL, "qcom,pm8941-pon");
	if (!np) {
		pr_crit("wipe: led skip (no pon node)\n");
		return;
	}
	pon_pdev = of_find_device_by_node(np);
	if (!pon_pdev) {
		pr_crit("wipe: led skip (no pon dev)\n");
		return;
	}
	lookup.provider = "rgb:status";
	lookup.dev_id = dev_name(&pon_pdev->dev);
	lookup.con_id = "status";
	led_add_lookup(&lookup);
	cdev = led_get(&pon_pdev->dev, "status");
	led_remove_lookup(&lookup);
	if (IS_ERR(cdev)) {
		pr_crit("wipe: led skip (led_get=%ld)\n", PTR_ERR(cdev));
		return;
	}
	mc = lcdev_to_mccdev(cdev);
	/* subled_info[].max_intensity is 0 for this driver (core falls
	 * back to cdev->max_brightness); copying the field would zero
	 * every intensity and led_mc_calc_color_components() would
	 * compute all-zero subled brightness.  Use max_brightness. */
	for (i = 0; i < mc->num_colors; i++)
		mc->subled_info[i].intensity = cdev->max_brightness;
	pr_crit("wipe: led num_colors=%u trigger=%s intensity0=%u max0=%u\n",
		mc->num_colors, cdev->trigger ? cdev->trigger->name : "none",
		mc->num_colors ? mc->subled_info[0].intensity : 0,
		mc->num_colors ? mc->subled_info[0].max_intensity : 0);
	led_trigger_set(cdev, NULL);
	for (i = 0; i < 6; i++) {
		led_set_brightness(cdev, cdev->max_brightness);
		if (i == 0)
			pr_crit("wipe: led ON requested (max=%u)\n",
				cdev->max_brightness);
		msleep(200);
		led_set_brightness(cdev, LED_OFF);
		msleep(200);
	}
	led_put(cdev);
	pr_crit("wipe: led completion blink done\n");
#else
	pr_crit("wipe: led skip (no multicolor class)\n");
#endif
}
#endif /* CONFIG_QCOM_RAM_WIPE_ON_POWEROFF */

void __init qcom_wipe_poweroff(void)
{
	void __iomem *ps_hold;

	if (!wipe_poweroff_pending)
		return;

#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
	if (wipe_from_marker)
		krux_marker_write(0);
	wipe_clear_bcb();
	qcom_wipe_pshold_shutdown();
	qcom_wipe_led_blink();
#endif

	ps_hold = ioremap(TLMM_PS_HOLD_PHYS, 4);
	pr_crit("powering off\n");
	kernel_power_off();

	pr_crit("normal poweroff returned; forcing TLMM PS_HOLD low\n");
	if (ps_hold)
		writel(0, ps_hold);
	mdelay(10000);
	for (;;)
		cpu_relax();
}
