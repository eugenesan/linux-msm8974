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
#ifdef CONFIG_QCOM_RAM_WIPE_TEST_TRIGGER
#include <linux/hrtimer.h>
#endif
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

#include <asm/barrier.h>
#include <asm/cacheflush.h>
#include <asm/irqflags.h>

#define WIPE_MODE_NONE		0
#define WIPE_MODE_ALL		1
#define WIPE_MODE_TEST		2
#define WIPE_MODE_INFO		3

#define QCOM_PS_HOLD_PHYS	0xfc4ab000UL
#define QCOM_IMEM_REASON_PHYS	0xfe80565cUL
#define QCOM_IMEM_REBOOT_RECOVERY 0x77665502U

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
static void __iomem *qcom_wipe_ps_hold;
static void __iomem *qcom_wipe_imem_reason;

static void qcom_wipe_pshold_program_type(unsigned int type, const char *label);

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

/* Panic/oops with the wipe kernel: mark and reset directly into the wipe
 * boot.  kernel_restart() is not safe in panic context (interrupts off,
 * other CPUs stopped): it takes blocking notifiers/device locks and can
 * sleep or hang before touching PS_HOLD.  Instead pre-mapped MMIO gives a
 * warm-boot recovery reason and drops PS_HOLD, mirroring what the clean
 * restart path eventually does.  The PMIC PON PS_HOLD type is programmed
 * to WARM_RESET when userspace arms the marker at boot. */
static void qcom_wipe_direct_reset(void)
{
	if (qcom_wipe_imem_reason) {
		writel(QCOM_IMEM_REBOOT_RECOVERY, qcom_wipe_imem_reason);
		wmb();
		dsb();
		isb();
	}
	if (qcom_wipe_ps_hold) {
		writel(0, qcom_wipe_ps_hold);
		wmb();
		dsb();
		isb();
	}
	/* Give the hardware time to reset.  If we return, panic_timeout's
	 * emergency_restart()/restart handlers remain as a last-resort retry. */
	mdelay(1000);
}

static int qcom_wipe_panic_notify(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	(void)nb;
	(void)event;
	(void)data;
	if (wipe_from_marker)
		return NOTIFY_DONE;
	pr_crit("panic: marking RAM and forcing warm recovery reset\n");
	krux_marker_write(KRUX_MARKER_MAGIC);
	reboot_mode = REBOOT_WARM;
	if (qcom_wipe_imem_reason && qcom_wipe_ps_hold) {
		qcom_wipe_direct_reset();
		pr_crit("panic: direct reset returned; falling back to panic timeout\n");
		return NOTIFY_DONE;
	}
	pr_crit("panic: reset registers unavailable; relying on panic timeout\n");
	return NOTIFY_DONE;
}

static struct notifier_block qcom_wipe_panic_nb = {
	.notifier_call = qcom_wipe_panic_notify,
};

static int __init qcom_wipe_panic_init(void)
{
	qcom_wipe_ps_hold = ioremap(QCOM_PS_HOLD_PHYS, 4);
	qcom_wipe_imem_reason = ioremap(QCOM_IMEM_REASON_PHYS, 4);
	if (!qcom_wipe_ps_hold || !qcom_wipe_imem_reason)
		pr_crit("panic: failed to map PS_HOLD/IMEM reset registers\n");
	atomic_notifier_chain_register(&panic_notifier_list, &qcom_wipe_panic_nb);
	return 0;
}
late_initcall(qcom_wipe_panic_init);

static void wipe_arm(void)
{
	/* Panic direct reset drops PS_HOLD without running reboot notifiers;
	 * make sure the PMIC PON is configured for WARM_RESET (preserves the
	 * IMEM reason and boots the wipe image). */
	qcom_wipe_pshold_program_type(1, "warm reset");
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

#ifdef CONFIG_QCOM_RAM_WIPE_TEST_TRIGGER
static enum hrtimer_restart qcom_wipe_test_hrtimer_fn(struct hrtimer *timer)
{
	(void)timer;
	panic("qcom_wipe test: hard-IRQ context panic");
}

static ssize_t wipe_test_store(struct kobject *kobj,
			       struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	(void)kobj;
	(void)attr;
	if (count >= 3 && strncmp(buf, "irq", 3) == 0) {
		static struct hrtimer timer;
		static bool initialized;

		if (!initialized) {
			hrtimer_setup(&timer, qcom_wipe_test_hrtimer_fn,
				      CLOCK_MONOTONIC, HRTIMER_MODE_REL_HARD);
			initialized = true;
		}
		pr_crit("wipe test: scheduling hard-IRQ panic\n");
		hrtimer_start(&timer, ms_to_ktime(100), HRTIMER_MODE_REL_HARD);
		return count;
	}
	if (count >= 4 && strncmp(buf, "hang", 4) == 0) {
		pr_crit("wipe test: spinning with local IRQs disabled\n");
		local_irq_disable();
		for (;;)
			cpu_relax();
	}
	return -EINVAL;
}

static struct kobj_attribute wipe_test_attr =
	__ATTR(test, 0200, NULL, wipe_test_store);
#endif

static int __init wipe_sysfs_init(void)
{
	struct kobject *kobj;
	int rc;

	kobj = kobject_create_and_add("wipe", kernel_kobj);
	if (!kobj)
		return -ENOMEM;
	rc = sysfs_create_file(kobj, &wipe_arm_attr.attr);
#ifdef CONFIG_QCOM_RAM_WIPE_TEST_TRIGGER
	if (!rc)
		rc = sysfs_create_file(kobj, &wipe_test_attr.attr);
#endif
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
static bool wipe_verify_bad;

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

	/* Always run the cheap sampled verification right after the wipe
	 * (3 pages per free/CMA range): the completion blink at power-off
	 * is only shown when this check passed.  Limited test wipes are
	 * expected to leave pages nonzero, so skip verification there. */
	if (!wipe_limited) {
		wipe_verify_all();
		if (wipe_bad_pages) {
			pr_err("sampled verification failed; retrying wipe\n");
			wipe_all();
			flush_cache_all();
			dsb();
			isb();
			wipe_verify_all();
		}
		wipe_verify_bad = wipe_bad_pages != 0;
	}

	if (wipe_mode == WIPE_MODE_TEST) {
		pr_crit("test complete, continuing boot\n");
		return;
	}

	wipe_poweroff_pending = 1;
}

#ifdef CONFIG_QCOM_RAM_WIPE_ON_POWEROFF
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
 * Program PM8941 PON PS_HOLD type (1=WARM_RESET, 4=SHUTDOWN).  At userspace
 * marker arming we select WARM_RESET for the panic direct-reset path; in the
 * wipe boot we select SHUTDOWN before dropping PS_HOLD (mirroring
 * pm8941-pwrkey's reboot notifier; if pwrkey probe was deferred past this
 * early point the type would otherwise stay WARM_RESET and reboot into the
 * normal partition).  Best-effort; errors leave the notifier's programming.
 */
static void qcom_wipe_pshold_program_type(unsigned int type, const char *label)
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
	regmap_update_bits(map, base + 0x5a, 0x0f, type);
	regmap_update_bits(map, base + enreg, BIT(7), BIT(7));
	{
		unsigned int ctl = 0, enval = 0;

		regmap_read(map, base + 0x5a, &ctl);
		regmap_read(map, base + enreg, &enval);
		pr_crit("pon: ps_hold ctl=0x%x enreg=0x%x rev=%u\n", ctl, enval, rev);
	}
	pr_crit("pon: ps_hold type programmed to %s\n", label);
}

static void qcom_wipe_pshold_shutdown(void)
{
	qcom_wipe_pshold_program_type(4, "shutdown");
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
	qcom_wipe_pshold_shutdown();
	if (wipe_verify_bad) {
		pr_crit("wipe: sampled verification FAILED; no completion blink\n");
	} else {
		pr_crit("wipe: sampled verification OK\n");
		qcom_wipe_led_blink();
	}
#endif

	ps_hold = ioremap(QCOM_PS_HOLD_PHYS, 4);
	pr_crit("powering off\n");
	kernel_power_off();

	pr_crit("normal poweroff returned; forcing QCOM PS_HOLD low\n");
	if (ps_hold)
		writel(0, ps_hold);
	mdelay(10000);
	for (;;)
		cpu_relax();
}
