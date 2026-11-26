// SPDX-License-Identifier: GPL-2.0-only
/*
 * M2582: freeze the machine at a chosen moment so the panel log can be
 * photographed.  On this board pstore and the cross-reboot marker do not
 * survive a reset, and the USB console only exists once userspace runs, so a
 * boot that dies in a probe is otherwise invisible.
 *
 *	meizu.halt_ms=1500		freeze 1500 ms after boot
 *	meizu.halt_at=bt_enable		freeze at meizu_m2582_halt("bt_enable")
 *
 * With no option nothing is frozen, so this can stay enabled in a normal image.
 */

#define pr_fmt(fmt) "m2582-halt: " fmt

#include <linux/console.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/sched/clock.h>
#include <linux/smp.h>
#include <linux/string.h>
#include <linux/timer.h>

static const char *halt_at __ro_after_init;
static unsigned int halt_ms __ro_after_init;
static bool halted;

static int __init m2582_halt_setup_at(char *arg)
{
	if (arg && *arg)
		halt_at = arg;
	return 0;
}
early_param("meizu.halt_at", m2582_halt_setup_at);

static int __init m2582_halt_setup_ms(char *arg)
{
	unsigned int val;

	if (arg && *arg && !kstrtouint(arg, 0, &val))
		halt_ms = val;

	return 0;
}
early_param("meizu.halt_ms", m2582_halt_setup_ms);

static void m2582_freeze(const char *where)
{
	if (halted)
		return;
	halted = true;

	/* Visible even on a quiet console; this is the line the photo is for. */
	pr_emerg("HALTED at %s (meizu.halt_at/meizu.halt_ms) -- frozen for a photo\n",
		 where);

	/* Give the panel console time to land the last line. */
	mdelay(300);

	/*
	 * Spin with interrupts on: stopping the watchdogs makes the PMIC reset
	 * within about a second, which looks identical to a crash.  The call
	 * site (usually a probe) never returns, so the boot stops here anyway.
	 */
	for (;;)
		mdelay(1000);
}

/**
 * meizu_m2582_halt() - freeze the machine if this checkpoint was selected
 * @where: checkpoint name, matched against meizu.halt_at=
 *
 * Safe to call from any context, including a driver probe.  Deliberately not
 * a notifier or a hook: the point is that a normal call site names itself.
 */
void meizu_m2582_halt(const char *where)
{
	if (!halt_at || strcmp(halt_at, where))
		return;

	m2582_freeze(where);
}
EXPORT_SYMBOL_GPL(meizu_m2582_halt);

static struct timer_list m2582_halt_timer;

static void m2582_halt_timeout(struct timer_list *unused)
{
	m2582_freeze("meizu.halt_ms");
}

static int __init m2582_halt_init(void)
{
	unsigned int now_ms, delay_ms;

	if (!halt_ms)
		return 0;

	/* Absolute boot time: a line printed at [0.9 s] is reachable with 900. */
	now_ms = div_u64(local_clock(), NSEC_PER_MSEC);
	delay_ms = halt_ms > now_ms ? halt_ms - now_ms : 1;

	pr_info("freezing at %u ms (in %u ms)\n", halt_ms, delay_ms);
	timer_setup(&m2582_halt_timer, m2582_halt_timeout, 0);
	m2582_halt_timer.expires = jiffies + msecs_to_jiffies(delay_ms);
	add_timer(&m2582_halt_timer);

	return 0;
}
core_initcall(m2582_halt_init);
