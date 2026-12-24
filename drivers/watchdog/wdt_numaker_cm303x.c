/* SPDX-License-Identifier: Apache-2.0 */
#define DT_DRV_COMPAT nuvoton_numaker_wdt
#include <zephyr/device.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/clock_control_numaker.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <NuMicro.h>
struct wdt_numaker_config {
	WDT_T *r;
	const struct device *clock;
	struct numaker_scc_subsys sub;
};

struct wdt_numaker_data {
	wdt_callback_t cb;
	uint8_t code, flags;
	bool installed, running;
};

static int wdt_numaker_sync_wait(WDT_T *r)
{
	for (int i = 0; i < 2000; i++) {
		if (!(r->CTL & WDT_CTL_SYNC_Msk)) {
			return 0;
		}
		k_busy_wait(10);
	}
	return -ETIMEDOUT;
}

static int wdt_numaker_install(const struct device *dev, const struct wdt_timeout_cfg *t)
{
	struct wdt_numaker_data *d = dev->data;

	if (d->running) {
		return -EBUSY;
	}
	if (d->installed) {
		return -ENOMEM;
	}
	if (t->window.min || !t->window.max) {
		return -EINVAL;
	}
	if (t->flags != WDT_FLAG_RESET_NONE && t->flags != WDT_FLAG_RESET_SOC) {
		return -ENOTSUP;
	}
	/* Zephyr requires rounding up to the next supported watchdog interval. */
	for (unsigned int i = 0; i <= 8; i++) {
		if ((uint64_t)(1U << (4 + 2 * i)) * 1000U >= (uint64_t)t->window.max * __LIRC) {
			d->code = i;
			d->flags = t->flags;
			d->cb = t->callback;
			d->installed = true;
			return 0;
		}
	}
	return -EINVAL;
}

static int wdt_numaker_feed(const struct device *dev, int ch)
{
	const struct wdt_numaker_config *c = dev->config;
	struct wdt_numaker_data *d = dev->data;

	if (ch != 0 || !d->running) {
		return -EINVAL;
	}
	c->r->RSTCNT = WDT_RESET_COUNTER_KEYWORD;
	return 0;
}

static int wdt_numaker_setup(const struct device *dev, uint8_t opts)
{
	const struct wdt_numaker_config *c = dev->config;
	struct wdt_numaker_data *d = dev->data;

	if (d->running) {
		return -EBUSY;
	}
	if (!d->installed) {
		return -EINVAL;
	}
	if (opts & ~WDT_OPT_PAUSE_HALTED_BY_DBG) {
		return -ENOTSUP;
	}
	unsigned int key = irq_lock();

	SYS_UnlockReg();
	c->r->STATUS = WDT_STATUS_IF_Msk;
	c->r->ALTCTL = WDT_RESET_DELAY_1026CLK;
	c->r->RSTCNT = WDT_RESET_COUNTER_KEYWORD;
	c->r->CTL = (d->code << WDT_CTL_TOUTSEL_Pos) | WDT_CTL_WDTEN_Msk |
		    (d->cb ? WDT_CTL_INTEN_Msk : 0U) |
		    (d->flags == WDT_FLAG_RESET_SOC ? WDT_CTL_RSTEN_Msk : 0U) |
		    ((opts & WDT_OPT_PAUSE_HALTED_BY_DBG) ? 0U : WDT_CTL_ICEDEBUG_Msk);
	SYS_LockReg();
	irq_unlock(key);
	int rc = wdt_numaker_sync_wait(c->r);

	d->running = !!(c->r->CTL & WDT_CTL_WDTEN_Msk);
	if (rc || !d->running) {
		return rc ? rc : -EIO;
	}
	irq_enable(DT_INST_IRQN(0));
	return 0;
}

static int wdt_numaker_disable(const struct device *dev)
{
	const struct wdt_numaker_config *c = dev->config;
	struct wdt_numaker_data *d = dev->data;

	if (!d->running) {
		d->installed = false;
		return -EFAULT;
	}
	unsigned int key = irq_lock();

	SYS_UnlockReg();
	c->r->CTL &= ~(WDT_CTL_WDTEN_Msk | WDT_CTL_RSTEN_Msk | WDT_CTL_INTEN_Msk);
	SYS_LockReg();
	irq_unlock(key);
	int rc = wdt_numaker_sync_wait(c->r);

	if (rc || (c->r->CTL & WDT_CTL_WDTEN_Msk)) {
		return rc ? rc : -EPERM;
	}
	irq_disable(DT_INST_IRQN(0));
	c->r->STATUS = WDT_STATUS_IF_Msk;
	d->running = false;
	d->installed = false;
	return 0;
}

static void wdt_numaker_isr(const struct device *dev)
{
	const struct wdt_numaker_config *c = dev->config;
	struct wdt_numaker_data *d = dev->data;

	if (c->r->STATUS & WDT_STATUS_IF_Msk) {
		c->r->STATUS = WDT_STATUS_IF_Msk;
		if (d->cb) {
			d->cb(dev, 0);
		}
	}
}

static int wdt_numaker_init(const struct device *dev)
{
	const struct wdt_numaker_config *c = dev->config;
	struct numaker_scc_subsys sub = c->sub;

	if (!device_is_ready(c->clock)) {
		return -ENODEV;
	}
	if (sub.pcc.clk_modidx != WDT0_MODULE || sub.pcc.clk_src != CLK_CLKSEL1_WDT0SEL_LIRC ||
	    sub.pcc.clk_div) {
		return -EINVAL;
	}
	int rc = clock_control_on(c->clock, (clock_control_subsys_t)&sub);

	if (rc) {
		return rc;
	}
	/* Do not take over an already running hardware-configured watchdog. */
	if (c->r->CTL & WDT_CTL_WDTEN_Msk) {
		return -EBUSY;
	}
	SYS_UnlockReg();
	CLK_EnableXtalRC(CLK_PWRCTL_LIRCEN_Msk);
	SYS_LockReg();
	for (int i = 0; i < 1000 && !(CLK->STATUS & CLK_STATUS_LIRCSTB_Msk); i++) {
		k_busy_wait(10);
	}
	if (!(CLK->STATUS & CLK_STATUS_LIRCSTB_Msk)) {
		return -ETIMEDOUT;
	}
	rc = clock_control_configure(c->clock, (clock_control_subsys_t)&sub, NULL);
	if (rc) {
		return rc;
	}
	IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), wdt_numaker_isr,
		    DEVICE_DT_INST_GET(0), 0);
	irq_disable(DT_INST_IRQN(0));
	return 0;
}

static DEVICE_API(wdt, api) = {
	.setup = wdt_numaker_setup,
	.disable = wdt_numaker_disable,
	.install_timeout = wdt_numaker_install,
	.feed = wdt_numaker_feed
};
static const struct wdt_numaker_config config = {
	.r = (WDT_T *)DT_INST_REG_ADDR(0),
	.clock = DEVICE_DT_GET(DT_PARENT(DT_INST_CLOCKS_CTLR(0))),
	.sub = {.subsys_id = NUMAKER_SCC_SUBSYS_ID_PCC,
		.pcc = {.clk_modidx = DT_INST_CLOCKS_CELL(0, clock_module_index),
			.clk_src = DT_INST_CLOCKS_CELL(0, clock_source),
			.clk_div = DT_INST_CLOCKS_CELL(0, clock_divider)}}};
static struct wdt_numaker_data data0;
DEVICE_DT_INST_DEFINE(0, wdt_numaker_init, NULL, &data0, &config, POST_KERNEL,
		      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &api);
