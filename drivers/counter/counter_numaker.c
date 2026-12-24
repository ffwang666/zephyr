/* SPDX-License-Identifier: Apache-2.0 */
#define DT_DRV_COMPAT nuvoton_numaker_timer
#include <zephyr/device.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/clock_control_numaker.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <NuMicro.h>

/* Periodic counter only: one comparator, no independent alarm channels. */
struct numaker_counter_config {
	struct counter_config_info info;
	TIMER_T *regs;
	const struct device *clock;
	struct numaker_scc_subsys clock_subsys;
	struct reset_dt_spec reset;
	void (*irq_config)(void);
};

struct numaker_counter_data {
	struct k_spinlock lock;
	counter_top_callback_t callback;
	void *user_data;
};

static int numaker_counter_start(const struct device *dev)
{
	const struct numaker_counter_config *c = dev->config;
	struct numaker_counter_data *d = dev->data;
	k_spinlock_key_t key = k_spin_lock(&d->lock);

	c->regs->CTL |= TIMER_CTL_CNTEN_Msk;
	k_spin_unlock(&d->lock, key);
	return 0;
}

static int numaker_counter_stop(const struct device *dev)
{
	const struct numaker_counter_config *c = dev->config;
	struct numaker_counter_data *d = dev->data;
	k_spinlock_key_t key = k_spin_lock(&d->lock);

	c->regs->CTL &= ~TIMER_CTL_CNTEN_Msk;
	k_spin_unlock(&d->lock, key);
	for (unsigned int i = 0; i < 100; ++i) {
		if (!(c->regs->CTL & TIMER_CTL_ACTSTS_Msk)) {
			return 0;
		}
		k_busy_wait(1);
	}
	return -ETIMEDOUT;
}

static int numaker_counter_get_value(const struct device *dev, uint32_t *ticks)
{
	const struct numaker_counter_config *c = dev->config;
	*ticks = c->regs->CNT & TIMER_CNT_CNT_Msk;
	return 0;
}

static uint32_t numaker_counter_get_top(const struct device *dev)
{
	const struct numaker_counter_config *c = dev->config;

	return c->regs->CMP & TIMER_CMP_CMPDAT_Msk;
}

static uint32_t numaker_counter_pending(const struct device *dev)
{
	const struct numaker_counter_config *c = dev->config;

	return !!(c->regs->INTSTS & TIMER_INTSTS_TIF_Msk);
}

static int numaker_counter_set_top(const struct device *dev, const struct counter_top_cfg *cfg)
{
	const struct numaker_counter_config *c = dev->config;
	struct numaker_counter_data *d = dev->data;

	if (cfg->ticks < 2 || cfg->ticks > c->info.max_top_value) {
		return -EINVAL;
	}
	/* CMP writes reset CNT in periodic mode. No DONT_RESET support in v1. */
	if (cfg->flags != 0) {
		return -ENOTSUP;
	}
	k_spinlock_key_t key = k_spin_lock(&d->lock);

	if (c->regs->CTL & (TIMER_CTL_CNTEN_Msk | TIMER_CTL_ACTSTS_Msk)) {
		k_spin_unlock(&d->lock, key);
		return -ENOTSUP;
	}
	c->regs->CTL &= ~TIMER_CTL_INTEN_Msk;
	c->regs->CMP = cfg->ticks;
	c->regs->INTSTS = TIMER_INTSTS_TIF_Msk;
	d->callback = cfg->callback;
	d->user_data = cfg->user_data;
	if (cfg->callback) {
		c->regs->CTL |= TIMER_CTL_INTEN_Msk;
	}
	k_spin_unlock(&d->lock, key);
	return 0;
}

static int numaker_counter_set_alarm(const struct device *dev, uint8_t chan,
				     const struct counter_alarm_cfg *cfg)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(chan);
	ARG_UNUSED(cfg);
	return -ENOTSUP;
}

static int numaker_counter_cancel_alarm(const struct device *dev, uint8_t chan)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(chan);
	return -ENOTSUP;
}

static void numaker_counter_isr(const struct device *dev)
{
	const struct numaker_counter_config *c = dev->config;
	struct numaker_counter_data *d = dev->data;
	k_spinlock_key_t key = k_spin_lock(&d->lock);

	if (!(c->regs->INTSTS & TIMER_INTSTS_TIF_Msk)) {
		k_spin_unlock(&d->lock, key);
		return;
	}
	c->regs->INTSTS = TIMER_INTSTS_TIF_Msk;
	counter_top_callback_t cb = d->callback;
	void *arg = d->user_data;

	k_spin_unlock(&d->lock, key);
	if (cb) {
		cb(dev, arg);
	}
}

static int numaker_counter_init(const struct device *dev)
{
	const struct numaker_counter_config *c = dev->config;
	struct numaker_scc_subsys sub = c->clock_subsys;

	if (!device_is_ready(c->clock) || !device_is_ready(c->reset.dev)) {
		return -ENODEV;
	}
	/* SCC get_rate currently does not implement TIMER. Fixed, verified HIRC source. */
	if (sub.pcc.clk_src != CLK_CLKSEL1_TMR0SEL_HIRC || sub.pcc.clk_div != 0 ||
	    sub.pcc.clk_modidx != TMR0_MODULE || c->info.freq != __HIRC / 12U || __HIRC % 12U) {
		return -EINVAL;
	}
	int rc = clock_control_on(c->clock, (clock_control_subsys_t)&sub);

	if (rc) {
		return rc;
	}
	rc = clock_control_configure(c->clock, (clock_control_subsys_t)&sub, NULL);
	if (rc) {
		return rc;
	}
	rc = reset_line_toggle_dt(&c->reset);
	if (rc) {
		return rc;
	}
	if (TIMER_GetModuleClock(c->regs) != __HIRC) {
		return -EIO;
	}
	c->regs->CTL = TIMER_PERIODIC_MODE | (11U << TIMER_CTL_PSC_Pos);
	c->regs->CMP = c->info.max_top_value;
	c->regs->INTSTS = TIMER_INTSTS_TIF_Msk;
	c->irq_config();
	return 0;
}

static DEVICE_API(counter, api) = {
	.start = numaker_counter_start,
	.stop = numaker_counter_stop,
	.get_value = numaker_counter_get_value,
	.set_top_value = numaker_counter_set_top,
	.get_top_value = numaker_counter_get_top,
	.get_pending_int = numaker_counter_pending,
	.set_alarm = numaker_counter_set_alarm,
	.cancel_alarm = numaker_counter_cancel_alarm,
};

#define NUMAKER_COUNTER_DEFINE(i)                                                              \
	static void irq_config_##i(void)                                                       \
	{                                                                                      \
		IRQ_CONNECT(DT_INST_IRQN(i), DT_INST_IRQ(i, priority), numaker_counter_isr,    \
			    DEVICE_DT_INST_GET(i), 0);                                         \
		irq_enable(DT_INST_IRQN(i));                                                   \
	}                                                                                      \
	static const struct numaker_counter_config cfg_##i = {                                 \
		.info = {.max_top_value = TIMER_CMP_CMPDAT_Msk,                                \
			 .freq = __HIRC / 12U,                                                 \
			 .flags = COUNTER_CONFIG_INFO_COUNT_UP,                                \
			 .channels = 0},                                                       \
		.regs = (TIMER_T *)DT_INST_REG_ADDR(i),                                        \
		.clock = DEVICE_DT_GET(DT_PARENT(DT_INST_CLOCKS_CTLR(i))),                     \
		.clock_subsys = {.subsys_id = NUMAKER_SCC_SUBSYS_ID_PCC,                       \
				 .pcc = {.clk_modidx = DT_INST_CLOCKS_CELL(i, clock_module_index), \
					 .clk_src = DT_INST_CLOCKS_CELL(i, clock_source),      \
					 .clk_div = DT_INST_CLOCKS_CELL(i, clock_divider)}},   \
		.reset = RESET_DT_SPEC_INST_GET(i),                                            \
		.irq_config = irq_config_##i,                                                  \
	};                                                                                     \
	static struct numaker_counter_data data_##i;                                           \
	DEVICE_DT_INST_DEFINE(i, numaker_counter_init, NULL, &data_##i, &cfg_##i,              \
			      POST_KERNEL, CONFIG_COUNTER_INIT_PRIORITY, &api);
DT_INST_FOREACH_STATUS_OKAY(NUMAKER_COUNTER_DEFINE)
