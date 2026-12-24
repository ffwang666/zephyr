/*
 * Copyright (c) 2024 Nuvoton Technology Corporation.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nuvoton_numaker_wwdt

#include <zephyr/kernel.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/clock_control_numaker.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/logging/log.h>
#include <soc.h>
#include <NuMicro.h>

LOG_MODULE_REGISTER(wwdt_numaker, CONFIG_WDT_LOG_LEVEL);

#define NUMAKER_PRESCALER_MAX 15U
#define NUMAKER_COUNTER_MAX   0x3eU
#define NUMAKER_COUNTER_MIN   0x01U

#if defined(CLK_CLKSEL1_WWDT0SEL_LIRC)
#define CLK_CLKSEL1_WWDTSEL_LIRC CLK_CLKSEL1_WWDT0SEL_LIRC
#endif

/* Device config */
struct wwdt_numaker_config {
	/* wdt base address */
	WWDT_T *wwdt_base;
	uint32_t clk_modidx;
	uint32_t clk_src;
	uint32_t clk_div;
	const struct device *clk_dev;
};

struct wwdt_numaker_data {
	wdt_callback_t cb;
	bool timeout_valid;
	/* watchdog timeout in milliseconds */
	uint32_t timeout;
	uint32_t prescaler;
	uint32_t counter;
};

static int m_wwdt_numaker_clk_get_rate(const struct wwdt_numaker_config *cfg, uint32_t *rate)
{
#if defined(CONFIG_SOC_SERIES_M55M1X)
	if (cfg->clk_src == CLK_WWDTSEL_WWDT0SEL_LIRC ||
	    cfg->clk_src == CLK_WWDTSEL_WWDT1SEL_LIRC) {
		*rate = __LIRC / (cfg->clk_div + 1);
	} else {
		*rate = __LXT / (cfg->clk_div + 1);
	}
#else
	if (cfg->clk_src == CLK_CLKSEL1_WWDTSEL_LIRC) {
		*rate = __LIRC / (cfg->clk_div + 1);
	} else {
		/* clock source is from HCLK, CLK_CLKSEL1_WWDTSEL_HCLK_DIV2048 */
		SystemCoreClockUpdate();
		*rate = CLK_GetHCLKFreq() / 2048 / (cfg->clk_div + 1);
	}
#endif

	return 0;
}


#if defined(CONFIG_SOC_SERIES_CM303X)
/* CM303X uses a non-binary prescaler table. */
static const uint16_t cm303x_prescale[] = {
	1, 2, 4, 8, 16, 32, 64, 128,
	192, 256, 384, 512, 768, 1024, 1536, 2048,
};
#endif

/* Convert watchdog clock to nearest ms (rounded up) */
static uint32_t m_wwdt_numaker_calc_ms(const struct device *dev, uint32_t pow2)
{
	const struct wwdt_numaker_config *cfg = dev->config;
	uint32_t clk_freq;
	uint32_t prescale_clks;
	uint32_t period_ms;

	m_wwdt_numaker_clk_get_rate(cfg, &clk_freq);
#if defined(CONFIG_SOC_SERIES_CM303X)
	prescale_clks = cm303x_prescale[pow2] * 64U;
#else
	prescale_clks = (1 << pow2) * 64;
#endif
	period_ms = DIV_ROUND_UP(prescale_clks * MSEC_PER_SEC, clk_freq);

	return period_ms;
}

static int m_wwdt_numaker_calc_window(const struct device *dev,
				      const struct wdt_window *win,
				      uint32_t *timeout,
				      uint32_t *prescaler,
				      uint32_t *counter)
{
	uint32_t pow2;
#if defined(CONFIG_SOC_SERIES_CM303X)
	const struct wwdt_numaker_config *cfg = dev->config;
	uint32_t rate;

	m_wwdt_numaker_clk_get_rate(cfg, &rate);
	if (rate == 0U || win->max == 0U || win->min >= win->max) {
		return -EINVAL;
	}

	for (pow2 = 0U; pow2 <= NUMAKER_PRESCALER_MAX; pow2++) {
		uint64_t tick_ms_scaled = (uint64_t)cm303x_prescale[pow2] * MSEC_PER_SEC;
		uint64_t gap;
		uint32_t min_compare = pow2 == 0U ? 3U : (pow2 == 1U ? 2U : 1U);

		/* Compare exact rational periods before rounding to milliseconds. */
		if (64U * tick_ms_scaled < (uint64_t)win->max * rate) {
			continue;
		}

		/* Leave one tick of margin for the phase of the first decrement. */
		gap = DIV_ROUND_UP((uint64_t)win->min * rate, tick_ms_scaled) + 1U;
		/* TRM Table 6.16-2: minimum compare depends on prescale. */
		if (gap > 63U - min_compare) {
			continue;
		}

		*timeout = m_wwdt_numaker_calc_ms(dev, pow2);
		*prescaler = pow2 << WWDT_CTL_PSCSEL_Pos;
		*counter = 63U - (uint32_t)gap;
		return 0;
	}
#else
	uint32_t gap;

	/* Find nearest period value (rounded up) */
	for (pow2 = 0U; pow2 <= NUMAKER_PRESCALER_MAX; pow2++) {
		*timeout = m_wwdt_numaker_calc_ms(dev, pow2);

		if (*timeout >= win->max) {
			*prescaler = pow2 << WWDT_CTL_PSCSEL_Pos;
			if (win->min == 0U) {
				*counter = NUMAKER_COUNTER_MAX;
			} else {
				gap = DIV_ROUND_UP(win->min
						   * NUMAKER_COUNTER_MAX,
						   *timeout);
				*counter = NUMAKER_COUNTER_MAX - gap;
				if (*counter < NUMAKER_COUNTER_MIN) {
					*counter = NUMAKER_COUNTER_MIN;
				}
			}

			return 0;
		}
	}
#endif

	return -EINVAL;
}

static int wwdt_numaker_install_timeout(const struct device *dev,
					const struct wdt_timeout_cfg *cfg)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct wwdt_numaker_data *data = dev->data;
	const struct wwdt_numaker_config *config = dev->config;
	uint32_t timeout;
	uint32_t prescaler;
	uint32_t counter;

	LOG_DBG("");
	/* Validate watchdog already running */
	if (config->wwdt_base->CTL & WWDT_CTL_WWDTEN_Msk) {
		LOG_ERR("watchdog is busy");
		return -EBUSY;
	}

#if defined(CONFIG_SOC_SERIES_CM303X)
	if (cfg->flags != WDT_FLAG_RESET_SOC) {
		return -ENOTSUP;
	}
#if defined(CONFIG_WDT_MULTISTAGE)
	if (cfg->next != NULL) {
		return -ENOTSUP;
	}
#endif
	if (cfg->window.min >= cfg->window.max) {
		return -EINVAL;
	}
	if (data->timeout_valid) {
		return -ENOMEM;
	}
#endif

	if (cfg->window.max == 0U) {
		LOG_ERR("window.max should be non-zero");
		return -EINVAL;
	}

	if (m_wwdt_numaker_calc_window(dev, &cfg->window, &timeout, &prescaler, &counter) != 0) {
		LOG_ERR("window.max is out of range");
		return -EINVAL;
	}

	LOG_DBG("counter=%d", counter);
	data->timeout = timeout;
	data->prescaler = prescaler;
	data->counter = counter;
	data->cb = cfg->callback;
	data->timeout_valid = true;

	return 0;
}

static int wwdt_numaker_disable(const struct device *dev)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

#if defined(CONFIG_SOC_SERIES_CM303X)
	const struct wwdt_numaker_config *cfg = dev->config;

	/* Do not claim success or mask the interrupt of an active watchdog. */
	return (cfg->wwdt_base->CTL & WWDT_CTL_WWDTEN_Msk) ? -EPERM : -EFAULT;
#else
	struct wwdt_numaker_data *data = dev->data;

	/* watchdog counting cannot be stopped once started */
	LOG_DBG("");

	/* disable interrupt */
	irq_disable(DT_INST_IRQN(0));

	data->timeout_valid = false;

	return 0;
#endif
}

static int wwdt_numaker_setup(const struct device *dev, uint8_t options)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct wwdt_numaker_data *data = dev->data;
	const struct wwdt_numaker_config *cfg = dev->config;
	WWDT_T *wwdt_base = cfg->wwdt_base;
	uint32_t dbg_mask = 0U;

	LOG_DBG("");
#if !defined(CONFIG_SOC_SERIES_CM303X)
	irq_disable(DT_INST_IRQN(0));
#endif

	/* Validate watchdog already running */
	if (wwdt_base->CTL & WWDT_CTL_WWDTEN_Msk) {
		LOG_ERR("watchdog is busy");
		return -EBUSY;
	}

	if (!data->timeout_valid) {
		LOG_ERR("No valid timeout installed");
		return -EINVAL;
	}

#if defined(CONFIG_SOC_SERIES_CM303X)
	/* The WWDT stops counting in idle and power-down modes (TRM 6.16.5).
	 * Require pause-in-sleep semantics; system-managed PM is not supported.
	 */
	if ((options & ~(WDT_OPT_PAUSE_IN_SLEEP | WDT_OPT_PAUSE_HALTED_BY_DBG)) ||
	    !(options & WDT_OPT_PAUSE_IN_SLEEP) || IS_ENABLED(CONFIG_PM)) {
		return -ENOTSUP;
	}
	/* Support the undivided LIRC clock only. */
	if (cfg->clk_div != 0U || cfg->clk_src != CLK_CLKSEL1_WWDT0SEL_LIRC) {
		return -ENOTSUP;
	}
	if (cfg->clk_src == CLK_CLKSEL1_WWDT0SEL_LIRC &&
	    !(CLK->STATUS & CLK_STATUS_LIRCSTB_Msk)) {
		return -EIO;
	}
	if (!(CLK->APBCLK0 & CLK_APBCLK0_WWDT0CKEN_Msk) ||
	    (CLK->CLKSEL1 & CLK_CLKSEL1_WWDT0SEL_Msk) != cfg->clk_src) {
		return -EIO;
	}
	/* ICEDEBUG=1 ignores debug acknowledge: the watchdog keeps counting. */
	if (!(options & WDT_OPT_PAUSE_HALTED_BY_DBG)) {
		dbg_mask = WWDT_CTL_ICEDEBUG_Msk;
	}

	irq_disable(DT_INST_IRQN(0));
	/* Preserve the reset-cause flag. */
	wwdt_base->STATUS = WWDT_STATUS_WWDTIF_Msk;
	wwdt_base->CTL = data->prescaler |
			 (data->counter << WWDT_CTL_CMPDAT_Pos) |
			 (data->cb != NULL ? WWDT_CTL_INTEN_Msk : 0U) |
			 WWDT_CTL_WWDTEN_Msk | dbg_mask;
	if (data->cb != NULL) {
		irq_enable(DT_INST_IRQN(0));
	}
#else
	if (options & WDT_OPT_PAUSE_IN_SLEEP) {
		LOG_ERR("WDT_OPT_PAUSE_IN_SLEEP is not supported");
		return -ENOTSUP;
	}

	if (options & WDT_OPT_PAUSE_HALTED_BY_DBG) {
		dbg_mask = WWDT_CTL_ICEDEBUG_Msk;
	}

	/* Clear  WWDT Reset & Compared Match Interrupt System Flag */
	wwdt_base->STATUS = WWDT_STATUS_WWDTRF_Msk |
			    WWDT_STATUS_WWDTIF_Msk;

	/* Open WWDT and start counting */
	wwdt_base->CTL = data->prescaler |
			 (data->counter << WWDT_CTL_CMPDAT_Pos) |
			 WWDT_CTL_INTEN_Msk |
			 WWDT_CTL_WWDTEN_Msk |
			 dbg_mask;

	irq_enable(DT_INST_IRQN(0));
#endif

	return 0;
}

static int wwdt_numaker_feed(const struct device *dev, int channel_id)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct wwdt_numaker_config *cfg = dev->config;
	WWDT_T *wwdt_base = cfg->wwdt_base;

	LOG_DBG("CNT=%d, CTL=0x%x", wwdt_base->CNT, wwdt_base->CTL);
#if defined(CONFIG_SOC_SERIES_CM303X)
	const struct wwdt_numaker_data *data = dev->data;

	if (channel_id != 0 || !data->timeout_valid ||
	    !(wwdt_base->CTL & WWDT_CTL_WWDTEN_Msk)) {
		return -EINVAL;
	}
#else
	ARG_UNUSED(channel_id);
#endif

	/* Reload WWDT Counter. Hardware enforces the legal feed window. */
	wwdt_base->RLDCNT = WWDT_RELOAD_WORD;

	return 0;
}

static void wwdt_numaker_isr(const struct device *dev)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	struct wwdt_numaker_data *data = dev->data;
	const struct wwdt_numaker_config *cfg = dev->config;
	WWDT_T *wwdt_base = cfg->wwdt_base;

	LOG_DBG("CNT=%d", wwdt_base->CNT);
	if (wwdt_base->STATUS & WWDT_STATUS_WWDTIF_Msk) {
		/* Clear WWDT Compared Match Interrupt Flag */
		wwdt_base->STATUS = WWDT_STATUS_WWDTIF_Msk;

		if (data->cb != NULL) {
			data->cb(dev, 0);
		}
	}
}

static DEVICE_API(wdt, wwdt_numaker_api) = {
	.setup = wwdt_numaker_setup,
	.disable = wwdt_numaker_disable,
	.install_timeout = wwdt_numaker_install_timeout,
	.feed = wwdt_numaker_feed,
};

static int wwdt_numaker_init(const struct device *dev)
{
	DEVICE_DT_INST_ASSUME_ANY(dev);

	const struct wwdt_numaker_config *cfg = dev->config;
	struct numaker_scc_subsys scc_subsys;
	int err;

	SYS_UnlockReg();

	irq_disable(DT_INST_IRQN(0));
	/* CLK controller */
	memset(&scc_subsys, 0x00, sizeof(scc_subsys));
	scc_subsys.subsys_id = NUMAKER_SCC_SUBSYS_ID_PCC;
	scc_subsys.pcc.clk_modidx = cfg->clk_modidx;
	scc_subsys.pcc.clk_src = cfg->clk_src;
	scc_subsys.pcc.clk_div = cfg->clk_div;

	/* Equivalent to CLK_EnableModuleClock() */
	err = clock_control_on(cfg->clk_dev, (clock_control_subsys_t)&scc_subsys);
	if (err != 0) {
		goto done;
	}

	/* Equivalent to CLK_SetModuleClock() */
	err = clock_control_configure(cfg->clk_dev, (clock_control_subsys_t)&scc_subsys, NULL);
	if (err != 0) {
		goto done;
	}

	/* Enable NVIC */
	IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority),
		    wwdt_numaker_isr, DEVICE_DT_INST_GET(0), 0);
#if !defined(CONFIG_SOC_SERIES_CM303X)
	irq_enable(DT_INST_IRQN(0));
#endif

done:
	SYS_LockReg();
	return err;

}

/* Set config based on DTS */
static const struct wwdt_numaker_config wwdt_numaker_cfg_inst = {
	.wwdt_base = (WWDT_T *)DT_INST_REG_ADDR(0),
	.clk_modidx = DT_INST_CLOCKS_CELL(0, clock_module_index),
	.clk_src = DT_INST_CLOCKS_CELL(0, clock_source),
	.clk_div = DT_INST_CLOCKS_CELL(0, clock_divider),
	.clk_dev = DEVICE_DT_GET(DT_PARENT(DT_INST_CLOCKS_CTLR(0))),
};

static struct wwdt_numaker_data wwdt_numaker_data_inst;

DEVICE_DT_INST_DEFINE(0, wwdt_numaker_init, NULL,
		      &wwdt_numaker_data_inst, &wwdt_numaker_cfg_inst,
		      POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEVICE,
		      &wwdt_numaker_api);
