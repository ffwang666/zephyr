/* SPDX-License-Identifier: Apache-2.0 */
/* CM303X PDMA: bounded SRAM memory-to-memory transfers. */
#define DT_DRV_COMPAT nuvoton_numaker_pdma
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/clock_control_numaker.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>
#include <errno.h>
#include <string.h>
#include <NuMicro.h>

#define PDMA_CHANNEL_COUNT         16U
#define PDMA_MAX_TRANSFER_BYTES        512U
#define PDMA_RESET_TIMEOUT_US 1000U

BUILD_ASSERT(!IS_ENABLED(CONFIG_DMA_64BIT), "32-bit addresses only");

struct pdma_channel {
	bool configured;
	bool running;
	bool faulted;
	bool error_dis;
	bool block_cb;
	uint32_t sa;
	uint32_t da;
	uint32_t size;
	uint32_t width;
	uint32_t ctl;
	uint32_t copied;
	dma_callback_t cb;
	void *user;
};

struct pdma_data {
	struct dma_context context;
	struct k_spinlock lock;
	struct pdma_channel channel[PDMA_CHANNEL_COUNT];
};

struct pdma_config {
	PDMA_T *regs;
	const struct device *clock;
	struct numaker_scc_subsys sub;
	struct reset_dt_spec reset;
};

static atomic_t channel_map;
static struct pdma_data data = {
	.context = {.magic = DMA_MAGIC, .dma_channels = PDMA_CHANNEL_COUNT, .atomic = &channel_map},
};

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1);
BUILD_ASSERT(DT_INST_PROP(0, dma_channels) == PDMA_CHANNEL_COUNT);

static bool pdma_in_sram(uint32_t addr, size_t n)
{
	const uintptr_t low = DT_REG_ADDR(DT_CHOSEN(zephyr_sram));
	const uintptr_t high = low + DT_REG_SIZE(DT_CHOSEN(zephyr_sram));

	return addr >= low && addr < high && n <= high - addr;
}

static int pdma_validate_buf(uint32_t sa, uint32_t da, size_t n, uint32_t width)
{
	if (width != 1U && width != 2U && width != 4U) {
		return -EINVAL;
	}
	if (!n || n > PDMA_MAX_TRANSFER_BYTES || n % width || sa % width || da % width) {
		return -EINVAL;
	}
	if (!pdma_in_sram(sa, n) || !pdma_in_sram(da, n)) {
		return -EINVAL;
	}
	if (sa < (uint64_t)da + n && da < (uint64_t)sa + n) {
		return -EINVAL;
	}
	return 0;
}

static bool active(PDMA_T *regs, uint32_t ch)
{
	return ((regs->TACTSTS | regs->TRGSTS) & BIT(ch)) != 0U;
}

static void pdma_clear_flags(PDMA_T *regs, uint32_t ch)
{
	regs->TDSTS = BIT(ch);
	regs->ABTSTS = BIT(ch);
	regs->ALIGN = BIT(ch);
	__DSB();
}

static int pdma_config(const struct device *dev, uint32_t ch, struct dma_config *cfg)
{
	struct pdma_data *ctrl = dev->data;
	const struct pdma_config *config = dev->config;
	PDMA_T *regs = config->regs;
	struct pdma_channel *d;
	const struct dma_block_config *b;
	uint32_t width;
	k_spinlock_key_t key;
	int rc;

	if (ch >= PDMA_CHANNEL_COUNT || cfg == NULL || cfg->head_block == NULL ||
	    cfg->block_count == 0U) {
		return -EINVAL;
	}
	b = cfg->head_block;
	if (cfg->channel_direction != MEMORY_TO_MEMORY || cfg->dma_slot || cfg->block_count != 1U ||
	    b->next_block || cfg->cyclic || cfg->half_complete_callback_en ||
	    cfg->source_chaining_en || cfg->dest_chaining_en || cfg->linked_channel ||
	    cfg->channel_priority || cfg->source_handshake || cfg->dest_handshake ||
	    b->source_gather_en || b->dest_scatter_en || b->source_reload_en || b->dest_reload_en ||
	    b->fifo_mode_control || b->flow_control_mode ||
	    b->dest_addr_adj != DMA_ADDR_ADJ_INCREMENT ||
	    b->source_addr_adj != DMA_ADDR_ADJ_INCREMENT) {
		return -ENOTSUP;
	}
	width = cfg->source_data_size;
	if ((width != 1U && width != 2U && width != 4U) || width != cfg->dest_data_size) {
		return -EINVAL;
	}
	/* TRM DSCTn_CTL: fixed addresses are unsupported for memory-to-memory.
	 * Retain only the characterized incrementing-address burst lengths.
	 */
	if (cfg->source_burst_length != cfg->dest_burst_length ||
	    (cfg->source_burst_length != width &&
	     cfg->source_burst_length != 128U * width)) {
		return -ENOTSUP;
	}
	rc = pdma_validate_buf(b->source_address, b->dest_address, b->block_size, width);
	if (rc != 0) {
		return rc;
	}
	d = &ctrl->channel[ch];
	key = k_spin_lock(&ctrl->lock);
	if (d->faulted) {
		rc = -EIO;
	} else if (d->running || active(regs, ch)) {
		rc = -EBUSY;
	} else {
		d->sa = b->source_address;
		d->da = b->dest_address;
		d->size = b->block_size;
		d->width = width;
		d->cb = cfg->dma_callback;
		d->user = cfg->user_data;
		d->error_dis = cfg->error_callback_dis;
		d->block_cb = cfg->complete_callback_en;
		d->ctl = (width == 1U   ? PDMA_WIDTH_8
			  : width == 2U ? PDMA_WIDTH_16
					: PDMA_WIDTH_32) |
			 PDMA_SAR_INC | PDMA_DAR_INC | PDMA_REQ_BURST |
			 (cfg->source_burst_length == width ? PDMA_BURST_1 : PDMA_BURST_128) |
			 PDMA_OP_BASIC;
		d->configured = true;
		d->copied = 0;
		rc = 0;
	}
	k_spin_unlock(&ctrl->lock, key);
	return rc;
}

static int pdma_reload(const struct device *dev, uint32_t ch, uint32_t sa, uint32_t da, size_t size)
{
	struct pdma_data *ctrl = dev->data;
	const struct pdma_config *config = dev->config;
	PDMA_T *regs = config->regs;
	struct pdma_channel *d;
	k_spinlock_key_t key;
	int rc;

	if (ch >= PDMA_CHANNEL_COUNT) {
		return -EINVAL;
	}
	d = &ctrl->channel[ch];
	key = k_spin_lock(&ctrl->lock);
	if (d->faulted) {
		rc = -EIO;
	} else if (d->running || active(regs, ch)) {
		rc = -EBUSY;
	} else if (!d->configured) {
		rc = -EINVAL;
	} else {
		rc = pdma_validate_buf(sa, da, size, d->width);
		if (rc == 0) {
			d->sa = sa;
			d->da = da;
			d->size = size;
			d->copied = 0;
		}
	}
	k_spin_unlock(&ctrl->lock, key);
	return rc;
}

static int pdma_start(const struct device *dev, uint32_t ch)
{
	struct pdma_data *ctrl = dev->data;
	const struct pdma_config *config = dev->config;
	PDMA_T *regs = config->regs;
	struct pdma_channel *d;
	k_spinlock_key_t key;
	int rc = 0;

	if (ch >= PDMA_CHANNEL_COUNT) {
		return -EINVAL;
	}
	d = &ctrl->channel[ch];
	key = k_spin_lock(&ctrl->lock);
	if (d->faulted) {
		rc = -EIO;
	} else if (d->running) {
		/* Zephyr start on an already started channel is idempotent. */
		rc = 0;
	} else if (!d->configured) {
		rc = -EINVAL;
	} else if (active(regs, ch)) {
		rc = -EBUSY;
	} else {
		regs->INTEN &= ~BIT(ch);
		regs->CHCTL &= ~BIT(ch);
		pdma_clear_flags(regs, ch);
		/* Request source zero is software M2M. Each REQSEL holds four channels. */
		volatile uint32_t *req;

		switch (ch / 4U) {
		case 0:
			req = &regs->REQSEL0_3;
			break;
		case 1:
			req = &regs->REQSEL4_7;
			break;
		case 2:
			req = &regs->REQSEL8_11;
			break;
		default:
			req = &regs->REQSEL12_15;
			break;
		}

		*req &= ~(0x7fU << ((ch % 4U) * 8U));
		regs->DSCT[ch].SA = d->sa;
		regs->DSCT[ch].DA = d->da;
		regs->DSCT[ch].NEXT = 0;
		regs->DSCT[ch].CTL =
			d->ctl | ((d->size / d->width - 1U) << PDMA_DSCT_CTL_TXCNT_Pos);
		d->running = true;
		d->copied = 0;
		regs->INTEN |= BIT(ch);
		regs->CHCTL |= BIT(ch);
		__DSB();
		regs->SWREQ = BIT(ch);
	}
	k_spin_unlock(&ctrl->lock, key);
	return rc;
}

static int pdma_stop(const struct device *dev, uint32_t ch)
{
	struct pdma_data *ctrl = dev->data;
	const struct pdma_config *config = dev->config;
	PDMA_T *regs = config->regs;
	struct pdma_channel *d;
	k_spinlock_key_t key;

	if (ch >= PDMA_CHANNEL_COUNT) {
		return -EINVAL;
	}
	d = &ctrl->channel[ch];
	key = k_spin_lock(&ctrl->lock);
	regs->INTEN &= ~BIT(ch);
	if (d->running || d->faulted || active(regs, ch)) {
		/* Hardware may complete the current bus transfer before channel reset. */
		regs->CHRST = BIT(ch);
		__DSB();
		for (unsigned int i = 0;
		     i < PDMA_RESET_TIMEOUT_US &&
		     (active(regs, ch) || (regs->CHCTL & BIT(ch))); ++i) {
			k_busy_wait(1);
		}
		if (active(regs, ch) || (regs->CHCTL & BIT(ch))) {
			/* Quarantine: no restart/reconfiguration until a verified stop. */
			d->faulted = true;
			d->configured = false;
			d->running = true;
			d->copied = 0;
			k_spin_unlock(&ctrl->lock, key);
			return -ETIMEDOUT;
		}
		/* Do not report unverified partial bytes after cancellation/error. */
		d->copied = 0;
		if (d->faulted) {
			d->configured = false;
		}
	}
	regs->CHCTL &= ~BIT(ch);
	pdma_clear_flags(regs, ch);
	d->running = false;
	d->faulted = false;
	k_spin_unlock(&ctrl->lock, key);
	return 0;
}

static int pdma_status(const struct device *dev, uint32_t ch, struct dma_status *s)
{
	struct pdma_data *ctrl = dev->data;
	const struct pdma_config *config = dev->config;
	PDMA_T *regs = config->regs;
	struct pdma_channel *d;
	k_spinlock_key_t key;
	int rc;

	if (ch >= PDMA_CHANNEL_COUNT || s == NULL) {
		return -EINVAL;
	}
	d = &ctrl->channel[ch];
	key = k_spin_lock(&ctrl->lock);
	memset(s, 0, sizeof(*s));
	s->dir = MEMORY_TO_MEMORY;
	s->busy = d->running || active(regs, ch);
	s->total_copied = d->copied;
	if (!d->faulted && d->running && (regs->DSCT[ch].CTL & PDMA_DSCT_CTL_OPMODE_Msk)) {
		s->pending_length = (((regs->DSCT[ch].CTL & PDMA_DSCT_CTL_TXCNT_Msk) >>
				      PDMA_DSCT_CTL_TXCNT_Pos) +
				     1U) *
				    d->width;
	}
	rc = d->faulted ? -EIO : 0;
	k_spin_unlock(&ctrl->lock, key);
	return rc;
}

static void pdma_service_channel(const struct device *dev, uint32_t ch)
{
	struct pdma_data *ctrl = dev->data;
	const struct pdma_config *config = dev->config;
	PDMA_T *regs = config->regs;
	struct pdma_channel *d = &ctrl->channel[ch];
	k_spinlock_key_t key = k_spin_lock(&ctrl->lock);
	bool error = ((regs->ABTSTS | regs->ALIGN) & BIT(ch)) != 0U;
	bool done = (regs->TDSTS & BIT(ch)) != 0U;
	dma_callback_t cb;
	void *user;
	int event;
	bool notify;

	if (!error && !done) {
		k_spin_unlock(&ctrl->lock, key);
		return;
	}
	pdma_clear_flags(regs, ch);
	if (!d->running || d->faulted) {
		k_spin_unlock(&ctrl->lock, key);
		return;
	}
	regs->INTEN &= ~BIT(ch);
	/* Treat an apparently completed but still-active channel as an error. */
	if (error || active(regs, ch)) {
		regs->CHRST = BIT(ch);
		__DSB();
		d->faulted = true;
		d->configured = false;
		d->copied = 0;
		d->running = active(regs, ch);
		event = -EIO;
	} else {
		regs->CHCTL &= ~BIT(ch);
		d->running = false;
		d->copied = d->size;
		event = d->block_cb ? DMA_STATUS_BLOCK : DMA_STATUS_COMPLETE;
	}
	cb = d->cb;
	user = d->user;
	notify = cb != NULL && (event >= 0 || !d->error_dis);
	__DSB();
	k_spin_unlock(&ctrl->lock, key);
	/* A client receiving -EIO must stop successfully before reusing its buffer. */
	if (notify) {
		cb(dev, user, ch, event);
	}
}

static void pdma_isr(const void *arg)
{
	const struct device *dev = arg;
	const struct pdma_config *cfg = dev->config;
	uint32_t pending = cfg->regs->TDSTS | cfg->regs->ABTSTS | cfg->regs->ALIGN;

	for (uint32_t ch = 0; ch < PDMA_CHANNEL_COUNT; ch++) {
		if (pending & BIT(ch)) {
			pdma_service_channel(dev, ch);
		}
	}
}

static int pdma_init(const struct device *dev)
{
	const struct pdma_config *cfg = dev->config;
	struct numaker_scc_subsys sub = cfg->sub;
	int rc;

	if (IS_ENABLED(CONFIG_DCACHE)) {
		return -ENOTSUP;
	}
	if (!device_is_ready(cfg->clock) || !device_is_ready(cfg->reset.dev)) {
		return -ENODEV;
	}
	rc = clock_control_on(cfg->clock, (clock_control_subsys_t)&sub);
	if (rc != 0) {
		return rc;
	}
	/* PDMA0 reset is write-protected on CM303X. Preserve prior lock state. */
	unsigned int key = irq_lock();
	bool was_locked = SYS->REGLCTL == 0U;

	if (was_locked) {
		SYS_UnlockReg();
	}
	rc = reset_line_toggle_dt(&cfg->reset);
	if (was_locked) {
		SYS_LockReg();
	}
	irq_unlock(key);
	if (rc != 0) {
		return rc;
	}
	if (cfg->regs->CHCTL != 0U || cfg->regs->TACTSTS != 0U || cfg->regs->TRGSTS != 0U) {
		return -EIO;
	}
	cfg->regs->INTEN = 0;
	for (uint32_t ch = 0; ch < PDMA_CHANNEL_COUNT; ch++) {
		pdma_clear_flags(cfg->regs, ch);
	}
	IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), pdma_isr, DEVICE_DT_INST_GET(0), 0);
	irq_enable(DT_INST_IRQN(0));
	return 0;
}

static bool pdma_filter(const struct device *dev, int ch, void *filter_param)
{
	struct pdma_data *ctrl = dev->data;
	bool available;
	k_spinlock_key_t key;

	if (filter_param != NULL || ch < 0 || (unsigned int)ch >= PDMA_CHANNEL_COUNT) {
		return false;
	}
	key = k_spin_lock(&ctrl->lock);
	available = !ctrl->channel[ch].faulted && !ctrl->channel[ch].running;
	k_spin_unlock(&ctrl->lock, key);
	return available;
}

static void pdma_release(const struct device *dev, uint32_t ch)
{
	struct pdma_data *ctrl = dev->data;
	k_spinlock_key_t key;

	if (ch >= PDMA_CHANNEL_COUNT || pdma_stop(dev, ch) != 0) {
		/* The filter will keep a faulted channel out of the allocator. */
		return;
	}
	key = k_spin_lock(&ctrl->lock);
	ctrl->channel[ch].configured = false;
	ctrl->channel[ch].cb = NULL;
	ctrl->channel[ch].user = NULL;
	k_spin_unlock(&ctrl->lock, key);
}

static DEVICE_API(dma, pdma_api) = {
	.chan_release = pdma_release,
	.chan_filter = pdma_filter,
	.config = pdma_config,
	.reload = pdma_reload,
	.start = pdma_start,
	.stop = pdma_stop,
	.get_status = pdma_status,
};

static const struct pdma_config config = {
	.regs = (PDMA_T *)DT_INST_REG_ADDR(0),
	.clock = DEVICE_DT_GET(DT_PARENT(DT_INST_CLOCKS_CTLR(0))),
	.sub = {
		.subsys_id = NUMAKER_SCC_SUBSYS_ID_PCC,
		.pcc = {
			.clk_modidx = DT_INST_CLOCKS_CELL(0, clock_module_index),
			.clk_src = DT_INST_CLOCKS_CELL(0, clock_source),
			.clk_div = DT_INST_CLOCKS_CELL(0, clock_divider),
		},
	},
	.reset = RESET_DT_SPEC_INST_GET(0),
};

DEVICE_DT_INST_DEFINE(0, pdma_init, NULL, &data, &config, POST_KERNEL, CONFIG_DMA_INIT_PRIORITY,
		      &pdma_api);
