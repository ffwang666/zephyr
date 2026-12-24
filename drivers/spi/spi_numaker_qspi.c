/* SPDX-License-Identifier: Apache-2.0 */

#define DT_DRV_COMPAT nuvoton_numaker_qspi

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/clock_control_numaker.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <NuMicro.h>
#include <errno.h>
#include "spi_rtio.h"

/* Initial implementation: synchronous single-line controller transfers only. */
#define QSPI_MAX_TRANSFER_BYTES 512U
#define QSPI_WAIT_TIMEOUT_US      10000U

struct qspi_config {
	QSPI_T *regs;
	const struct device *clock;
	struct numaker_scc_subsys sub;
	struct reset_dt_spec reset;
	const struct pinctrl_dev_config *pins;
};

struct qspi_data {
	struct k_mutex lock;
	bool faulted;
};

struct cursor {
	const struct spi_buf_set *set;
	size_t index;
	size_t offset;
};

static int qspi_count_bytes(const struct spi_buf_set *set, size_t *count)
{
	*count = 0;
	if (set == NULL) {
		return 0;
	}
	if (set->count && set->buffers == NULL) {
		return -EINVAL;
	}
	for (size_t i = 0; i < set->count; i++) {
		if (set->buffers[i].len > QSPI_MAX_TRANSFER_BYTES - *count) {
			return -ENOTSUP;
		}
		*count += set->buffers[i].len;
	}
	return 0;
}

static const struct spi_buf *qspi_next_buf(struct cursor *c)
{
	if (c->set == NULL) {
		return NULL;
	}
	while (c->index < c->set->count) {
		const struct spi_buf *b = &c->set->buffers[c->index];

		if (c->offset < b->len) {
			return b;
		}
		c->index++;
		c->offset = 0;
	}
	return NULL;
}

static uint8_t qspi_next_tx(struct cursor *c)
{
	const struct spi_buf *b = qspi_next_buf(c);
	uint8_t value = 0;

	if (b != NULL) {
		if (b->buf != NULL) {
			value = ((const uint8_t *)b->buf)[c->offset];
		}
		c->offset++;
	}
	return value;
}

static void qspi_put_rx(struct cursor *c, uint8_t value)
{
	const struct spi_buf *b = qspi_next_buf(c);

	if (b != NULL) {
		if (b->buf != NULL) {
			((uint8_t *)b->buf)[c->offset] = value;
		}
		c->offset++;
	}
}

static int qspi_wait_status(QSPI_T *regs, uint32_t mask, uint32_t expected)
{
	for (uint32_t i = 0; i < QSPI_WAIT_TIMEOUT_US; i++) {
		if ((regs->STATUS & mask) == expected) {
			return 0;
		}
		k_busy_wait(1);
	}
	return -ETIMEDOUT;
}

static int qspi_transceive(const struct device *dev, const struct spi_config *cfg,
			   const struct spi_buf_set *tx, const struct spi_buf_set *rx)
{
	const struct qspi_config *c = dev->config;
	struct qspi_data *d = dev->data;
	QSPI_T *regs = c->regs;
	struct cursor tc = {.set = tx}, rcursor = {.set = rx};
	size_t nt, nr;
	uint32_t mode, divisor;
	int rc;

	if (cfg == NULL || cfg->frequency == 0) {
		return -EINVAL;
	}
	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}
	if (cfg->peripheral != 0 || spi_cs_is_gpio(cfg) ||
	    SPI_WORD_SIZE_GET(cfg->operation) != 8 ||
	    (cfg->operation & ~(SPI_WORD_SIZE_MASK | SPI_MODE_CPOL | SPI_MODE_CPHA)) ||
	    cfg->frequency < 100000U || cfg->frequency > 1000000U) {
		return -ENOTSUP;
	}
	rc = qspi_count_bytes(tx, &nt);
	if (rc != 0) {
		return rc;
	}
	rc = qspi_count_bytes(rx, &nr);
	if (rc != 0 || MAX(nt, nr) == 0) {
		return rc;
	}
	divisor = DIV_ROUND_UP(__HIRC, cfg->frequency);
	if (divisor == 0 || divisor > QSPI_CLKDIV_DIVIDER_Msk + 1U) {
		return -ENOTSUP;
	}
	switch (cfg->operation & (SPI_MODE_CPOL | SPI_MODE_CPHA)) {
	case SPI_MODE_CPHA:
		mode = QSPI_MODE_1;
		break;
	case SPI_MODE_CPOL:
		mode = QSPI_MODE_2;
		break;
	case SPI_MODE_CPOL | SPI_MODE_CPHA:
		mode = QSPI_MODE_3;
		break;
	default:
		mode = QSPI_MODE_0;
		break;
	}
	rc = k_mutex_lock(&d->lock, K_MSEC(1000));
	if (rc != 0) {
		return rc;
	}
	if (d->faulted) {
		rc = -EIO;
		goto out;
	}
	/* Disable before reconfiguring; keep CS inactive across setup. */
	rc = qspi_wait_status(regs, QSPI_STATUS_BUSY_Msk, 0);
	if (rc != 0) {
		goto recover;
	}
	regs->SSCTL = 0;
	regs->CTL &= ~QSPI_CTL_SPIEN_Msk;
	rc = qspi_wait_status(regs, QSPI_STATUS_SPIENSTS_Msk, 0);
	if (rc != 0) {
		goto recover;
	}
	regs->CLKDIV = divisor - 1U;
	regs->CTL = mode | (8U << QSPI_CTL_DWIDTH_Pos);
	regs->FIFOCTL = QSPI_FIFOCTL_TXRST_Msk | QSPI_FIFOCTL_RXRST_Msk;
	rc = qspi_wait_status(regs, QSPI_STATUS_TXRXRST_Msk, 0);
	if (rc != 0) {
		goto recover;
	}
	regs->CTL |= QSPI_CTL_SPIEN_Msk;
	rc = qspi_wait_status(regs, QSPI_STATUS_SPIENSTS_Msk, QSPI_STATUS_SPIENSTS_Msk);
	if (rc != 0) {
		goto recover;
	}
	regs->STATUS = QSPI_STATUS_RXOVIF_Msk;
	regs->SSCTL = QSPI_SSCTL_SS_Msk;
	for (size_t i = 0; i < MAX(nt, nr); i++) {
		rc = qspi_wait_status(regs, QSPI_STATUS_TXFULL_Msk, 0);
		if (rc != 0) {
			goto recover;
		}
		regs->TX = qspi_next_tx(&tc);
		rc = qspi_wait_status(regs, QSPI_STATUS_RXEMPTY_Msk, 0);
		if (rc != 0) {
			goto recover;
		}
		qspi_put_rx(&rcursor, (uint8_t)regs->RX);
		if (regs->STATUS & QSPI_STATUS_RXOVIF_Msk) {
			rc = -EIO;
			goto recover;
		}
	}
	rc = qspi_wait_status(regs, QSPI_STATUS_BUSY_Msk, 0);
	if (rc != 0) {
		goto recover;
	}
	regs->SSCTL = 0;
	goto out;
recover:
	regs->SSCTL = 0;
	if (reset_line_toggle_dt(&c->reset) != 0) {
		d->faulted = true;
	}
out:
	k_mutex_unlock(&d->lock);
	return rc;
}

static int qspi_release(const struct device *dev, const struct spi_config *cfg)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cfg);
	/* No hold-on-CS or lock-on operation is supported. */
	return -ENOTSUP;
}

static int qspi_init(const struct device *dev)
{
	const struct qspi_config *c = dev->config;
	struct qspi_data *d = dev->data;
	struct numaker_scc_subsys sub = c->sub;
	int rc;

	if (!device_is_ready(c->clock) || !device_is_ready(c->reset.dev)) {
		return -ENODEV;
	}
	if (sub.pcc.clk_src != CLK_CLKSEL2_QSPI0SEL_HIRC || sub.pcc.clk_div != 0) {
		return -EINVAL;
	}
	k_mutex_init(&d->lock);
	rc = clock_control_on(c->clock, (clock_control_subsys_t)&sub);
	if (rc != 0) {
		return rc;
	}
	rc = clock_control_configure(c->clock, (clock_control_subsys_t)&sub, NULL);
	if (rc != 0) {
		return rc;
	}
	rc = reset_line_toggle_dt(&c->reset);
	if (rc != 0) {
		return rc;
	}
	if ((CLK->CLKSEL2 & CLK_CLKSEL2_QSPI0SEL_Msk) != CLK_CLKSEL2_QSPI0SEL_HIRC ||
	    !(CLK->STATUS & CLK_STATUS_HIRCSTB_Msk)) {
		return -EIO;
	}
	c->regs->SSCTL = 0;
	return pinctrl_apply_state(c->pins, PINCTRL_STATE_DEFAULT);
}

static DEVICE_API(spi, qspi_api) = {
	.transceive = qspi_transceive,
	.release = qspi_release,
#ifdef CONFIG_SPI_RTIO
	.iodev_submit = spi_rtio_iodev_default_submit,
#endif
};

PINCTRL_DT_INST_DEFINE(0);
static const struct qspi_config config = {
	.regs = (QSPI_T *)DT_INST_REG_ADDR(0),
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
	.pins = PINCTRL_DT_INST_DEV_CONFIG_GET(0),
};
static struct qspi_data data;
SPI_DEVICE_DT_INST_DEFINE(0, qspi_init, NULL, &data, &config, POST_KERNEL, CONFIG_SPI_INIT_PRIORITY,
			  &qspi_api);
