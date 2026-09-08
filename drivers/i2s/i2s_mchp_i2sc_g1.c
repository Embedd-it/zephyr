/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Microchip Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT microchip_i2sc_g1_i2s

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(i2s_mchp_i2sc_g1, CONFIG_I2S_LOG_LEVEL);

#include <errno.h>
#include <string.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/util.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/cache.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/clock_control.h>

#if !defined(ABS)
#define ABS(a, b) ((a) > (b) ? (a) - (b) : (b) - (a))
#endif

/* Number of DMA descriptors (ring slots) per direction */
#define I2S_RING_N          CONFIG_I2S_MCHP_I2SC_G1_DMA_RING_SLOTS
/* Number of I2S frames in one ring slot */
#define I2S_SLOT_FRAMES     CONFIG_I2S_MCHP_I2SC_G1_DMA_SLOT_FRAMES
/* Largest frame in memory: 2 channels x 4 bytes (18 to 32 bit words) */
#define I2S_FRAME_BYTES_MAX 8
/* Ring slot buffer size, large enough for any word size */
#define I2S_SLOT_BYTES_MAX  (I2S_SLOT_FRAMES * I2S_FRAME_BYTES_MAX)

BUILD_ASSERT(I2S_RING_N >= 2, "At least two DMA ring slots are required");
BUILD_ASSERT(I2S_RING_N <= 32, "Slot state is tracked in 32-bit masks");
#ifdef CONFIG_DMA_MCHP_XDMAC_G1_DESC_COUNT
BUILD_ASSERT(I2S_RING_N <= CONFIG_DMA_MCHP_XDMAC_G1_DESC_COUNT,
	     "DMA ring slots exceed the number of XDMAC descriptors");
#endif

struct i2s_mchp_i2sc_config {
	i2sc_registers_t *regs;
	void (*irq_config)(const struct device *dev);
	const struct device *clock;
	clock_control_subsys_t clock_cfg;
	const struct pinctrl_dev_config *pcfg;
	uint8_t irq_id;
	bool loopback;
	uint32_t mclk_ratio;
	const struct device *dma_dev;
	const uint32_t dma_tx_channel;
	const uint32_t dma_tx_perid;
	const uint32_t dma_rx_channel;
	const uint32_t dma_rx_perid;
	uint8_t *rx_ring;
	uint8_t *tx_ring;
};

struct i2s_mchp_i2sc_block {
	void *mem_block;
	size_t size;
};

struct i2s_mchp_i2sc_stream {
	const struct device *dma_dev;
	uint32_t dma_channel;
	uint32_t dma_perid;
	struct dma_config dma_config;
	bool draining;
	enum i2s_state state;
	bool i2s_configured;
	bool dma_configured;
	struct i2s_config cfg;
	struct k_msgq queue;
	size_t blocks_nr;
	struct i2s_mchp_i2sc_block *blocks;
	/* Cyclic DMA ring owned by the driver, I2S_RING_N slots of 'slot_size' bytes.
	 * DMA always transfers whole slots.
	 */
	struct dma_block_config ring_blk[I2S_RING_N];
	uint8_t *ring;
	size_t slot_size;
	/* Ring slot whose completion is reported by the next DMA callback */
	uint8_t ring_idx;
	/* TX: application blocks stay in the queue until their last slot is sent, so
	 * STOP keeps unsent blocks queued. A block occupies ceil(size / slot_size)
	 * consecutive slots, it always starts at a slot boundary and its last slot is
	 * padded with silence.
	 */
	/* Number of slots holding application data, starting at 'ring_idx' */
	uint8_t tx_filled;
	/* Slots holding application data */
	uint32_t tx_data_mask;
	/* Slots holding the last part of an application block */
	uint32_t tx_last_mask;
	/* Queue index of the block copied next and bytes of it already copied */
	uint32_t tx_copy_idx;
	size_t tx_copy_off;
	/* RX: application block being assembled from ring slots */
	void *rx_mem_block;
	size_t rx_off;
};

struct i2s_mchp_i2sc_data {
	const struct device *dev;
	uint32_t cr_reg;
	bool in_loopback;
	struct k_spinlock lock;
	struct i2s_mchp_i2sc_stream rx_stream;
	struct i2s_mchp_i2sc_stream tx_stream;
	struct i2s_mchp_i2sc_block rx_blocks[CONFIG_I2S_MCHP_I2SC_G1_RX_BLOCK_COUNT];
	/* TX queue also holds the blocks copied into the ring but not yet sent */
	struct i2s_mchp_i2sc_block tx_blocks[CONFIG_I2S_MCHP_I2SC_G1_TX_BLOCK_COUNT + I2S_RING_N];
};

static inline struct i2s_mchp_i2sc_stream *
i2s_mchp_i2sc_get_stream(struct i2s_mchp_i2sc_data *const dev_data, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_stream *stream = NULL;

	if (dir == I2S_DIR_RX) {
		stream = &dev_data->rx_stream;
	} else if (dir == I2S_DIR_TX) {
		stream = &dev_data->tx_stream;
	}

	return stream;
}

static inline uint8_t *i2s_mchp_i2sc_ring_slot(struct i2s_mchp_i2sc_stream *stream, uint8_t idx)
{
	return &stream->ring[idx * stream->slot_size];
}

static inline int i2s_mchp_i2sc_dma_config(struct i2s_mchp_i2sc_stream *stream)
{
	int ret = dma_config(stream->dma_dev, stream->dma_channel, &stream->dma_config);

	if (ret == 0) {
		stream->dma_configured = true;
	}

	return ret;
}

static inline void i2s_mchp_i2sc_dma_stop(struct i2s_mchp_i2sc_stream *stream)
{
	if (stream->dma_configured) {
		(void)dma_stop(stream->dma_dev, stream->dma_channel);
	}
}

static inline int i2s_mchp_i2sc_dma_start(struct i2s_mchp_i2sc_stream *stream)
{
	return dma_start(stream->dma_dev, stream->dma_channel);
}

static inline uint32_t i2s_mchp_i2sc_word_size_to_bytes(uint32_t word_size)
{
	return (word_size <= 8) ? 1 : (word_size <= 16) ? 2 : 4;
}

/* Use compact mode whenever possible: since it packs two samples into the HW buffer
 * at once, it avoids the RX/TX channel flip that could otherwise occur when only
 * a single sample is picked up. It also reduces the number of DMA transfers.
 */
static inline uint32_t i2s_mchp_i2sc_word_size_to_dma_bytes(uint32_t word_size)
{
	return (word_size == 8) ? 2 : (word_size == 16) ? 4 : 4;
}

/* Size of one frame (both channels) in memory and in DMA transfers */
static inline uint32_t i2s_mchp_i2sc_frame_bytes(uint32_t word_size)
{
	return i2s_mchp_i2sc_word_size_to_bytes(word_size) * 2;
}

static inline uint32_t i2s_mchp_i2sc_get_freq(const struct i2s_config *i2s_cfg)
{
	return (i2s_mchp_i2sc_word_size_to_bytes(i2s_cfg->word_size) * 8 * i2s_cfg->frame_clk_freq *
		i2s_cfg->channels);
}

/* Divider is in 'field' format */
static inline uint32_t i2s_mchp_i2sc_ck_calc_div(uint32_t clkin_freq, uint32_t clkout_freq)
{
	uint32_t ck_div = (((clkin_freq / 2) / clkout_freq) - 1) * 2;

	return ck_div;
}

/* Divider is in 'field' format */
static inline uint32_t i2s_mchp_i2sc_ck_calc_freq(uint32_t clkin_freq, uint32_t divider)
{
	return (clkin_freq / 2) / ((divider / 2) + 1);
}

/* Divider is in 'field' format */
static inline uint32_t i2s_mchp_i2sc_mck_calc_freq(uint32_t clkin_freq, uint32_t divider)
{
	return clkin_freq / (divider + 1);
}

/* Divider is in 'field' format */
static inline uint32_t i2s_mchp_i2sc_mck_calc_div(uint32_t clkin_freq, uint32_t clkout_freq)
{
	uint32_t mck_div = (clkin_freq / clkout_freq) - 1;
	uint32_t mck_freq_lo = i2s_mchp_i2sc_mck_calc_freq(clkin_freq, mck_div);
	uint32_t mck_freq_hi = i2s_mchp_i2sc_mck_calc_freq(clkin_freq, mck_div + 1);

	/* Choose divider with smaller error */
	if (ABS(clkout_freq, mck_freq_hi) < ABS(clkout_freq, mck_freq_lo)) {
		mck_div = mck_div + 1;
	}

	return mck_div;
}

static void i2s_mchp_i2sc_calculate_dividers(uint32_t clkin_freq, uint32_t clkout_freq,
					     uint32_t ratio, uint32_t *ck_div, uint32_t *mck_div)
{
	uint32_t ck_div_hi, ck_div_lo;
	uint32_t mck_freq_hi, mck_freq_lo;
	uint32_t new_freq_hi, new_freq_lo;
	uint32_t mck_div_hi, mck_div_lo;
	uint32_t real_mck_freq_hi, real_mck_freq_lo;
	uint64_t rel_error_hi, rel_error_lo;

	ck_div_hi = i2s_mchp_i2sc_ck_calc_div(clkin_freq, clkout_freq);

	/* Next divider is due nature of formula +2 */
	ck_div_lo = ck_div_hi + 2;
	new_freq_hi = i2s_mchp_i2sc_ck_calc_freq(clkin_freq, ck_div_hi);
	new_freq_lo = i2s_mchp_i2sc_ck_calc_freq(clkin_freq, ck_div_lo);

	mck_freq_hi = new_freq_hi * ratio;
	mck_freq_lo = new_freq_lo * ratio;

	mck_div_hi = i2s_mchp_i2sc_mck_calc_div(clkin_freq, mck_freq_hi);
	mck_div_lo = i2s_mchp_i2sc_mck_calc_div(clkin_freq, mck_freq_lo);

	real_mck_freq_hi = i2s_mchp_i2sc_mck_calc_freq(clkin_freq, mck_div_hi);
	real_mck_freq_lo = i2s_mchp_i2sc_mck_calc_freq(clkin_freq, mck_div_lo);

	rel_error_hi = ABS(mck_freq_hi, real_mck_freq_hi);
	rel_error_hi *= mck_freq_lo;

	rel_error_lo = ABS(mck_freq_lo, real_mck_freq_lo);
	rel_error_lo *= mck_freq_hi;

	/* Prioritize CK/MCK ratio precision over sampling frequency */
	if (rel_error_hi < rel_error_lo) {
		*ck_div = ck_div_hi;
		*mck_div = mck_div_hi;
	} else {
		*ck_div = ck_div_lo;
		*mck_div = mck_div_lo;
	}
}

static void i2s_mchp_i2sc_stream_set_state(struct i2s_mchp_i2sc_stream *stream,
					   enum i2s_state state)
{
	stream->state = state;
}

static void i2s_mchp_i2sc_stream_clean_queue(struct i2s_mchp_i2sc_stream *stream)
{
	int ret = 0;
	struct i2s_mchp_i2sc_block block;

	do {
		ret = k_msgq_get(&stream->queue, &block, K_NO_WAIT);
		if ((ret == 0) && (block.mem_block != NULL)) {
			k_mem_slab_free(stream->cfg.mem_slab, block.mem_block);
		}
	} while (ret == 0);
}

static void i2s_mchp_i2sc_stop_rx(const struct device *dev)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;
	struct i2s_mchp_i2sc_stream *stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);

	i2s_mchp_i2sc_dma_stop(stream);

	regs->I2SC_CR = I2SC_CR_RXDIS_Msk;
	dev_data->cr_reg &= (~I2SC_CR_RXEN_Msk);
	if (dev_data->cr_reg == 0) {
		regs->I2SC_CR = I2SC_CR_CKDIS_Msk;
	}

	/* Empty remaining sample, otherwise next transfer will pick it */
	if (regs->I2SC_SR & I2SC_SR_RXRDY_Msk) {
		(void)regs->I2SC_RHR;
	}
}

static void i2s_mchp_i2sc_stop_tx(const struct device *dev)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;
	struct i2s_mchp_i2sc_stream *stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);

	i2s_mchp_i2sc_dma_stop(stream);

	regs->I2SC_CR = I2SC_CR_TXDIS_Msk;
	dev_data->cr_reg &= (~I2SC_CR_TXEN_Msk);
	if (dev_data->cr_reg == 0) {
		regs->I2SC_CR = I2SC_CR_CKDIS_Msk;
	}
}

/* Configure a cyclic DMA transfer over the driver owned ring of I2S_RING_N slots.
 * The block list is NULL terminated, the wrap-around is requested by 'cyclic'.
 */
static int i2s_mchp_i2sc_ring_config(struct i2s_mchp_i2sc_stream *stream, uint32_t fifo_addr)
{
	bool rx = (stream->dma_config.channel_direction == PERIPHERAL_TO_MEMORY);

	for (int i = 0; i < I2S_RING_N; i++) {
		struct dma_block_config *blk = &stream->ring_blk[i];
		uint32_t mem_addr = (uint32_t)i2s_mchp_i2sc_ring_slot(stream, i);

		memset(blk, 0, sizeof(*blk));
		blk->block_size = stream->slot_size;
		blk->source_address = rx ? fifo_addr : mem_addr;
		blk->dest_address = rx ? mem_addr : fifo_addr;
		blk->source_addr_adj = rx ? DMA_ADDR_ADJ_NO_CHANGE : DMA_ADDR_ADJ_INCREMENT;
		blk->dest_addr_adj = rx ? DMA_ADDR_ADJ_INCREMENT : DMA_ADDR_ADJ_NO_CHANGE;
		blk->next_block = ((i + 1) < I2S_RING_N) ? &stream->ring_blk[i + 1] : NULL;
	}

	stream->dma_config.head_block = &stream->ring_blk[0];
	stream->dma_config.block_count = I2S_RING_N;
	stream->dma_config.cyclic = 1;
	stream->ring_idx = 0;

	return i2s_mchp_i2sc_dma_config(stream);
}

/* Copy 'len' bytes into a TX ring slot and pad the rest of the slot with silence.
 * DMA always transfers whole slots, so the last slot of a block shorter than a
 * multiple of the slot size is sent with trailing silence.
 */
static void i2s_mchp_i2sc_tx_copy_slot(struct i2s_mchp_i2sc_stream *stream, uint8_t idx,
				       const uint8_t *src, size_t len)
{
	uint8_t *slot = i2s_mchp_i2sc_ring_slot(stream, idx);

	if (len != 0) {
		memcpy(slot, src, len);
	}
	memset(slot + len, 0, stream->slot_size - len);

	(void)sys_cache_data_flush_range(slot, stream->slot_size);
}

/* Forget the TX ring content: all slots silent, copying restarts at the queue head */
static void i2s_mchp_i2sc_tx_ring_reset(struct i2s_mchp_i2sc_stream *stream)
{
	stream->tx_filled = 0;
	stream->tx_data_mask = 0;
	stream->tx_last_mask = 0;
	stream->tx_copy_idx = 0;
	stream->tx_copy_off = 0;
}

/* Copy queued application data into the free ring slots following the filled ones.
 * Only blocks with queue index lower than 'max_blocks' are copied. Blocks are only
 * peeked, they leave the queue once their last slot has been sent.
 */
static void i2s_mchp_i2sc_tx_refill(struct i2s_mchp_i2sc_stream *stream, uint32_t max_blocks)
{
	struct i2s_mchp_i2sc_block block;

	while ((stream->tx_filled < I2S_RING_N) && (stream->tx_copy_idx < max_blocks) &&
	       (k_msgq_peek_at(&stream->queue, &block, stream->tx_copy_idx) == 0)) {
		uint8_t idx = (stream->ring_idx + stream->tx_filled) % I2S_RING_N;
		size_t len = MIN(block.size - stream->tx_copy_off, stream->slot_size);

		i2s_mchp_i2sc_tx_copy_slot(
			stream, idx, (const uint8_t *)block.mem_block + stream->tx_copy_off, len);
		stream->tx_copy_off += len;
		stream->tx_data_mask |= BIT(idx);

		if (stream->tx_copy_off >= block.size) {
			/* Whole block copied, continue with the next queued one */
			stream->tx_last_mask |= BIT(idx);
			stream->tx_copy_idx++;
			stream->tx_copy_off = 0;
		} else {
			stream->tx_last_mask &= ~BIT(idx);
		}

		stream->tx_filled++;
	}
}

/* STOP: keep in the ring only the slots of the block being sent, the following slots
 * are silenced and their blocks stay queued for the next START.
 */
static void i2s_mchp_i2sc_tx_trim_to_current_block(struct i2s_mchp_i2sc_stream *stream)
{
	uint8_t keep = 0;

	while (keep < stream->tx_filled) {
		uint8_t idx = (stream->ring_idx + keep) % I2S_RING_N;

		keep++;
		if ((stream->tx_last_mask & BIT(idx)) != 0) {
			break;
		}
	}

	for (uint8_t n = keep; n < stream->tx_filled; n++) {
		uint8_t idx = (stream->ring_idx + n) % I2S_RING_N;

		i2s_mchp_i2sc_tx_copy_slot(stream, idx, NULL, 0);
		stream->tx_data_mask &= ~BIT(idx);
		stream->tx_last_mask &= ~BIT(idx);
	}

	if (keep < stream->tx_filled) {
		/* The current block is fully in the ring, copy nothing more */
		stream->tx_filled = keep;
		stream->tx_copy_idx = 1;
		stream->tx_copy_off = 0;
	}
}

/* Release the RX application block being assembled */
static void i2s_mchp_i2sc_rx_free_partial(struct i2s_mchp_i2sc_stream *stream)
{
	if (stream->rx_mem_block != NULL) {
		k_mem_slab_free(stream->cfg.mem_slab, stream->rx_mem_block);
		stream->rx_mem_block = NULL;
	}
	stream->rx_off = 0;
}

static int i2s_mchp_i2sc_stream_start_rx(const struct device *dev)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;
	struct i2s_mchp_i2sc_stream *stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
	int ret;

	i2s_mchp_i2sc_rx_free_partial(stream);
	(void)sys_cache_data_flush_and_invd_range(stream->ring, I2S_RING_N * stream->slot_size);

	ret = i2s_mchp_i2sc_ring_config(stream, (uint32_t)(&(regs->I2SC_RHR)));
	if (ret != 0) {
		return ret;
	}

	return i2s_mchp_i2sc_dma_start(stream);
}

static int i2s_mchp_i2sc_stream_start_tx(const struct device *dev)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;
	struct i2s_mchp_i2sc_stream *stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
	int ret;

	/* Start with a silent ring, slot 0 is sent first */
	i2s_mchp_i2sc_tx_ring_reset(stream);
	stream->ring_idx = 0;
	for (uint8_t i = 0; i < I2S_RING_N; i++) {
		i2s_mchp_i2sc_tx_copy_slot(stream, i, NULL, 0);
	}

	/* Copy queued data, later data is copied by write() or the DMA callback */
	i2s_mchp_i2sc_tx_refill(stream, UINT32_MAX);

	/* At least one application block is required */
	if (stream->tx_filled == 0) {
		return -ENOMSG;
	}

	ret = i2s_mchp_i2sc_ring_config(stream, (uint32_t)(&(regs->I2SC_THR)));
	if (ret != 0) {
		return ret;
	}

	return i2s_mchp_i2sc_dma_start(stream);
}

/* Copy one received slot into application blocks. Slots and application blocks are
 * not aligned, a slot may complete one block and start the next one.
 * Returns true when an application block has been completed and queued.
 */
static bool i2s_mchp_i2sc_rx_store_slot(struct i2s_mchp_i2sc_stream *stream, const uint8_t *src,
					bool stop_at_block_end)
{
	size_t remain = stream->slot_size;
	size_t block_size = stream->cfg.block_size;
	struct i2s_mchp_i2sc_block block;
	bool block_done = false;

	while (remain > 0) {
		size_t len;

		if (stream->rx_mem_block == NULL) {
			if (k_mem_slab_alloc(stream->cfg.mem_slab, &stream->rx_mem_block,
					     K_NO_WAIT) != 0) {
				/* RX overrun: no free application block */
				stream->rx_mem_block = NULL;
				i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_ERROR);
				break;
			}
			stream->rx_off = 0;
		}

		len = MIN(remain, block_size - stream->rx_off);
		memcpy((uint8_t *)stream->rx_mem_block + stream->rx_off, src, len);
		stream->rx_off += len;
		src += len;
		remain -= len;

		if (stream->rx_off == block_size) {
			block.mem_block = stream->rx_mem_block;
			block.size = block_size;
			stream->rx_mem_block = NULL;
			stream->rx_off = 0;

			if (k_msgq_put(&stream->queue, &block, K_NO_WAIT) != 0) {
				/* RX overrun: application does not read */
				k_mem_slab_free(stream->cfg.mem_slab, block.mem_block);
				i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_ERROR);
				break;
			}

			block_done = true;
			if (stop_at_block_end) {
				/* Rest of the slot belongs to a block that is not received */
				break;
			}
		}
	}

	return block_done;
}

/* Called by DMA after each completed ring slot (BIS), executed in the interrupt context */
static void i2s_mchp_i2sc_dma_rx_complete(const struct device *dma_dev, void *arg, uint32_t id,
					  int error_code)
{
	const struct device *dev = (const struct device *)(arg);
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
	bool stopping, block_done = false;
	k_spinlock_key_t key;
	uint8_t *slot;

	key = k_spin_lock(&dev_data->lock);

	slot = i2s_mchp_i2sc_ring_slot(stream, stream->ring_idx);
	stream->ring_idx = (stream->ring_idx + 1) % I2S_RING_N;

	stopping = (stream->state == I2S_STATE_STOPPING) && !stream->draining;

	if (unlikely(error_code < 0)) {
		i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_ERROR);
	} else if ((stream->state == I2S_STATE_RUNNING) || (stream->state == I2S_STATE_STOPPING)) {
		(void)sys_cache_data_invd_range(slot, stream->slot_size);
		block_done = i2s_mchp_i2sc_rx_store_slot(stream, slot, stopping);
	}

	if ((stream->state == I2S_STATE_STOPPING) && !stream->draining && block_done) {
		/* STOP: the current application block has been received */
		i2s_mchp_i2sc_stop_rx(dev);
		i2s_mchp_i2sc_rx_free_partial(stream);
		i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
	} else if (stream->state == I2S_STATE_ERROR) {
		i2s_mchp_i2sc_stop_rx(dev);
		i2s_mchp_i2sc_rx_free_partial(stream);
	}

	k_spin_unlock(&dev_data->lock, key);
}

/* Called by DMA after each completed ring slot (BIS), executed in the interrupt context */
static void i2s_mchp_i2sc_dma_tx_complete(const struct device *dma_dev, void *arg, uint32_t id,
					  int error_code)
{
	const struct device *dev = (const struct device *)(arg);
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
	struct i2s_mchp_i2sc_block block;
	bool block_done = false;
	k_spinlock_key_t key;
	uint8_t idx;

	key = k_spin_lock(&dev_data->lock);

	/* Slot 'idx' has been sent, DMA now sends slot 'ring_idx' */
	idx = stream->ring_idx;
	stream->ring_idx = (idx + 1) % I2S_RING_N;

	if ((stream->tx_data_mask & BIT(idx)) != 0) {
		stream->tx_filled--;

		if ((stream->tx_last_mask & BIT(idx)) != 0) {
			/* Last slot of the queue head block sent, release the block */
			if (k_msgq_get(&stream->queue, &block, K_NO_WAIT) == 0) {
				k_mem_slab_free(stream->cfg.mem_slab, block.mem_block);
			}
			stream->tx_copy_idx--;
			block_done = true;
		}
	}

	/* Slot 'idx' is sent again after I2S_RING_N - 1 slots: silent unless refilled */
	stream->tx_data_mask &= ~BIT(idx);
	stream->tx_last_mask &= ~BIT(idx);
	i2s_mchp_i2sc_tx_copy_slot(stream, idx, NULL, 0);

	if (unlikely(error_code < 0)) {
		i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_ERROR);
	} else if (stream->state == I2S_STATE_RUNNING) {
		i2s_mchp_i2sc_tx_refill(stream, UINT32_MAX);

		if (stream->tx_filled == 0) {
			/* TX underrun: no application data to send */
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_ERROR);
		}
	} else if (stream->state == I2S_STATE_STOPPING) {
		/* DRAIN: all queued blocks, STOP: only the rest of the current block */
		i2s_mchp_i2sc_tx_refill(stream, stream->draining ? UINT32_MAX : 1);
	}

	if ((stream->state == I2S_STATE_STOPPING) &&
	    ((stream->tx_filled == 0) || (!stream->draining && block_done))) {
		/* STOP: the current block has been sent, unsent blocks stay queued.
		 * DRAIN: all queued blocks have been sent.
		 * Release RX from the combined DIR_BOTH drain.
		 */
		dev_data->rx_stream.draining = false;
		i2s_mchp_i2sc_stop_tx(dev);
		i2s_mchp_i2sc_tx_ring_reset(stream);
		i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
	} else if (stream->state == I2S_STATE_ERROR) {
		/* Release RX too, otherwise it would wait forever for the end of the drain */
		dev_data->rx_stream.draining = false;
		i2s_mchp_i2sc_stop_tx(dev);
		i2s_mchp_i2sc_tx_ring_reset(stream);
		i2s_mchp_i2sc_stream_clean_queue(stream);
	}

	k_spin_unlock(&dev_data->lock, key);
}

static void i2s_mchp_i2sc_isr(const struct device *dev)
{
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;

	LOG_ERR("Unexpected I2S interrupt 0x%x : 0x%x", regs->I2SC_SR, regs->I2SC_MR);
	regs->I2SC_IDR = I2SC_IDR_Msk;
}

static bool i2s_mchp_i2sc_check_invalid_options(const struct device *dev,
						const struct i2s_config *i2s_cfg, enum i2s_dir dir,
						int *ret)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;

	if (i2s_cfg->frame_clk_freq == 0) {
		if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
			stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_NOT_READY);
		}
		if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
			stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_NOT_READY);
		}
		/* test_i2s_unconfigured_access requires 0 */
		*ret = 0;
		return true;
	}

	/* Perihperal supports only I2S */
	if ((i2s_cfg->format & I2S_FMT_DATA_FORMAT_MASK) != I2S_FMT_DATA_FORMAT_I2S) {
		*ret = -ENOTSUP;
		return true;
	}

	if (i2s_cfg->format & I2S_FMT_DATA_ORDER_LSB) {
		*ret = -EINVAL;
		return true;
	}

	if (i2s_cfg->channels != 2) {
		*ret = -EINVAL;
		return true;
	}

	if (i2s_cfg->options & I2S_OPT_PINGPONG) {
		*ret = -EINVAL;
		return true;
	}

	if (i2s_cfg->word_size != 8 && i2s_cfg->word_size != 16 && i2s_cfg->word_size != 18 &&
	    i2s_cfg->word_size != 20 && i2s_cfg->word_size != 24 && i2s_cfg->word_size != 32) {
		*ret = -EINVAL;
		return true;
	}

	/* Block must consist of whole frames */
	if ((i2s_cfg->block_size == 0) ||
	    ((i2s_cfg->block_size % i2s_mchp_i2sc_frame_bytes(i2s_cfg->word_size)) != 0)) {
		*ret = -EINVAL;
		return true;
	}

	return false;
}

static uint32_t i2s_mchp_i2sc_convert_word_size(const struct i2s_config *i2s_cfg)
{
	uint32_t reg_mr = 0;

	switch (i2s_cfg->word_size) {
	case 8:
		reg_mr |= I2SC_MR_DATALENGTH(I2SC_MR_DATALENGTH_8_BITS_COMPACT_Val);
		break;
	case 16:
		reg_mr |= I2SC_MR_DATALENGTH(I2SC_MR_DATALENGTH_16_BITS_COMPACT_Val);
		break;
	case 18:
		reg_mr |= I2SC_MR_DATALENGTH(I2SC_MR_DATALENGTH_18_BITS_Val);
		break;
	case 20:
		reg_mr |= I2SC_MR_DATALENGTH(I2SC_MR_DATALENGTH_20_BITS_Val);
		break;
	case 24:
		reg_mr |= I2SC_MR_DATALENGTH(I2SC_MR_DATALENGTH_24_BITS_Val);
		break;
	case 32:
		reg_mr |= I2SC_MR_DATALENGTH(I2SC_MR_DATALENGTH_32_BITS_Val);
		break;
	}

	return reg_mr;
}

static int i2s_mchp_i2sc_check_stream(struct i2s_mchp_i2sc_stream *stream)
{
	return (stream->state != I2S_STATE_NOT_READY && stream->state != I2S_STATE_READY) ? -EINVAL
											  : 0;
}

static int i2s_mchp_i2sc_check_complementary_stream(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;

	stream = i2s_mchp_i2sc_get_stream(dev_data, dir);
	if (stream == NULL) {
		return -EINVAL;
	}

	return i2s_mchp_i2sc_check_stream(stream);
}

static int i2s_mchp_i2sc_configure_stream(const struct device *dev,
					  const struct i2s_config *i2s_cfg, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;
	int ret;

	stream = i2s_mchp_i2sc_get_stream(dev_data, dir);
	if (stream == NULL) {
		return -EINVAL;
	}

	ret = i2s_mchp_i2sc_check_stream(stream);
	if (ret != 0) {
		return ret;
	}

	i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_NOT_READY);
	stream->i2s_configured = false;

	i2s_mchp_i2sc_stream_clean_queue(stream);
	i2s_mchp_i2sc_rx_free_partial(stream);
	i2s_mchp_i2sc_tx_ring_reset(stream);

	/* Peripheral can be i2s_configured only when TX/RX is disabled */
	stream->cfg = *i2s_cfg;
	stream->dma_config.source_data_size =
		i2s_mchp_i2sc_word_size_to_dma_bytes(stream->cfg.word_size);
	stream->dma_config.dest_data_size =
		i2s_mchp_i2sc_word_size_to_dma_bytes(stream->cfg.word_size);
	stream->slot_size = I2S_SLOT_FRAMES * i2s_mchp_i2sc_frame_bytes(stream->cfg.word_size);

	return 0;
}

static bool i2s_mchp_i2sc_is_loopback(const struct i2s_mchp_i2sc_config *const dev_config,
				      const struct i2s_config *i2s_cfg)
{
	return (((i2s_cfg->options & I2S_OPT_LOOPBACK) != 0) || dev_config->loopback);
}

static int i2s_mchp_i2sc_configure(const struct device *dev, enum i2s_dir dir,
				   const struct i2s_config *i2s_cfg)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;
	struct i2s_mchp_i2sc_stream *stream;
	uint32_t reg_mr = 0, mck_div, ck_div, clkin_freq, sample_freq;
	k_spinlock_key_t key;
	int ret, opt_ret = 0;

	key = k_spin_lock(&dev_data->lock);

	do {
		/* Check state of the streams, transition to NOT_READY and unconfigured */
		if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
			ret = i2s_mchp_i2sc_check_complementary_stream(dev, I2S_DIR_TX);
			if (ret) {
				break;
			}
			ret = i2s_mchp_i2sc_configure_stream(dev, i2s_cfg, I2S_DIR_RX);
			if (ret != 0) {
				break;
			}
		}

		if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
			ret = i2s_mchp_i2sc_check_complementary_stream(dev, I2S_DIR_RX);
			if (ret) {
				break;
			}
			ret = i2s_mchp_i2sc_configure_stream(dev, i2s_cfg, I2S_DIR_TX);
			if (ret != 0) {
				break;
			}
		}

		/* Return on invalid options, stream is at this moment NOT_READY */
		if (i2s_mchp_i2sc_check_invalid_options(dev, i2s_cfg, dir, &opt_ret)) {
			ret = opt_ret;
			break;
		}

		dev_data->in_loopback = i2s_mchp_i2sc_is_loopback(dev_config, i2s_cfg);
		if (!dev_data->in_loopback || (dir != I2S_DIR_RX)) {
			/* Zephyr 'i2s_config' requires to always use 2 channels for I2S */
			reg_mr |= I2SC_MR_RXMONO(0) | I2SC_MR_TXMONO(0);

			/* Client/host selection */
			if ((i2s_cfg->options & I2S_OPT_BIT_CLK_TARGET) == 0) {
				reg_mr |= I2SC_MR_MODE(I2SC_MR_MODE_MASTER_Val);
			} else {
				reg_mr |= I2SC_MR_MODE(I2SC_MR_MODE_SLAVE_Val);
			}

			/* Single DMA for all I2S channels of single direction */
			reg_mr |= I2SC_MR_RXDMA(0);
			reg_mr |= I2SC_MR_TXDMA(0);
			reg_mr |= I2SC_MR_TXSAME(1);
			reg_mr |= i2s_mchp_i2sc_convert_word_size(i2s_cfg);

			/* Convervative choice for 24/20/18 bit depth */
			reg_mr |= I2SC_MR_IWS(1);

			/* Enable loopback */
			if (dev_data->in_loopback) {
				reg_mr |= I2SC_MR_RXLOOP(1);
			}

			if ((i2s_cfg->options & I2S_OPT_BIT_CLK_TARGET) == 0) {
				sample_freq = i2s_mchp_i2sc_get_freq(i2s_cfg);

				/* Enabled MCLK, setup internal dividers */
				if (dev_config->mclk_ratio != 0) {
					ret = clock_control_get_rate(dev_config->clock,
								     dev_config->clock_cfg,
								     &clkin_freq);
					if (ret != 0) {
						break;
					}
					i2s_mchp_i2sc_calculate_dividers(clkin_freq, sample_freq,
									 dev_config->mclk_ratio,
									 &ck_div, &mck_div);
					if (mck_div == 0) {
						/* Zero is invalid value and causes non functional
						 * clock
						 */
						LOG_ERR("Requested ratio %d is out of divider "
							"range",
							dev_config->mclk_ratio);
						ret = -ENOTSUP;
						break;
					}
					reg_mr |= I2SC_MR_IMCKDIV(mck_div);
					reg_mr |= I2SC_MR_IMCKFS(ck_div);
					reg_mr |= I2SC_MR_IMCKMODE(1);
				} else {
					/* When MCLK is disabled the only available divider is in
					 * Clock Module
					 */
					clock_control_set_rate(
						dev_config->clock, dev_config->clock_cfg,
						(clock_control_subsys_rate_t)sample_freq);
				}
			}

			/* Reset peripheral to default (disabled) state,
			 * MR must be written only when TX/RX/CK is disabled
			 */
			regs->I2SC_CR = I2SC_CR_SWRST_Msk;
			regs->I2SC_MR = reg_mr;
		}

		/* Transition stream to READY */
		if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
			stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
			stream->i2s_configured = true;
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
		}
		if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
			stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
			stream->i2s_configured = true;
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
		}
	} while (0);

	k_spin_unlock(&dev_data->lock, key);

	return ret;
}

static const struct i2s_config *i2s_mchp_i2sc_config_get(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;

	stream = i2s_mchp_i2sc_get_stream(dev_data, dir);
	return stream->i2s_configured ? &stream->cfg : NULL;
}

static int i2s_mchp_i2sc_read(const struct device *dev, void **mem_block, size_t *size)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;
	struct i2s_mchp_i2sc_block block;
	k_timeout_t timeout_ms;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&dev_data->lock);
	stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
	timeout_ms = K_MSEC(stream->cfg.timeout);

	if (stream->state == I2S_STATE_NOT_READY || !stream->i2s_configured) {
		ret = -EIO;
	} else if (stream->state == I2S_STATE_ERROR) {
		timeout_ms = K_NO_WAIT;
	}
	k_spin_unlock(&dev_data->lock, key);

	if (ret != 0) {
		return ret;
	}

	ret = k_msgq_get(&stream->queue, &block, timeout_ms);
	if (ret != 0) {
		return ret == -ENOMSG ? -EIO : ret;
	}

	*mem_block = block.mem_block;
	*size = block.size;

	return ret;
}

static int i2s_mchp_i2sc_write(const struct device *dev, void *mem_block, size_t size)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;
	struct i2s_mchp_i2sc_block block = {.mem_block = mem_block, .size = size};
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&dev_data->lock);
	stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
	if ((stream->state != I2S_STATE_RUNNING && stream->state != I2S_STATE_READY) ||
	    !stream->i2s_configured) {
		ret = -EIO;
	}

	if ((ret == 0) && (size > stream->cfg.block_size)) {
		ret = -EIO;
	}
	k_spin_unlock(&dev_data->lock, key);

	if (ret != 0) {
		return ret;
	}

	ret = k_msgq_put(&stream->queue, &block, K_NO_WAIT);
	if (ret == -ENOMSG) {
		return -EIO;
	}

	if (ret == 0) {
		/* Move the block to a free ring slot right away, so it is not missed by
		 * DMA when the ring was started with less than I2S_RING_N blocks
		 */
		key = k_spin_lock(&dev_data->lock);
		if (stream->state == I2S_STATE_RUNNING) {
			i2s_mchp_i2sc_tx_refill(stream, UINT32_MAX);
		}
		k_spin_unlock(&dev_data->lock, key);
	}

	return ret;
}

static int i2s_mchp_i2sc_stream_start(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;
	struct i2s_mchp_i2sc_stream *stream;
	k_spinlock_key_t key;
	int rx_ret = 0, tx_ret = 0;

	key = k_spin_lock(&dev_data->lock);
	if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
		if (stream->state == I2S_STATE_READY) {
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_RUNNING);
		} else {
			rx_ret = -EIO;
		}
		if ((rx_ret == 0) && i2s_mchp_i2sc_stream_start_rx(dev) != 0) {
			rx_ret = -EIO;
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_ERROR);
		}
	}

	if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
		if (stream->state == I2S_STATE_READY) {
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_RUNNING);
		} else {
			tx_ret = -EIO;
		}
		if ((tx_ret == 0) && i2s_mchp_i2sc_stream_start_tx(dev) != 0) {
			tx_ret = -EIO;
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_ERROR);
		}
	}

	if (rx_ret == 0 && tx_ret == 0) {
		if (dev_data->in_loopback) {
			if (dir != I2S_DIR_RX) {
				dev_data->cr_reg |= I2SC_CR_RXEN_Msk | I2SC_CR_TXEN_Msk;
				regs->I2SC_CR =
					I2SC_CR_RXEN_Msk | I2SC_CR_TXEN_Msk | I2SC_CR_CKEN_Msk;
			}
		} else if (dir == I2S_DIR_RX) {
			dev_data->cr_reg |= I2SC_CR_RXEN_Msk;
			regs->I2SC_CR = I2SC_CR_RXEN_Msk | I2SC_CR_CKEN_Msk;
		} else if (dir == I2S_DIR_TX) {
			dev_data->cr_reg |= I2SC_CR_TXEN_Msk;
			regs->I2SC_CR = I2SC_CR_TXEN_Msk | I2SC_CR_CKEN_Msk;
		} else {
			dev_data->cr_reg |= I2SC_CR_RXEN_Msk | I2SC_CR_TXEN_Msk;
			regs->I2SC_CR = I2SC_CR_RXEN_Msk | I2SC_CR_TXEN_Msk | I2SC_CR_CKEN_Msk;
		}
	}
	k_spin_unlock(&dev_data->lock, key);

	return rx_ret != 0 ? rx_ret : tx_ret;
}

static int i2s_mchp_i2sc_stream_drop(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&dev_data->lock);
	if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
		if (stream->state != I2S_STATE_NOT_READY) {
			i2s_mchp_i2sc_stop_rx(dev);
			i2s_mchp_i2sc_stream_clean_queue(stream);
			i2s_mchp_i2sc_rx_free_partial(stream);
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
		} else {
			ret = -EIO;
		}
	}
	if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
		if (stream->state != I2S_STATE_NOT_READY) {
			i2s_mchp_i2sc_stop_tx(dev);
			i2s_mchp_i2sc_stream_clean_queue(stream);
			i2s_mchp_i2sc_tx_ring_reset(stream);
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
		} else {
			ret = -EIO;
		}
	}
	k_spin_unlock(&dev_data->lock, key);

	return ret;
}

static int i2s_mchp_i2sc_stream_stop(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&dev_data->lock);
	if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
		if (stream->state == I2S_STATE_RUNNING) {
			stream->draining = false;
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_STOPPING);
		} else {
			ret = -EIO;
		}
	}
	if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
		if (stream->state == I2S_STATE_RUNNING) {
			stream->draining = false;
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_STOPPING);
			/* Send nothing after the current block */
			i2s_mchp_i2sc_tx_trim_to_current_block(stream);
		} else {
			ret = -EIO;
		}
	}
	k_spin_unlock(&dev_data->lock, key);

	return ret;
}

static int i2s_mchp_i2sc_stream_drain(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&dev_data->lock);
	if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
		if (stream->state == I2S_STATE_RUNNING) {
			stream->draining = (IS_ENABLED(CONFIG_I2S_MCHP_I2SC_G1_COMBINED_DRAIN) &&
					    (dir == I2S_DIR_BOTH) &&
					    i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX)->state ==
						    I2S_STATE_RUNNING);
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_STOPPING);
		} else {
			ret = -EIO;
		}
	}
	if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
		if (stream->state == I2S_STATE_RUNNING) {
			stream->draining = true;
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_STOPPING);
		} else {
			ret = -EIO;
		}
	}
	k_spin_unlock(&dev_data->lock, key);

	return ret;
}

static int i2s_mchp_i2sc_stream_prepare(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	struct i2s_mchp_i2sc_stream *stream;
	k_spinlock_key_t key;
	int ret = 0;

	key = k_spin_lock(&dev_data->lock);
	if (dir == I2S_DIR_RX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_RX);
		if (stream->state == I2S_STATE_ERROR) {
			i2s_mchp_i2sc_stream_clean_queue(stream);
			i2s_mchp_i2sc_rx_free_partial(stream);
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
		} else {
			ret = -EIO;
		}
	}
	if (dir == I2S_DIR_TX || dir == I2S_DIR_BOTH) {
		stream = i2s_mchp_i2sc_get_stream(dev_data, I2S_DIR_TX);
		if (stream->state == I2S_STATE_ERROR) {
			i2s_mchp_i2sc_stream_clean_queue(stream);
			i2s_mchp_i2sc_tx_ring_reset(stream);
			i2s_mchp_i2sc_stream_set_state(stream, I2S_STATE_READY);
		} else {
			ret = -EIO;
		}
	}
	k_spin_unlock(&dev_data->lock, key);

	return ret;
}

static int i2s_mchp_i2sc_trigger(const struct device *dev, enum i2s_dir dir,
				 enum i2s_trigger_cmd cmd)
{
	int ret = 0;

	switch (cmd) {
	case I2S_TRIGGER_START:
		ret = i2s_mchp_i2sc_stream_start(dev, dir);
		break;
	case I2S_TRIGGER_DROP:
		ret = i2s_mchp_i2sc_stream_drop(dev, dir);
		break;
	case I2S_TRIGGER_STOP:
		ret = i2s_mchp_i2sc_stream_stop(dev, dir);
		break;
	case I2S_TRIGGER_DRAIN:
		ret = i2s_mchp_i2sc_stream_drain(dev, dir);
		break;
	case I2S_TRIGGER_PREPARE:
		ret = i2s_mchp_i2sc_stream_prepare(dev, dir);
		break;
	default:
		ret = -EINVAL;
		break;
	};

	return ret;
}

static void i2s_mchp_i2sc_stream_init(struct i2s_mchp_i2sc_stream *stream, const struct device *dev,
				      enum dma_channel_direction dir, uint32_t channel,
				      uint32_t perid, uint8_t *ring,
				      struct i2s_mchp_i2sc_block *blocks, size_t blocks_nr,
				      dma_callback_t callback)
{
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;

	stream->blocks_nr = blocks_nr;
	stream->blocks = blocks;
	k_msgq_init(&stream->queue, (char *)stream->blocks, sizeof(struct i2s_mchp_i2sc_block),
		    stream->blocks_nr);

	stream->ring = ring;
	stream->dma_channel = channel;
	stream->dma_perid = perid;
	stream->dma_config.channel_direction = dir;
	stream->dma_config.source_burst_length = 1;
	stream->dma_config.dest_burst_length = 1;
	stream->dma_config.user_data = (void *)dev;
	stream->dma_config.dma_callback = callback;
	stream->dma_config.dma_slot = stream->dma_perid;
	/* Callback after each ring slot */
	stream->dma_config.complete_callback_en = true;
	stream->dma_dev = dev_config->dma_dev;
	stream->state = I2S_STATE_NOT_READY;
}

static int i2s_mchp_i2sc_initialize(const struct device *dev)
{
	struct i2s_mchp_i2sc_data *const dev_data = dev->data;
	const struct i2s_mchp_i2sc_config *const dev_config = dev->config;
	i2sc_registers_t *regs = dev_config->regs;
	int ret;

	if (!device_is_ready(dev_config->clock)) {
		return -ENODEV;
	}

	if (!device_is_ready(dev_config->dma_dev)) {
		return -ENODEV;
	}

	ret = clock_control_on(dev_config->clock, dev_config->clock_cfg);
	if (ret < 0) {
		return ret;
	}

	/* Connect pins to the peripheral */
	ret = pinctrl_apply_state(dev_config->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	i2s_mchp_i2sc_stream_init(
		&dev_data->rx_stream, dev, PERIPHERAL_TO_MEMORY, dev_config->dma_rx_channel,
		dev_config->dma_rx_perid, dev_config->rx_ring, dev_data->rx_blocks,
		CONFIG_I2S_MCHP_I2SC_G1_RX_BLOCK_COUNT, i2s_mchp_i2sc_dma_rx_complete);

	i2s_mchp_i2sc_stream_init(&dev_data->tx_stream, dev, MEMORY_TO_PERIPHERAL,
				  dev_config->dma_tx_channel, dev_config->dma_tx_perid,
				  dev_config->tx_ring, dev_data->tx_blocks,
				  ARRAY_SIZE(dev_data->tx_blocks), i2s_mchp_i2sc_dma_tx_complete);

	/* Disable all interrupts */
	regs->I2SC_IDR = I2SC_IDR_Msk;
	regs->I2SC_CR = I2SC_CR_CKDIS_Msk;

	dev_config->irq_config(dev);

	return 0;
}

static DEVICE_API(i2s, i2s_mchp_i2sc_driver_api) = {
	.configure = i2s_mchp_i2sc_configure,
	.config_get = i2s_mchp_i2sc_config_get,
	.read = i2s_mchp_i2sc_read,
	.write = i2s_mchp_i2sc_write,
	.trigger = i2s_mchp_i2sc_trigger,
};

#define I2S_DMA_INIT(n)                                                                            \
	.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(n, tx)),                                \
	.dma_tx_channel = DT_INST_DMAS_CELL_BY_NAME(n, tx, channel),                               \
	.dma_tx_perid = DT_INST_DMAS_CELL_BY_NAME(n, tx, perid),                                   \
	.dma_rx_channel = DT_INST_DMAS_CELL_BY_NAME(n, rx, channel),                               \
	.dma_rx_perid = DT_INST_DMAS_CELL_BY_NAME(n, rx, perid),

#define DRIVER_INSTANCE_DEFINITION(n)                                                              \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	static uint8_t mck_i2sc_##n##_rx_ring[I2S_RING_N * I2S_SLOT_BYTES_MAX]                     \
		__aligned(4) __nocache;                                                            \
	static uint8_t mck_i2sc_##n##_tx_ring[I2S_RING_N * I2S_SLOT_BYTES_MAX]                     \
		__aligned(4) __nocache;                                                            \
	static void mck_i2sc_##n##_irq_config(const struct device *dev)                            \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), i2s_mchp_i2sc_isr,          \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static const struct i2s_mchp_i2sc_config mck_i2sc_##n##_config = {                         \
		.regs = (i2sc_registers_t *)DT_INST_REG_ADDR(n),                                   \
		.irq_config = mck_i2sc_##n##_irq_config,                                           \
		.clock = DEVICE_DT_GET(DT_INST_PHANDLE(n, clocks)),                                \
		.clock_cfg = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, subsystem),            \
		.irq_id = DT_INST_IRQN(n),                                                         \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.loopback = DT_INST_PROP(n, loopback),                                             \
		.mclk_ratio = DT_INST_PROP_OR(n, mclk_ratio, 0),                                   \
		.rx_ring = mck_i2sc_##n##_rx_ring,                                                 \
		.tx_ring = mck_i2sc_##n##_tx_ring,                                                 \
		I2S_DMA_INIT(n)};                                                                  \
                                                                                                   \
	static struct i2s_mchp_i2sc_data mck_i2sc_##n##_data = {0};                                \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, i2s_mchp_i2sc_initialize, NULL, &mck_i2sc_##n##_data,             \
			      &mck_i2sc_##n##_config, POST_KERNEL, CONFIG_I2S_INIT_PRIORITY,       \
			      &i2s_mchp_i2sc_driver_api);

DT_INST_FOREACH_STATUS_OKAY(DRIVER_INSTANCE_DEFINITION)
