/*
 * SPDX-FileCopyrightText: Copyright (c) 2018 Aurelien Jarno
 * SPDX-FileCopyrightText: Copyright (c) 2023 Gerson Fernando Budke
 * SPDX-FileCopyrightText: Copyright (c) 2026 Microchip Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/** @file
 * @brief Microchip True Random Number Generator (TRNG) entropy driver.
 *
 */

#define DT_DRV_COMPAT microchip_trng_g3_entropy

#include <zephyr/drivers/clock_control.h>
#include <zephyr/device.h>
#include <zephyr/drivers/entropy.h>
#include <zephyr/init.h>
#include <soc.h>
#include <string.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(entropy_mchp_trng_g3, CONFIG_ENTROPY_LOG_LEVEL);

#define TRNG_TIMEOUT_US 1000u

enum entropy_mchp_trng_wait_type {
	ENTROPY_MCHP_TRNG_WAIT_TYPE_NONE = 0,
	ENTROPY_MCHP_TRNG_WAIT_TYPE_POLL,
};

struct entropy_mchp_trng_config {
	/* Register block */
	trng_registers_t *regs;

	/* Clock driver */
	const struct device *clock;

	/* Main clock subsystem. */
	clock_control_subsys_t clock_subsys;
};

static int entropy_mchp_trng_get_entropy_internal(const struct device *dev, uint8_t *buffer,
						  uint16_t length,
						  enum entropy_mchp_trng_wait_type wait_type)
{
	const struct entropy_mchp_trng_config *dev_config = dev->config;
	trng_registers_t *const regs = dev_config->regs;
	uint32_t value = 0u;
	size_t to_copy = 0u;
	int copied = 0u;

	while (copied < length) {
		switch (wait_type) {
		case ENTROPY_MCHP_TRNG_WAIT_TYPE_NONE:
			if ((regs->TRNG_ISR & TRNG_ISR_DATRDY_Msk) == 0) {
				return copied;
			}
			break;
		case ENTROPY_MCHP_TRNG_WAIT_TYPE_POLL:
			if (!WAIT_FOR(((regs->TRNG_ISR & TRNG_ISR_DATRDY_Msk) != 0),
				      TRNG_TIMEOUT_US, (void)NULL)) {
				return -ETIMEDOUT;
			}
			break;
		}

		value = regs->TRNG_ODATA;
		to_copy = MIN(length - copied, sizeof(value));

		memcpy(&buffer[copied], &value, to_copy);
		copied += to_copy;
	}

	return copied;
}

static int entropy_mchp_trng_get_entropy(const struct device *dev, uint8_t *buffer, uint16_t length)
{
	int ret = entropy_mchp_trng_get_entropy_internal(dev, buffer, length,
							 ENTROPY_MCHP_TRNG_WAIT_TYPE_POLL);

	if (ret < 0) {
		return ret;
	} else if (ret != length) {
		return -EIO;
	} else {
		return 0;
	}
}

static int entropy_mchp_trng_get_entropy_isr(const struct device *dev, uint8_t *buffer,
					     uint16_t length, uint32_t flags)
{
	if ((flags & ENTROPY_BUSYWAIT) != 0u) {
		return entropy_mchp_trng_get_entropy_internal(dev, buffer, length,
							      ENTROPY_MCHP_TRNG_WAIT_TYPE_POLL);
	} else {
		return entropy_mchp_trng_get_entropy_internal(dev, buffer, length,
							      ENTROPY_MCHP_TRNG_WAIT_TYPE_NONE);
	}
}

static int entropy_mchp_trng_init(const struct device *dev)
{
	const struct entropy_mchp_trng_config *dev_config = dev->config;
	trng_registers_t *const regs = dev_config->regs;
	int ret = 0;

	/* Enable peripheral clock */
	ret = clock_control_on(dev_config->clock, dev_config->clock_subsys);
	if (ret != 0) {
		LOG_ERR("Unable to activate peripheral clock");
		return ret;
	}

	/* Enable the TRNG */
	regs->TRNG_CR = TRNG_CR_KEY_PASSWD | TRNG_CR_ENABLE_Msk;

	return 0;
}

static DEVICE_API(entropy, entropy_mchp_trng_driver_api) = {
	.get_entropy = entropy_mchp_trng_get_entropy,
	.get_entropy_isr = entropy_mchp_trng_get_entropy_isr,
};

#define DRIVER_INSTANCE_DEFINITION(n)                                                              \
	static const struct entropy_mchp_trng_config mchp_trng_##n##_config = {                    \
		.regs = (trng_registers_t *)DT_INST_REG_ADDR(n),                                   \
		.clock = DEVICE_DT_GET(DT_INST_PHANDLE(n, clocks)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, subsystem),         \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, entropy_mchp_trng_init, NULL, NULL, &mchp_trng_##n##_config,      \
			      PRE_KERNEL_1, CONFIG_ENTROPY_INIT_PRIORITY,                          \
			      &entropy_mchp_trng_driver_api)

DT_INST_FOREACH_STATUS_OKAY(DRIVER_INSTANCE_DEFINITION)
