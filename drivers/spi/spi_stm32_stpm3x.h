/*
 * Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief STM32 SPI fast path for STPM3x devices
 */

#ifndef ZEPHYR_DRIVERS_SPI_SPI_STM32_STPM3X_H_
#define ZEPHYR_DRIVERS_SPI_SPI_STM32_STPM3X_H_

#include <zephyr/drivers/spi.h>

#ifdef __cplusplus
extern "C" {
#endif

#if (defined(CONFIG_SPI_STM32) && !defined(CONFIG_SPI_RTIO)) || defined(__DOXYGEN__)

/**
 * @brief SPI transceive function for STPM3x devices.
 *
 * Available with an enabled st,stpm3x-spi node.
 *
 * @note This function does not handle the CS line, it is expected to be handled by the caller.
 * @note The bus is assumed to be dedicated to the STPM3x: no SPI context lock is taken.
 *
 * @param[in] spec SPI specification from devicetree
 * @param[in] tx   Data to be sent (4 bytes)
 * @param[out] rx  Buffer for the received data (4 bytes)
 *
 * @retval 0 Transfer started
 */
int spi_stpm3x_transceive_dt(struct spi_dt_spec const* spec,
                             uint8_t const tx[],
                             uint8_t rx[]);

/**
 * @brief Check if the SPI bus is active (intended for use with STPM3x devices).
 *
 * @param[in] spec SPI specification from devicetree, on an STM32 SPI bus
 *
 * @return true if the SPI bus is active, false otherwise
 */
bool spi_stpm3x_is_active(struct spi_dt_spec const* spec);

/**
 * @brief Initialize the SPI driver for use with STPM3x devices.
 *
 * Available with an enabled st,stpm3x-spi node.
 *
 * @param[in] spec SPI specification from devicetree
 * @param[in] cb Callback function to be called when the transaction is completed
 * @param[in] userdata Userdata passed to the callback
 *
 * @retval 0 Success
 * @retval -errno Negative errno code from the SPI configuration
 */
int spi_stpm3x_init(struct spi_dt_spec const* spec,
                    spi_callback_t cb,
                    void* userdata);

#endif /* CONFIG_SPI_STM32 && !CONFIG_SPI_RTIO */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_SPI_SPI_STM32_STPM3X_H_ */
