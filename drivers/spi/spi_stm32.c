/*
 * Copyright (c) 2016 BayLibre, SAS
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT st_stm32_spi

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(spi_stm32, CONFIG_SPI_LOG_LEVEL);

#include <zephyr/cache.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_stm32.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/spi/spi_stm32_stpm3x.h>
#include "spi_rtio.h"
#include <zephyr/dt-bindings/memory-attr/memory-attr-arm.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/linker-defs.h>
#include <zephyr/mem_mgmt/mem_attr.h>
#include <zephyr/pm/policy.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/rtio/rtio.h>
#include <zephyr/sys/util.h>
#include <zephyr/toolchain.h>

#include <soc.h>
#include <stm32_bitops.h>
#include <stm32_cache.h>
#include <stm32_ll_spi.h>

#include <errno.h>

#include "spi_stm32.h"

#ifdef CONFIG_STM32_HAL2
#define STM32_SPI_BAUD_RATE_PRESCALER_256   LL_SPI_BAUD_RATE_PRESCALER_256
#define STM32_SPI_BAUD_RATE_PRESCALER_128   LL_SPI_BAUD_RATE_PRESCALER_128
#define STM32_SPI_BAUD_RATE_PRESCALER_64    LL_SPI_BAUD_RATE_PRESCALER_64
#define STM32_SPI_BAUD_RATE_PRESCALER_32    LL_SPI_BAUD_RATE_PRESCALER_32
#define STM32_SPI_BAUD_RATE_PRESCALER_16    LL_SPI_BAUD_RATE_PRESCALER_16
#define STM32_SPI_BAUD_RATE_PRESCALER_8     LL_SPI_BAUD_RATE_PRESCALER_8
#define STM32_SPI_BAUD_RATE_PRESCALER_4     LL_SPI_BAUD_RATE_PRESCALER_4
#define STM32_SPI_BAUD_RATE_PRESCALER_2     LL_SPI_BAUD_RATE_PRESCALER_2
#define STM32_SPI_BAUD_RATE_PRESCALER_BYPASS LL_SPI_BAUD_RATE_PRESCALER_BYPASS
#define STM32_SPI_CLOCK_POLARITY_HIGH       LL_SPI_CLOCK_POLARITY_HIGH
#define STM32_SPI_CLOCK_POLARITY_LOW        LL_SPI_CLOCK_POLARITY_LOW
#define STM32_SPI_CLOCK_PHASE_1_EDGE        LL_SPI_CLOCK_PHASE_1_EDGE
#define STM32_SPI_CLOCK_PHASE_2_EDGE        LL_SPI_CLOCK_PHASE_2_EDGE
#define STM32_SPI_HALF_DUPLEX_RX            (LL_SPI_HALF_DUPLEX | LL_SPI_HALF_DUPLEX_RX)
#define STM32_SPI_HALF_DUPLEX_TX            (LL_SPI_HALF_DUPLEX | LL_SPI_HALF_DUPLEX_TX)
#define STM32_SPI_DATA_WIDTH_4_BIT          LL_SPI_DATA_WIDTH_4_BIT
#define STM32_SPI_DATA_WIDTH_5_BIT          LL_SPI_DATA_WIDTH_5_BIT
#define STM32_SPI_DATA_WIDTH_6_BIT          LL_SPI_DATA_WIDTH_6_BIT
#define STM32_SPI_DATA_WIDTH_7_BIT          LL_SPI_DATA_WIDTH_7_BIT
#define STM32_SPI_DATA_WIDTH_8_BIT          LL_SPI_DATA_WIDTH_8_BIT
#define STM32_SPI_DATA_WIDTH_9_BIT          LL_SPI_DATA_WIDTH_9_BIT
#define STM32_SPI_DATA_WIDTH_10_BIT         LL_SPI_DATA_WIDTH_10_BIT
#define STM32_SPI_DATA_WIDTH_11_BIT         LL_SPI_DATA_WIDTH_11_BIT
#define STM32_SPI_DATA_WIDTH_12_BIT         LL_SPI_DATA_WIDTH_12_BIT
#define STM32_SPI_DATA_WIDTH_13_BIT         LL_SPI_DATA_WIDTH_13_BIT
#define STM32_SPI_DATA_WIDTH_14_BIT         LL_SPI_DATA_WIDTH_14_BIT
#define STM32_SPI_DATA_WIDTH_15_BIT         LL_SPI_DATA_WIDTH_15_BIT
#define STM32_SPI_DATA_WIDTH_16_BIT         LL_SPI_DATA_WIDTH_16_BIT
#define STM32_SPI_DATA_WIDTH_17_BIT         LL_SPI_DATA_WIDTH_17_BIT
#define STM32_SPI_DATA_WIDTH_18_BIT         LL_SPI_DATA_WIDTH_18_BIT
#define STM32_SPI_DATA_WIDTH_19_BIT         LL_SPI_DATA_WIDTH_19_BIT
#define STM32_SPI_DATA_WIDTH_20_BIT         LL_SPI_DATA_WIDTH_20_BIT
#define STM32_SPI_DATA_WIDTH_21_BIT         LL_SPI_DATA_WIDTH_21_BIT
#define STM32_SPI_DATA_WIDTH_22_BIT         LL_SPI_DATA_WIDTH_22_BIT
#define STM32_SPI_DATA_WIDTH_23_BIT         LL_SPI_DATA_WIDTH_23_BIT
#define STM32_SPI_DATA_WIDTH_24_BIT         LL_SPI_DATA_WIDTH_24_BIT
#define STM32_SPI_DATA_WIDTH_25_BIT         LL_SPI_DATA_WIDTH_25_BIT
#define STM32_SPI_DATA_WIDTH_26_BIT         LL_SPI_DATA_WIDTH_26_BIT
#define STM32_SPI_DATA_WIDTH_27_BIT         LL_SPI_DATA_WIDTH_27_BIT
#define STM32_SPI_DATA_WIDTH_28_BIT         LL_SPI_DATA_WIDTH_28_BIT
#define STM32_SPI_DATA_WIDTH_29_BIT         LL_SPI_DATA_WIDTH_29_BIT
#define STM32_SPI_DATA_WIDTH_30_BIT         LL_SPI_DATA_WIDTH_30_BIT
#define STM32_SPI_DATA_WIDTH_31_BIT         LL_SPI_DATA_WIDTH_31_BIT
#define STM32_SPI_DATA_WIDTH_32_BIT         LL_SPI_DATA_WIDTH_32_BIT
#define STM32_SPI_FIFO_THRESHOLD_1_DATA     LL_SPI_FIFO_THRESHOLD_1_DATA
#define STM32_SPI_FIFO_THRESHOLD_2_DATA     LL_SPI_FIFO_THRESHOLD_2_DATA
#define STM32_SPI_FIFO_THRESHOLD_3_DATA     LL_SPI_FIFO_THRESHOLD_3_DATA
#define STM32_SPI_FIFO_THRESHOLD_4_DATA     LL_SPI_FIFO_THRESHOLD_4_DATA
#define STM32_SPI_FIFO_THRESHOLD_5_DATA     LL_SPI_FIFO_THRESHOLD_5_DATA
#define STM32_SPI_FIFO_THRESHOLD_6_DATA     LL_SPI_FIFO_THRESHOLD_6_DATA
#define STM32_SPI_FIFO_THRESHOLD_7_DATA     LL_SPI_FIFO_THRESHOLD_7_DATA
#define STM32_SPI_FIFO_THRESHOLD_8_DATA     LL_SPI_FIFO_THRESHOLD_8_DATA
#define STM32_SPI_FIFO_THRESHOLD_9_DATA     LL_SPI_FIFO_THRESHOLD_9_DATA
#define STM32_SPI_FIFO_THRESHOLD_10_DATA    LL_SPI_FIFO_THRESHOLD_10_DATA
#define STM32_SPI_FIFO_THRESHOLD_11_DATA    LL_SPI_FIFO_THRESHOLD_11_DATA
#define STM32_SPI_FIFO_THRESHOLD_12_DATA    LL_SPI_FIFO_THRESHOLD_12_DATA
#define STM32_SPI_FIFO_THRESHOLD_13_DATA    LL_SPI_FIFO_THRESHOLD_13_DATA
#define STM32_SPI_FIFO_THRESHOLD_14_DATA    LL_SPI_FIFO_THRESHOLD_14_DATA
#define STM32_SPI_FIFO_THRESHOLD_15_DATA    LL_SPI_FIFO_THRESHOLD_15_DATA
#define STM32_SPI_FIFO_THRESHOLD_16_DATA    LL_SPI_FIFO_THRESHOLD_16_DATA
#define STM32_SPI_FLAG_UDR                  LL_SPI_FLAG_UDR
#define STM32_SPI_FLAG_CRCE                 LL_SPI_FLAG_CRCE
#define STM32_SPI_FLAG_MODF                 LL_SPI_FLAG_MODF
#define STM32_SPI_FLAG_OVR                  LL_SPI_FLAG_OVR
#define STM32_SPI_FLAG_TIFRE                LL_SPI_FLAG_TIFRE
#else /* CONFIG_STM32_HAL2 */
#define STM32_SPI_BAUD_RATE_PRESCALER_256   LL_SPI_BAUDRATEPRESCALER_DIV256
#define STM32_SPI_BAUD_RATE_PRESCALER_128   LL_SPI_BAUDRATEPRESCALER_DIV128
#define STM32_SPI_BAUD_RATE_PRESCALER_64    LL_SPI_BAUDRATEPRESCALER_DIV64
#define STM32_SPI_BAUD_RATE_PRESCALER_32    LL_SPI_BAUDRATEPRESCALER_DIV32
#define STM32_SPI_BAUD_RATE_PRESCALER_16    LL_SPI_BAUDRATEPRESCALER_DIV16
#define STM32_SPI_BAUD_RATE_PRESCALER_8     LL_SPI_BAUDRATEPRESCALER_DIV8
#define STM32_SPI_BAUD_RATE_PRESCALER_4     LL_SPI_BAUDRATEPRESCALER_DIV4
#define STM32_SPI_BAUD_RATE_PRESCALER_2     LL_SPI_BAUDRATEPRESCALER_DIV2
#ifdef LL_SPI_BAUDRATEPRESCALER_BYPASS
#define STM32_SPI_BAUD_RATE_PRESCALER_BYPASS LL_SPI_BAUDRATEPRESCALER_BYPASS
#endif
#define STM32_SPI_DATA_WIDTH_16_BIT         LL_SPI_DATAWIDTH_16BIT
#define STM32_SPI_DATA_WIDTH_8_BIT          LL_SPI_DATAWIDTH_8BIT
#define STM32_SPI_CLOCK_POLARITY_LOW        LL_SPI_POLARITY_LOW
#define STM32_SPI_CLOCK_POLARITY_HIGH       LL_SPI_POLARITY_HIGH
#define STM32_SPI_CLOCK_PHASE_1_EDGE        LL_SPI_PHASE_1EDGE
#define STM32_SPI_CLOCK_PHASE_2_EDGE        LL_SPI_PHASE_2EDGE
#define STM32_SPI_HALF_DUPLEX_RX            LL_SPI_HALF_DUPLEX_RX
#define STM32_SPI_HALF_DUPLEX_TX            LL_SPI_HALF_DUPLEX_TX
#define STM32_SPI_DATA_WIDTH_8_BIT          LL_SPI_DATAWIDTH_8BIT
#define STM32_SPI_DATA_WIDTH_16_BIT         LL_SPI_DATAWIDTH_16BIT
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32_spi_fifo)
#define STM32_SPI_DATA_WIDTH_4_BIT          LL_SPI_DATAWIDTH_4BIT
#define STM32_SPI_DATA_WIDTH_5_BIT          LL_SPI_DATAWIDTH_5BIT
#define STM32_SPI_DATA_WIDTH_6_BIT          LL_SPI_DATAWIDTH_6BIT
#define STM32_SPI_DATA_WIDTH_7_BIT          LL_SPI_DATAWIDTH_7BIT
#define STM32_SPI_DATA_WIDTH_9_BIT          LL_SPI_DATAWIDTH_9BIT
#define STM32_SPI_DATA_WIDTH_10_BIT         LL_SPI_DATAWIDTH_10BIT
#define STM32_SPI_DATA_WIDTH_11_BIT         LL_SPI_DATAWIDTH_11BIT
#define STM32_SPI_DATA_WIDTH_12_BIT         LL_SPI_DATAWIDTH_12BIT
#define STM32_SPI_DATA_WIDTH_13_BIT         LL_SPI_DATAWIDTH_13BIT
#define STM32_SPI_DATA_WIDTH_14_BIT         LL_SPI_DATAWIDTH_14BIT
#define STM32_SPI_DATA_WIDTH_15_BIT         LL_SPI_DATAWIDTH_15BIT
#endif /* st_stm32_spi_fifo */
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
#define STM32_SPI_DATA_WIDTH_17_BIT         LL_SPI_DATAWIDTH_17BIT
#define STM32_SPI_DATA_WIDTH_18_BIT         LL_SPI_DATAWIDTH_18BIT
#define STM32_SPI_DATA_WIDTH_19_BIT         LL_SPI_DATAWIDTH_19BIT
#define STM32_SPI_DATA_WIDTH_20_BIT         LL_SPI_DATAWIDTH_20BIT
#define STM32_SPI_DATA_WIDTH_21_BIT         LL_SPI_DATAWIDTH_21BIT
#define STM32_SPI_DATA_WIDTH_22_BIT         LL_SPI_DATAWIDTH_22BIT
#define STM32_SPI_DATA_WIDTH_23_BIT         LL_SPI_DATAWIDTH_23BIT
#define STM32_SPI_DATA_WIDTH_24_BIT         LL_SPI_DATAWIDTH_24BIT
#define STM32_SPI_DATA_WIDTH_25_BIT         LL_SPI_DATAWIDTH_25BIT
#define STM32_SPI_DATA_WIDTH_26_BIT         LL_SPI_DATAWIDTH_26BIT
#define STM32_SPI_DATA_WIDTH_27_BIT         LL_SPI_DATAWIDTH_27BIT
#define STM32_SPI_DATA_WIDTH_28_BIT         LL_SPI_DATAWIDTH_28BIT
#define STM32_SPI_DATA_WIDTH_29_BIT         LL_SPI_DATAWIDTH_29BIT
#define STM32_SPI_DATA_WIDTH_30_BIT         LL_SPI_DATAWIDTH_30BIT
#define STM32_SPI_DATA_WIDTH_31_BIT         LL_SPI_DATAWIDTH_31BIT
#define STM32_SPI_DATA_WIDTH_32_BIT         LL_SPI_DATAWIDTH_32BIT
#define STM32_SPI_FIFO_THRESHOLD_1_DATA     LL_SPI_FIFO_TH_01DATA
#define STM32_SPI_FIFO_THRESHOLD_2_DATA     LL_SPI_FIFO_TH_02DATA
#define STM32_SPI_FIFO_THRESHOLD_3_DATA     LL_SPI_FIFO_TH_03DATA
#define STM32_SPI_FIFO_THRESHOLD_4_DATA     LL_SPI_FIFO_TH_04DATA
#define STM32_SPI_FIFO_THRESHOLD_5_DATA     LL_SPI_FIFO_TH_05DATA
#define STM32_SPI_FIFO_THRESHOLD_6_DATA     LL_SPI_FIFO_TH_06DATA
#define STM32_SPI_FIFO_THRESHOLD_7_DATA     LL_SPI_FIFO_TH_07DATA
#define STM32_SPI_FIFO_THRESHOLD_8_DATA     LL_SPI_FIFO_TH_08DATA
#define STM32_SPI_FIFO_THRESHOLD_9_DATA     LL_SPI_FIFO_TH_09DATA
#define STM32_SPI_FIFO_THRESHOLD_10_DATA    LL_SPI_FIFO_TH_10DATA
#define STM32_SPI_FIFO_THRESHOLD_11_DATA    LL_SPI_FIFO_TH_11DATA
#define STM32_SPI_FIFO_THRESHOLD_12_DATA    LL_SPI_FIFO_TH_12DATA
#define STM32_SPI_FIFO_THRESHOLD_13_DATA    LL_SPI_FIFO_TH_13DATA
#define STM32_SPI_FIFO_THRESHOLD_14_DATA    LL_SPI_FIFO_TH_14DATA
#define STM32_SPI_FIFO_THRESHOLD_15_DATA    LL_SPI_FIFO_TH_15DATA
#define STM32_SPI_FIFO_THRESHOLD_16_DATA    LL_SPI_FIFO_TH_16DATA
#define STM32_SPI_FLAG_UDR                  LL_SPI_SR_UDR
#define STM32_SPI_FLAG_CRCE                 LL_SPI_SR_CRCE
#define STM32_SPI_FLAG_MODF                 LL_SPI_SR_MODF
#define STM32_SPI_FLAG_OVR                  LL_SPI_SR_OVR
#define STM32_SPI_FLAG_TIFRE                LL_SPI_SR_TIFRE
#endif /* st_stm32h7_spi */
#endif /* CONFIG_STM32_HAL2 */

#define STM32_SPI_FULL_DUPLEX               LL_SPI_FULL_DUPLEX
#define STM32_SPI_SIMPLEX_RX                LL_SPI_SIMPLEX_RX
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
#define STM32_SPI_SIMPLEX_TX                LL_SPI_SIMPLEX_TX
#endif

#if defined(CONFIG_DCACHE) && !defined(CONFIG_NOCACHE_MEMORY)
/* currently, manual cache coherency management is only done on dummy_rx_tx_buffer */
#define SPI_STM32_MANUAL_CACHE_COHERENCY_REQUIRED   1
#else
#define SPI_STM32_MANUAL_CACHE_COHERENCY_REQUIRED   0
#endif /* defined(CONFIG_DCACHE) && !defined(CONFIG_NOCACHE_MEMORY) */

#define WAIT_1US        1U

/*
 * Check for SPI_SR_FRE to determine support for TI mode frame format
 * error flag, because STM32F1 SoCs do not support it and STM32CUBE
 * for F1 family defines an unused LL_SPI_SR_FRE.
 */
#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
#define SPI_STM32_ERR_MSK (STM32_SPI_FLAG_UDR | STM32_SPI_FLAG_CRCE | STM32_SPI_FLAG_MODF | \
                           STM32_SPI_FLAG_OVR | STM32_SPI_FLAG_TIFRE)
#else /* st_stm32h7_spi */
#if defined(LL_SPI_SR_UDR)
#define SPI_STM32_ERR_MSK (LL_SPI_SR_UDR | LL_SPI_SR_CRCERR | LL_SPI_SR_MODF | \
                           LL_SPI_SR_OVR | LL_SPI_SR_FRE)
#elif defined(SPI_SR_FRE)
#define SPI_STM32_ERR_MSK (LL_SPI_SR_CRCERR | LL_SPI_SR_MODF | \
                           LL_SPI_SR_OVR | LL_SPI_SR_FRE)
#else
#define SPI_STM32_ERR_MSK (LL_SPI_SR_CRCERR | LL_SPI_SR_MODF | LL_SPI_SR_OVR)
#endif
#endif /* st_stm32h7_spi */

#define ANY_SPI_DATA_WIDTH_IS(value)                            \
    (DT_INST_FOREACH_STATUS_OKAY_VARGS(IS_EQ_STRING_PROP,       \
                                       st_spi_data_width,       \
                                       value, STM32_SPI_DATA_WIDTH_) 0)

#define IS_EQ_STRING_PROP(inst, prop, compare_value, prefix)    \
    IS_EQ(CONCAT(prefix, DT_INST_STRING_UPPER_TOKEN(inst, prop)), compare_value) ||

/* Data width supported */
#define STM32_SPI_DATA_WIDTH_FULL_4_TO_32_BIT   1
#define STM32_SPI_DATA_WIDTH_FULL_4_TO_16_BIT   2
#define STM32_SPI_DATA_WIDTH_LIMITED_8_16_BIT   3

#if ANY_SPI_DATA_WIDTH_IS(STM32_SPI_DATA_WIDTH_FULL_4_TO_32_BIT) || \
    ANY_SPI_DATA_WIDTH_IS(STM32_SPI_DATA_WIDTH_FULL_4_TO_16_BIT)

#define STM32_SPI_DATA_WIDTH_MIN    4

#if ANY_SPI_DATA_WIDTH_IS(STM32_SPI_DATA_WIDTH_FULL_4_TO_32_BIT)
#define STM32_SPI_DATA_WIDTH_MAX    32
#else
#define STM32_SPI_DATA_WIDTH_MAX    16
#endif

/* These macros are used to create a table containing all supported data widths,
 * LL_SPI_DATAWIDTH_x_BIT, with x ranging from 4 to 16 or 32 depending on series.
 */
#define STM32_SPI_DATA_WIDTH(i, _) \
    CONCAT(STM32_SPI_DATA_WIDTH_, UTIL_INC(UTIL_INC(UTIL_INC(UTIL_INC(i)))), _BIT)

static const uint32_t table_datawidth[] = {
    LISTIFY(UTIL_DEC(UTIL_DEC(UTIL_DEC(STM32_SPI_DATA_WIDTH_MAX))), STM32_SPI_DATA_WIDTH, (,))
};

#else /* ANY FULL_32 || FULL_16 */

static const uint32_t table_datawidth[] = {
    STM32_SPI_DATA_WIDTH_8_BIT,
    STM32_SPI_DATA_WIDTH_16_BIT,
};

#endif /* ANY FULL_32 || FULL_16 */

/* #CUSTOM@NDRS */
#define DT_HAS_ANY_STPM3X_SPI_ISR \
    DT_ANY_INST_HAS_PROP_STATUS_OKAY(stpm3x_isr)

#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
#define STM32_SPI_FIFO_THRESHOLD_MAX    16
#define STM32_SPI_FIFO_THRESHOLD(i, _)  CONCAT(STM32_SPI_FIFO_THRESHOLD_, UTIL_INC(i), _DATA)
static const uint32_t table_fifo_threshold[] = {
    LISTIFY(STM32_SPI_FIFO_THRESHOLD_MAX, STM32_SPI_FIFO_THRESHOLD, (,))
};
#endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */

static bool spi_stm32_is_data_width_supported(struct device const* dev, uint32_t width) {
    const struct spi_stm32_config* cfg = dev->config;

    switch (cfg->datawidth) {
        case STM32_SPI_DATA_WIDTH_FULL_4_TO_32_BIT :
            return IN_RANGE(width, 4, 32);

        case STM32_SPI_DATA_WIDTH_FULL_4_TO_16_BIT :
            return IN_RANGE(width, 4, 16);

        case STM32_SPI_DATA_WIDTH_LIMITED_8_16_BIT :
            return ((width == 8) || (width == 16));

        default :
            LOG_ERR("No data width defined for this instance");
            return (false);
    }
}

#if (__GTEST == 1) /* #CUSTOM@NDRS */
extern void bsp_hal_spi_tx_rx_cplt_callback(SPI_TypeDef* spi);
extern void bsp_hal_spi_err_callback(SPI_TypeDef* spi, uint32_t sr);
#else
__weak void bsp_hal_spi_tx_rx_cplt_callback(SPI_TypeDef* spi) {
    /* pass */
}

__weak void bsp_hal_spi_err_callback(SPI_TypeDef* spi, uint32_t ercd) {
    /* pass */
}
#endif

static void spi_stm32_pm_policy_state_lock_get(struct device const* dev) {
    if (IS_ENABLED(CONFIG_PM)) {
        struct spi_stm32_data* data = dev->data;

        if (!data->pm_policy_state_on) {
            data->pm_policy_state_on = true;
            pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
            if (IS_ENABLED(CONFIG_PM_S2RAM)) {
                pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
            }
            pm_device_runtime_get(dev);
        }
    }
}

static void spi_stm32_pm_policy_state_lock_put(struct device const* dev) {
    if (IS_ENABLED(CONFIG_PM)) {
        struct spi_stm32_data* data = dev->data;

        if (data->pm_policy_state_on) {
            data->pm_policy_state_on = false;
            if (k_is_in_isr()) {
                /* Not ISR safe: let the PM work queue suspend the device */
                (void)pm_device_runtime_put_async(dev, K_NO_WAIT);
            }
            else {
                pm_device_runtime_put(dev);
            }
            pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
            if (IS_ENABLED(CONFIG_PM_S2RAM)) {
                pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_RAM, PM_ALL_SUBSTATES);
            }
        }
    }
}

static uint8_t bits2bytes(spi_operation_t operation) {
    uint32_t bits = SPI_WORD_SIZE_GET(operation);

    if (bits <= 8U) {
        return (1U);
    }
    else if (bits <= 16U) {
        return (2U);
    }
    else {
        return (4U);
    }
}

#ifdef CONFIG_SPI_STM32_DMA
/* dummy buffer is used for transferring NOP when tx buf is null
 * and used as a dummy sink for when rx buf is null.
 */
/*
 * If Nocache Memory is supported, buffer will be placed in nocache region by
 * the linker to avoid potential DMA cache-coherency problems.
 * If Nocache Memory is not supported, cache coherency might need to be kept
 * manually. See SPI_STM32_MANUAL_CACHE_COHERENCY_REQUIRED.
 */
static __aligned(32) uint32_t dummy_rx_tx_buffer __nocache;

/* Per-instance TX filler: the ORC may differ between instances, so it cannot share a buffer. */
struct spi_stm32_tx_fill {
    uint32_t word;
} __aligned(32);

/* #CUSTOM@NDRS */
#define DEVICE_STM32_GET_SPI(dev)   (((const struct spi_stm32_config*)(dev)->config)->spi)

static int spi_stm32_dma_tx_load(struct device const* dev, uint8_t const* buf, size_t len) {
    SPI_TypeDef* spi = DEVICE_STM32_GET_SPI(dev);
    struct spi_stm32_data* data = dev->data;
    struct dma_block_config* blk_cfg;

    /* remember active TX DMA channel (used in callback) */
    struct stream* stream = &data->dma_tx;

    blk_cfg = &stream->dma_blk_cfg;

    /* prepare the block for this TX DMA channel */
    memset(blk_cfg, 0, sizeof(struct dma_block_config));
    blk_cfg->block_size = len;

    /* tx direction has memory as source and periph as dest. */
    if ((buf == NULL) || (len == 0)) {
        /* if tx buff is null, then shift out the overrun character. */
        *data->tx_fill = data->orc;
        if (SPI_STM32_MANUAL_CACHE_COHERENCY_REQUIRED) {
            sys_cache_data_flush_range((void*)data->tx_fill, sizeof(uint32_t));
        }
        blk_cfg->source_address  = (uint32_t)data->tx_fill;
        blk_cfg->source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
    }
    else {
        #ifdef CONFIG_SPI_STM32_DMA_CACHED_MEMORY
        if (stm32_buf_is_cached((uintptr_t)buf, len)) {
            sys_cache_data_flush_range((void*)buf, len);
        }
        #endif /* CONFIG_SPI_STM32_DMA_CACHED_MEMORY */

        blk_cfg->source_address = (uint32_t)buf;
        if (data->dma_tx.src_addr_increment) {
            blk_cfg->source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
        }
        else {
            blk_cfg->source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
        }
    }

    blk_cfg->dest_address = ll_dma_get_reg_addr(spi, SPI_STM32_DMA_TX);
    /* fifo mode NOT USED there */
    if (data->dma_tx.dst_addr_increment) {
        blk_cfg->dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
    }
    else {
        blk_cfg->dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
    }

    /* give the fifo mode from the DT */
    blk_cfg->fifo_mode_control = (uint16_t)data->dma_tx.fifo_threshold;

    /* direction is given by the DT */
    stream->dma_cfg.head_block = blk_cfg;

    /* Pass SPI device as callback context */
    stream->dma_cfg.user_data = (void*)dev;

    /* pass our client origin to the dma: data->dma_tx.dma_channel */
    return dma_config(data->dma_tx.dma_dev, data->dma_tx.channel, &stream->dma_cfg);
}

static int spi_stm32_dma_rx_load(struct device const* dev, uint8_t* buf, size_t len) {
    SPI_TypeDef* spi = DEVICE_STM32_GET_SPI(dev);
    struct spi_stm32_data* data = dev->data;
    struct dma_block_config* blk_cfg;

    /* retrieve active RX DMA channel (used in callback) */
    struct stream* stream = &data->dma_rx;

    blk_cfg = &stream->dma_blk_cfg;

    /* prepare the block for this RX DMA channel */
    (void) memset(blk_cfg, 0, sizeof(struct dma_block_config));
    blk_cfg->block_size = len;

    /* rx direction has periph as source and mem as dest. */
    if ((buf == NULL) || (len == 0)) {
        /* if rx buff is null, then write data to dummy address. */
        blk_cfg->dest_address  = (uint32_t)&dummy_rx_tx_buffer;
        blk_cfg->dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
    }
    else {
        #ifdef CONFIG_SPI_STM32_DMA_CACHED_MEMORY
        /* Clean too: the TX buffer may share these lines and is cleaned only later */
        if (stm32_buf_is_cached((uintptr_t)buf, len)) {
            sys_cache_data_flush_and_invd_range(buf, len);
        }
        #endif /* CONFIG_SPI_STM32_DMA_CACHED_MEMORY */

        blk_cfg->dest_address = (uint32_t)buf;
        if (data->dma_rx.dst_addr_increment) {
            blk_cfg->dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
        }
        else {
            blk_cfg->dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
        }
    }

    blk_cfg->source_address = ll_dma_get_reg_addr(spi, SPI_STM32_DMA_RX);
    if (data->dma_rx.src_addr_increment) {
        blk_cfg->source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
    }
    else {
        blk_cfg->source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
    }

    /* give the fifo mode from the DT */
    blk_cfg->fifo_mode_control = (uint16_t)data->dma_rx.fifo_threshold;

    /* direction is given by the DT */
    stream->dma_cfg.head_block = blk_cfg;
    stream->dma_cfg.user_data  = (void*)dev;

    /* pass our client origin to the dma: data->dma_rx.channel */
    return dma_config(data->dma_rx.dma_dev, data->dma_rx.channel, &stream->dma_cfg);
}

static int spi_dma_move_rx_buffers(struct device const* dev, size_t len) {
    struct spi_stm32_data* data = dev->data;
    size_t dma_segment_len;
    int ret;

    dma_segment_len = len * data->dma_rx.dma_cfg.dest_data_size;
    ret = spi_stm32_dma_rx_load(dev, data->ctx.rx_buf, dma_segment_len);

    return (ret);
}

static int spi_dma_move_tx_buffers(struct device const* dev, size_t len) {
    struct spi_stm32_data* data = dev->data;
    size_t dma_segment_len;
    int ret;

    dma_segment_len = (len * data->dma_tx.dma_cfg.source_data_size);

    ret = spi_stm32_dma_tx_load(dev, data->ctx.tx_buf, dma_segment_len);

    return (ret);
}

static int spi_dma_move_buffers(struct device const* dev, size_t len) {
    int ret;

    ret = spi_dma_move_rx_buffers(dev, len);
    if (ret == 0) {
        ret = spi_dma_move_tx_buffers(dev, len);
    }

    return (ret);
}

static void spi_dma_enable_requests(SPI_TypeDef* spi) {
    uint32_t transfer_dir = ll_get_transfer_direction(spi);

    if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
        ll_dma_enable_req_tx_rx(spi);
    }
    else if (transfer_dir == STM32_SPI_HALF_DUPLEX_TX) {
        LL_SPI_EnableDMAReq_TX(spi);
    }
    else {
        LL_SPI_EnableDMAReq_RX(spi);
    }
}

#ifndef CONFIG_SPI_RTIO
static void spi_stm32_dma_tx_done(struct device const* dev) {
    const struct spi_stm32_config* cfg = dev->config;
    __maybe_unused SPI_TypeDef* spi = cfg->spi;

    #ifdef SPI_SR_FTLVL
    while (LL_SPI_GetTxFIFOLevel(spi) > 0) {
        /* pass */
    }
    #endif /* SPI_SR_FTLVL */
}
#endif /* !CONFIG_SPI_RTIO */

static void spi_stm32_dma_rx_done(struct device const* dev, struct spi_config const* config) {
    const struct spi_stm32_config* cfg = dev->config;
    struct spi_stm32_data* data = dev->data;
    struct spi_context* ctx = &data->ctx;
    SPI_TypeDef* spi = cfg->spi;
    __maybe_unused size_t dfs = bits2bytes(config->operation);
    __maybe_unused uint32_t transfer_dir = LL_SPI_GetTransferDirection(spi);

    #ifdef CONFIG_SPI_STM32_ERRATA_BUSY
    (void) WAIT_FOR(!ll_spi_dma_busy(spi), CONFIG_SPI_STM32_BUSY_FLAG_TIMEOUT, k_yield());
    #else
    /* wait until spi is no more busy */
    while (ll_spi_dma_busy(spi) && LL_SPI_IsEnabled(spi)) {
        if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)) {
            uint32_t width = SPI_WORD_SIZE_GET(config->operation);
            /* The TXC flag is not raised at the end of a 9, 17 or 25 bit transfer.
             * In that case, just break the loop, transfer should be done anyway.
             */
            if ((width == 9U) || (width == 17U) || (width == 25U)) {
                break;
            }
        }
    }
    #endif /* CONFIG_SPI_STM32_ERRATA_BUSY */

    #ifndef CONFIG_SPI_RTIO
    #ifdef CONFIG_SPI_STM32_DMA_CACHED_MEMORY
    if (transfer_dir != STM32_SPI_HALF_DUPLEX_TX) {
        size_t rx_bytes = (data->rx_len * dfs);

        if ((data->ctx.rx_buf != NULL) &&
            stm32_buf_is_cached((uintptr_t)data->ctx.rx_buf, rx_bytes)) {
            sys_cache_data_invd_range(data->ctx.rx_buf, rx_bytes);
        }
    }
    #endif /* CONFIG_SPI_STM32_DMA_CACHED_MEMORY */

    if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
        spi_context_update_tx(ctx, dfs, data->tx_len);
        spi_context_update_rx(ctx, dfs, data->rx_len);
    }
    else if (transfer_dir == STM32_SPI_HALF_DUPLEX_TX) {
        spi_context_update_tx(ctx, dfs, data->tx_len);
    }
    else {
        spi_context_update_rx(ctx, dfs, data->rx_len);
    }
    #endif /* !CONFIG_SPI_RTIO */

    data->tx_len = data->rx_len = 0U;
}
#endif /* CONFIG_SPI_STM32_DMA */

static size_t spi_stm32_send_next_frame(SPI_TypeDef* spi, struct spi_stm32_data* data,
                                        size_t fifo_space) {
    struct spi_context* ctx = &data->ctx;
    size_t const dfs = bits2bytes(ctx->config->operation);
    uint32_t tx_frame = data->orc;
    size_t len;

    if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) &&
        ((dfs == 4U) ||
        ((dfs == 2U) && (fifo_space >= 2U) && (ctx->tx.len >= 2)) ||
        ((dfs == 1U) && (fifo_space >= 4U) && (ctx->tx.len >= 4)))) {
        if (spi_context_tx_buf_on(ctx)) {
            tx_frame = UNALIGNED_GET((uint32_t*)ctx->tx_buf);
        }
        LL_SPI_TransmitData32(spi, tx_frame);
        len = 4U / dfs;
    }
    else {
        if ((dfs == 2U) ||
            ((dfs == 1U) && (fifo_space >= 2U) && (ctx->tx.len >= 2))) {
            if (spi_context_tx_buf_on(ctx)) {
                tx_frame = UNALIGNED_GET((uint16_t*)ctx->tx_buf);
            }
            LL_SPI_TransmitData16(spi, (uint16_t)tx_frame);
            len = 2U / dfs;
        }
        else {
            if (spi_context_tx_buf_on(ctx)) {
                tx_frame = *((uint8_t*)ctx->tx_buf);
            }
            LL_SPI_TransmitData8(spi, (uint8_t)tx_frame);
            len = 1U;
        }
    }

    if (spi_context_tx_on(ctx)) {
        spi_context_update_tx(ctx, dfs, len);
    }

    return (len);
}

static size_t spi_stm32_read_next_frame(SPI_TypeDef* spi, struct spi_stm32_data* data,
                                        size_t fifo_space) {
    struct spi_context* ctx = &data->ctx;
    size_t const dfs = bits2bytes(ctx->config->operation);
    uint32_t rx_frame;
    size_t len;

    if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) &&
        ((dfs == 4U) ||
        ((dfs == 2U) && (fifo_space >= 2U) && (ctx->rx.len >= 2)) ||
        ((dfs == 1U) && (fifo_space >= 4U) && (ctx->rx.len >= 4)))) {
        rx_frame = LL_SPI_ReceiveData32(spi);
        if (spi_context_rx_buf_on(ctx)) {
            UNALIGNED_PUT(rx_frame, (uint32_t*)ctx->rx_buf);
        }
        len = 4U / dfs;
    }
    else {
        if ((dfs == 2U) ||
            ((dfs == 1U) && (fifo_space >= 2U) && (ctx->rx.len >= 2))) {
            rx_frame = LL_SPI_ReceiveData16(spi);
            if (spi_context_rx_buf_on(ctx)) {
                UNALIGNED_PUT(rx_frame, (uint16_t*)ctx->rx_buf);
            }
            len = 2U / dfs;
        }
        else {
            rx_frame = LL_SPI_ReceiveData8(spi);
            if (spi_context_rx_buf_on(ctx)) {
                UNALIGNED_PUT(rx_frame, (uint8_t*)ctx->rx_buf);
            }
            len = 1U;
        }
    }

    if (spi_context_rx_on(ctx)) {
        spi_context_update_rx(ctx, dfs, len);
    }

    return (len);
}

static bool spi_stm32_transfer_ongoing(struct spi_stm32_data* data) {
    return (spi_context_tx_on(&data->ctx) || spi_context_rx_on(&data->ctx) ||
            (data->tx_len != 0U) || (data->rx_len != 0U));
}

static int spi_stm32_get_err(SPI_TypeDef* spi) {
    uint32_t sr = stm32_reg_read(&spi->SR);

    if ((sr & SPI_STM32_ERR_MSK) != 0U) {
        LOG_ERR("%s: err=%d", __func__,
                sr & (uint32_t)SPI_STM32_ERR_MSK);

        /* OVR error must be explicitly cleared */
        if (LL_SPI_IsActiveFlag_OVR(spi)) {
            LL_SPI_ClearFlag_OVR(spi);
        }

        return (-EIO);
    }

    return (0);
}

#if defined(CONFIG_SPI_STM32_DMA_CACHED_MEMORY) && defined(CONFIG_SPI_STM32_INTERRUPT)
#define SPI_STM32_SUSP_SPIN_US  5U

/* With DMA the FIFO threshold is one frame: RXP clears once the FIFO is empty */
static bool spi_stm32_rx_fifo_drained(SPI_TypeDef* spi, uint32_t us) {
    return WAIT_FOR(!LL_SPI_IsActiveFlag_RXP(spi), us, NULL);
}
#endif /* CONFIG_SPI_STM32_DMA_CACHED_MEMORY && CONFIG_SPI_STM32_INTERRUPT */

#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
static void spi_stm32_send_fifo(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    size_t nb_sent;
    size_t fifo_space = data->fifo_threshold;

    do {
        nb_sent = spi_stm32_send_next_frame(spi, data, fifo_space);
        data->tx_len -= nb_sent;
        fifo_space -= nb_sent;
    } while ((fifo_space > 0U) && (data->tx_len > 0U));
}

static void spi_stm32_read_fifo(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    size_t nb_read;
    size_t fifo_space = data->fifo_threshold;

    do {
        nb_read = spi_stm32_read_next_frame(spi, data, fifo_space);
        data->rx_len -= nb_read;
        fifo_space -= nb_read;
    } while ((fifo_space > 0U) && (data->rx_len > 0U));
}

static int spi_stm32_shift_fifo(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    uint32_t transfer_dir = ll_get_transfer_direction(spi);

    if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
        if (LL_SPI_IsActiveFlag_DXP(spi) && (data->tx_len != 0U) && (data->rx_len != 0U)) {
            /* Complete data packet is available and complete data packet can be sent.
             * First read the RxFIFO until threshold is reached then fill the TxFIFO
             * until threshold is reached or all data for the transfer are sent.
             * The order is important to prevent overruns. This allows using the FIFOs
             * to their full capacity.
             */
            spi_stm32_read_fifo(spi, data);
            spi_stm32_send_fifo(spi, data);
        }
    }
    else if (transfer_dir == STM32_SPI_HALF_DUPLEX_RX) {
        if (ll_rx_is_not_empty(spi) && (data->rx_len != 0U)) {
            /* Complete data packet is available.
             * Read the RxFIFO until threshold is reached.
             */
            spi_stm32_read_fifo(spi, data);
        }
    }
    else if (transfer_dir == STM32_SPI_HALF_DUPLEX_TX) {
        if (ll_tx_is_not_full(spi) && (data->tx_len != 0U)) {
            /* Complete data packet can be sent.
             * Fill the TxFIFO until threshold is reached or all data for the transfer
             * are sent.
             */
            spi_stm32_send_fifo(spi, data);
        }
    }

    if ((transfer_dir != STM32_SPI_HALF_DUPLEX_TX) && LL_SPI_IsActiveFlag_EOT(spi)) {
        /* Full-Duplex or Half-Duplex RX cases */
        /* At the end of transfer, if transfer size is not a multiple of the FIFO
         * threshold, some data may remain in the RxFIFO and neither the DXP nor
         * the RXP flags are set (because the RxFIFO is not full).
         * Read the remaining bytes here.
         */
        if (data->rx_len > 0U) {
            spi_stm32_read_fifo(spi, data);
        }
    }

    return (0);
}
#endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */

/*
 * Full-duplex controller polling: true when no RX data is to be stored for the
 * next frame (RX buffers exhausted or a NULL RX buffer).
 */
static inline bool spi_stm32_tx_only(struct spi_stm32_data* data) {
    return ((data->tx_len != 0U) && !spi_context_rx_buf_on(&data->ctx));
}

/*
 * Full-duplex controller polling: number of frames up to the end of the current
 * RX buffer, or all remaining frames when the RX buffers are exhausted.
 */
static inline uint32_t spi_stm32_segment_frames(struct spi_stm32_data* data) {
    struct spi_context* ctx = &data->ctx;

    return (spi_context_rx_on(ctx) ? MIN((uint32_t)ctx->rx.len, data->tx_len) : data->tx_len);
}

/*
 * Drop the frames received during a TX-only segment once the bus is idle and
 * clear the resulting overrun.
 */
static void spi_stm32_drop_rx_frames(SPI_TypeDef* spi, struct spi_stm32_data* data,
                                     uint32_t frames) {
    /* The last frame is still being shifted: wait for it to be received */
    while (ll_tx_is_not_full(spi) == 0U) {
        /* NOP */
    }

    #ifdef CONFIG_SPI_STM32_ERRATA_BUSY
    (void) WAIT_FOR(ll_spi_is_busy(spi) == 0U, CONFIG_SPI_STM32_BUSY_FLAG_TIMEOUT, NULL);
    #else
    while ((ll_spi_is_busy(spi) != 0U) && LL_SPI_IsEnabled(spi)) {
        #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
        uint32_t width = SPI_WORD_SIZE_GET(data->ctx.config->operation);

        if ((ll_get_transfer_size(spi) == 0) &&
            ((width == 9U) || (width == 17U) || (width == 25U))) {
            ll_disable_spi(spi);
        }
        #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */
    }
    #endif /* CONFIG_SPI_STM32_ERRATA_BUSY */

    while (ll_rx_is_not_empty(spi) != 0U) {
        (void) LL_SPI_ReceiveData8(spi);
    }

    LL_SPI_ClearFlag_OVR(spi);

    spi_context_update_rx(&data->ctx, bits2bytes(data->ctx.config->operation), frames);
    data->rx_len -= frames;
}

/*
 * Full-duplex controller polling: shift the frames up to the next RX buffer
 * back to back, without waiting for each received frame.
 * assumes no fifo and bits reset before starting transfer.
 */
static void spi_stm32_shift_m_tx_only(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    const uint32_t frames = spi_stm32_segment_frames(data);

    for (uint32_t i = 0U; i < frames; i++) {
        data->tx_len -= spi_stm32_send_next_frame(spi, data, 0U);

        while (ll_tx_is_not_full(spi) == 0U) {
            /* NOP */
        }
    }

    spi_stm32_drop_rx_frames(spi, data, frames);
}

/*
 * Full-duplex controller polling: shift the frames up to the end of the current
 * RX buffer, reading each received frame before sending the next one.
 * assumes no fifo and bits reset before starting transfer.
 */
static void spi_stm32_shift_m_tx_rx(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    const uint32_t frames = spi_stm32_segment_frames(data);

    for (uint32_t i = 0U; i < frames; i++) {
        data->tx_len -= spi_stm32_send_next_frame(spi, data, 0U);

        while (ll_rx_is_not_empty(spi) == 0U) {
            /* NOP */
        }

        data->rx_len -= spi_stm32_read_next_frame(spi, data, 0U);
    }
}

/* Shift a SPI frame as controller. */
static int spi_stm32_shift_m(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
    if (ll_get_transfer_size(spi) > 0U) {
        /* Transfer size is set, use FIFO mode. */
        return spi_stm32_shift_fifo(spi, data);
    }
    #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */

    uint32_t dir = ll_get_transfer_direction(spi);

    if (IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
        if (dir == STM32_SPI_FULL_DUPLEX) {
            /* RXNE-driven: TXE interrupt is not enabled for this path.
             * Read the received frame, then queue the next TX frame to keep
             * the one-frame pipeline full.
             * After the last TX frame, re-enable TXE so the trailing TXE ISR
             * provides a guaranteed exit point once BSY has cleared.
             */
            if (ll_rx_is_not_empty(spi) && (data->rx_len != 0U)) {
                data->rx_len -= spi_stm32_read_next_frame(spi, data, 0U);
                if (data->tx_len != 0U) {
                    data->tx_len -= spi_stm32_send_next_frame(spi, data, 0U);
                }
                else {
                    /* All TX done; request one trailing TXE interrupt
                     * to exit cleanly once BSY is cleared.
                     */
                    ll_enable_int_tx_empty(spi);
                }
            }
        }
        else if (dir == STM32_SPI_HALF_DUPLEX_TX) {
                /* Half-duplex TX: TXE flag-based handling. */
            if (ll_tx_is_not_full(spi) && (data->tx_len != 0U)) {
                data->tx_len -= spi_stm32_send_next_frame(spi, data, 0U);
            }
        }
        else if (dir == STM32_SPI_HALF_DUPLEX_RX) {
            /* Half-duplex RX: RXNE flag-based handling. */
            if (ll_rx_is_not_empty(spi) && (data->rx_len != 0U)) {
                data->rx_len -= spi_stm32_read_next_frame(spi, data, 0U);
            }
        }
        else {
            /* Unexpected transfer direction */
            return (-EINVAL);
        }
    }
    else { /* CONFIG_SPI_STM32_INTERRUPT */
        /* Polling case */
        if (dir == STM32_SPI_FULL_DUPLEX) {
            /* Note: those functions send and receive buffer, not only bytes */
            if (spi_stm32_tx_only(data)) {
                spi_stm32_shift_m_tx_only(spi, data);
            }
            else {
                spi_stm32_shift_m_tx_rx(spi, data);
            }
        }
        else if (dir == STM32_SPI_HALF_DUPLEX_TX) {
            if (data->tx_len != 0U) {
                while (!ll_tx_is_not_full(spi)) {
                    /* NOP */
                }

                data->tx_len -= spi_stm32_send_next_frame(spi, data, 0U);
            }
        }
        else if (dir == STM32_SPI_HALF_DUPLEX_RX) {
            if (data->rx_len != 0U) {
                while (!ll_rx_is_not_empty(spi)) {
                    /* NOP */
                }

                data->rx_len -= spi_stm32_read_next_frame(spi, data, 0U);
            }
        }
        else {
            /* Unexpected transfer direction */
            return (-EINVAL);
        }
    } /* CONFIG_SPI_STM32_INTERRUPT */

    return (0);
}

/* Shift a SPI frame as peripheral. */
static void spi_stm32_shift_s(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) && !defined(CONFIG_SPI_RTIO)
    if (ll_get_transfer_size(spi) > 0U) {
        /* Transfer size is set, use FIFO mode. */
        spi_stm32_shift_fifo(spi, data);
        return;
    }
    #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */

    uint32_t dir = ll_get_transfer_direction(spi);

    if ((dir != STM32_SPI_HALF_DUPLEX_RX) &&
        ll_tx_is_not_full(spi) &&
        (data->tx_len != 0U)) {
        data->tx_len -= spi_stm32_send_next_frame(spi, data, 0U);
    }
    else {
        ll_disable_int_tx_empty(spi);
    }

    if ((dir != STM32_SPI_HALF_DUPLEX_TX) &&
        ll_rx_is_not_empty(spi) &&
        (data->rx_len != 0U)) {
        data->rx_len -= spi_stm32_read_next_frame(spi, data, 0U);
    }
}

/*
 * Without a FIFO, we can only shift out one frame's worth of SPI
 * data, and read the response back.
 */
__maybe_unused
static int spi_stm32_shift_frames(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    spi_operation_t operation = data->ctx.config->operation;
    int ret;

    if (SPI_OP_MODE_GET(operation) == SPI_OP_MODE_CONTROLLER) {
        ret = spi_stm32_shift_m(spi, data);
        if (ret != 0) {
            return (ret);
        }
    }
    else {
        spi_stm32_shift_s(spi, data);
    }

    ret = spi_stm32_get_err(spi);

    return (ret);
}

static void spi_stm32_cs_control(struct device const* dev, bool on __maybe_unused) {
    __maybe_unused struct spi_stm32_data* data = dev->data;

    spi_context_cs_control(&data->ctx, on);

    #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32_spi_subghz)
    const struct spi_stm32_config* cfg = dev->config;

    if (cfg->is_subghzspi) {
        if (on) {
            LL_PWR_SelectSUBGHZSPI_NSS();
        }
        else {
            LL_PWR_UnselectSUBGHZSPI_NSS();
        }
    }
    #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32_spi_subghz) */
}

#ifdef CONFIG_SPI_STM32_DMA
/*
 * Start the DMA channels configured by spi_dma_move_*_buffers() for this
 * direction. With enable_spi, also set SPE and assert CS. The order is:
 *
 * 1. RX DMA: it only waits for received data, so it can start before SPE.
 * 2. SPE: the SPI drives SCK and MOSI only while SPE is set.
 * 3. CS: asserted once the target's lines are driven.
 * 4. TX DMA: from SPE on, MOSI is driven whether or not a frame has arrived,
 *    which stretches the first bit, so only this start is left after SPE.
 */
static int spi_dma_start(struct device const* dev, uint32_t transfer_dir, bool enable_spi) {
    const struct spi_stm32_config* cfg = dev->config;
    struct spi_stm32_data* data = dev->data;
    int ret;

    if ((transfer_dir == STM32_SPI_FULL_DUPLEX) || (transfer_dir == STM32_SPI_HALF_DUPLEX_RX)) {
        ret = dma_start(data->dma_rx.dma_dev, data->dma_rx.channel);
        if (ret != 0) {
            return (ret);
        }
    }

    if (enable_spi) {
        LL_SPI_Enable(cfg->spi);
        spi_stm32_cs_control(dev, true);
    }

    if ((transfer_dir == STM32_SPI_FULL_DUPLEX) || (transfer_dir == STM32_SPI_HALF_DUPLEX_TX)) {
        return dma_start(data->dma_tx.dma_dev, data->dma_tx.channel);
    }

    return (0);
}
#endif /* CONFIG_SPI_STM32_DMA */

static void spi_stm32_msg_start(struct device const* dev, bool is_rx_empty) {
    const struct spi_stm32_config* cfg = dev->config;
    SPI_TypeDef* spi = cfg->spi;
    __maybe_unused uint32_t transfer_dir = LL_SPI_GetTransferDirection(spi);

    ARG_UNUSED(is_rx_empty);

    #if defined(CONFIG_SPI_STM32_INTERRUPT) && defined(CONFIG_SOC_SERIES_STM32H7X)
    /* Make sure IRQ is disabled to avoid any spurious IRQ to happen */
    irq_disable(cfg->irq_line);
    #endif /* CONFIG_SPI_STM32_INTERRUPT && CONFIG_SOC_SERIES_STM32H7X */

    /* Make sure DXP and EOT interrupts are disabled before starting the transfer */
    ll_disable_int_eot_dxp(spi);

    LL_SPI_Enable(spi);

    /* With the STM32MP1, STM32U5 and the STM32H7,
     * if the device is the SPI controller,
     * we need to enable the start of the transfer with
     * LL_SPI_StartMasterTransfer(spi)
     */
    if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) &&
        (LL_SPI_GetMode(spi) == LL_SPI_MODE_MASTER)) {
        LL_SPI_StartMasterTransfer(spi);
        while (!LL_SPI_IsActiveMasterTransfer(spi)) {
            /* NOP */
        }
    }

    #ifdef CONFIG_SOC_SERIES_STM32H7X
    /*
     * Add a small delay after enabling to prevent transfer stalling at high
     * system clock frequency (see errata sheet ES0392).
     */
    k_busy_wait(WAIT_1US);
    #endif /* CONFIG_SOC_SERIES_STM32H7X */

    /* This is turned off in spi_stm32_complete(). */
    spi_stm32_cs_control(dev, true);

    if (IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
        ll_enable_int_errors(spi);

        if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
            struct spi_stm32_data *data = dev->data;

            if (ll_get_transfer_size(spi) != 0U) {
                #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
                /* H7 with FIFO full-duplex:
                 * Fill the TX FIFO with as many frames as possible,
                 * up to the FIFO threshold. The DXP ISR will keep the
                 * FIFO full until all data is sent.
                 */
                spi_stm32_send_fifo(spi, data);
                ll_enable_int_dxp(spi);
                #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */
            }
            else {
                /* Non-H7 or H7 without FIFO full-duplex:
                 * Seed the TX pipeline with the first frame and enable RXNE only.
                 * Each RXNE ISR reads one received frame then sends the next,
                 * keeping exactly one frame in flight.
                 * This eliminates RX overrun without busy-waiting in ISR context.
                 */
                data->tx_len -= spi_stm32_send_next_frame(spi, data, 0U);
                ll_enable_int_rx_not_empty(spi);
            }
        }
        else {
            if (transfer_dir != STM32_SPI_HALF_DUPLEX_TX) {
                ll_enable_int_rx_not_empty(spi);
            }

            if (transfer_dir != STM32_SPI_HALF_DUPLEX_RX) {
                ll_enable_int_tx_empty(spi);
            }
        }

        if (ll_get_transfer_size(spi) != 0U) {
            ll_enable_int_eot(spi);
        }

        #if defined(CONFIG_SPI_STM32_INTERRUPT) && defined(CONFIG_SOC_SERIES_STM32H7X)
        irq_enable(cfg->irq_line);
        #endif /* defined (CONFIG_SPI_STM32_INTERRUPT) && defined(CONFIG_SOC_SERIES_STM32H7X) */
    }
    else {
        #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
        if ((transfer_dir == STM32_SPI_FULL_DUPLEX)     &&
            (LL_SPI_GetMode(spi) == LL_SPI_MODE_MASTER) &&
            (ll_get_transfer_size(spi) != 0U)) {
            /* Polling mode: send the first frame so that only DXP and EOT are
             * checked next.
             */
            struct spi_stm32_data* data = dev->data;

            spi_stm32_send_fifo(spi, data);
        }
        #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */
    }
}

#ifdef CONFIG_SPI_RTIO
/* Forward declaration for RTIO handlers convenience */
static void spi_stm32_iodev_complete(struct device const* dev, int status);
static int spi_stm32_configure(struct device const* dev,
                               struct spi_config const* config,
                               bool write, bool read);
static int32_t spi_stm32_set_transfer_size(struct device const* dev,
                                           struct spi_config const* config,
                                           struct spi_buf_set const* tx_bufs,
                                           struct spi_buf_set const* rx_bufs);

static void spi_stm32_iodev_msg_start(struct device const* dev, struct spi_config* config,
                                      const uint8_t* tx_buf, uint8_t* rx_buf, uint32_t buf_len) {
    struct spi_stm32_data* data = dev->data;
    struct spi_context* ctx = &data->ctx;
    const size_t dfs = bits2bytes(config->operation);
    const uint32_t size = (buf_len / dfs);
    bool use_dma = false;

    if ((buf_len % dfs) != 0) {
        LOG_ERR("Buffer length is not a multiple of data frame size");
        spi_stm32_iodev_complete(dev, -EINVAL);
        return;
    }

    #if defined(CONFIG_SPI_STM32_DMA)
    use_dma = ((data->dma_tx.dma_dev != NULL) && (data->dma_rx.dma_dev != NULL));
    #endif /* CONFIG_SPI_STM32_DMA */

    ctx->tx.current = NULL;
    ctx->rx.current = NULL;

    ctx->tx_buf   = tx_buf;
    ctx->rx_buf   = rx_buf;
    ctx->tx.len   = (tx_buf != NULL) ? size : 0;
    ctx->rx.len   = (rx_buf != NULL) ? size : 0;
    ctx->tx.count = (tx_buf != NULL) ? 1 : 0;
    ctx->rx.count = (rx_buf != NULL) ? 1 : 0;

    ctx->sync_status = 0;
    data->ctx.owner = config;

    if (!spi_stm32_transfer_ongoing(data)) {
        spi_stm32_iodev_complete(dev, 0);
        return;
    }

    __maybe_unused const struct spi_stm32_config* cfg = dev->config;
    __maybe_unused SPI_TypeDef* spi = cfg->spi;

    if (!use_dma) {
        if (spi_stm32_set_transfer_size(dev, config, NULL, NULL) != 0) {
            spi_stm32_iodev_complete(dev, -EINVAL);
        }
    }

    #ifdef CONFIG_SPI_STM32_DMA
    if (use_dma) {
        #ifdef CONFIG_DCACHE
        if ((tx_buf != NULL && !stm32_buf_in_nocache((uintptr_t)tx_buf, buf_len)) ||
            (rx_buf != NULL && !stm32_buf_in_nocache((uintptr_t)rx_buf, buf_len))) {
            LOG_ERR("SPI DMA transfers not supported on cached memory");
            spi_stm32_iodev_complete(dev, -EINVAL);
            return;
        }
        #endif /* CONFIG_DCACHE */
        uint32_t transfer_dir = LL_SPI_GetTransferDirection(spi);
        size_t dma_len;
        int ret = 0;

        struct dma_config* rx_cfg = &data->dma_rx.dma_cfg;
        struct dma_config* tx_cfg = &data->dma_tx.dma_cfg;

        rx_cfg->source_data_size = rx_cfg->source_burst_length = dfs;
        rx_cfg->dest_data_size   = rx_cfg->dest_burst_length   = dfs;
        tx_cfg->source_data_size = tx_cfg->source_burst_length = dfs;
        tx_cfg->dest_data_size   = tx_cfg->dest_burst_length   = dfs;

        spi_dma_enable_requests(spi);

        data->status_flags = 0;
        data->tx_len = ctx->tx.len;
        data->rx_len = ctx->rx.len;

        if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
            dma_len = spi_context_max_continuous_chunk(ctx);
            ret = spi_dma_move_buffers(dev, dma_len);
        }
        else if (transfer_dir == STM32_SPI_HALF_DUPLEX_TX) {
            dma_len = ctx->tx.len;
            ret = spi_dma_move_tx_buffers(dev, dma_len);
        }
        else {
            dma_len = ctx->rx.len;
            ret = spi_dma_move_rx_buffers(dev, dma_len);
        }

        if (ret != 0) {
            LOG_ERR("Failed to configure SPI DMA transfer");
            spi_stm32_iodev_complete(dev, -EIO);
            return;
        }

        ret = spi_dma_start(dev, transfer_dir, true);
        if (ret != 0) {
            LOG_ERR("Failed to start SPI DMA transfer");
            spi_stm32_iodev_complete(dev, -EIO);
            return;
        }

        #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
        if (SPI_OP_MODE_GET(config->operation) == SPI_OP_MODE_CONTROLLER) {
            LL_SPI_StartMasterTransfer(spi);
        }
        #endif /* st_stm32h7_spi */

        return;
    }
    #endif /* CONFIG_SPI_STM32_DMA */
    spi_stm32_msg_start(dev, rx_buf == NULL);
}

static void spi_stm32_iodev_start(struct device const* dev) {
    struct spi_stm32_data* data = dev->data;
    struct spi_rtio* rtio_ctx = data->rtio_ctx;
    struct spi_dt_spec* spi_dt_spec = rtio_ctx->txn_curr->sqe.iodev->data;
    struct spi_config* spi_config = &spi_dt_spec->config;
    struct rtio_sqe* sqe = &rtio_ctx->txn_curr->sqe;

    switch (sqe->op) {
        case RTIO_OP_RX :
            spi_stm32_iodev_msg_start(dev, spi_config, NULL, sqe->rx.buf, sqe->rx.buf_len);
            break;

        case RTIO_OP_TX :
            spi_stm32_iodev_msg_start(dev, spi_config, sqe->tx.buf, NULL, sqe->tx.buf_len);
            break;

        case RTIO_OP_TINY_TX :
            spi_stm32_iodev_msg_start(dev, spi_config, sqe->tiny_tx.buf, NULL,
                                      sqe->tiny_tx.buf_len);
            break;

        case RTIO_OP_TXRX :
            spi_stm32_iodev_msg_start(dev, spi_config, sqe->txrx.tx_buf, sqe->txrx.rx_buf,
                                      sqe->txrx.buf_len);
            break;

        default :
            LOG_ERR("Invalid op code %d for submission %p", sqe->op, (void *)sqe);
            spi_stm32_iodev_complete(dev, -EINVAL);
            break;
    }
}

static inline int spi_stm32_iodev_prepare_start(struct device const* dev) {
    struct spi_stm32_data* data = dev->data;
    struct spi_rtio* rtio_ctx = data->rtio_ctx;
    struct spi_dt_spec* spi_dt_spec = rtio_ctx->txn_curr->sqe.iodev->data;
    struct spi_config* spi_config = &spi_dt_spec->config;
    uint8_t op_code = rtio_ctx->txn_curr->sqe.op;
    bool write = (op_code == RTIO_OP_TX)      ||
                 (op_code == RTIO_OP_TINY_TX) ||
                 (op_code == RTIO_OP_TXRX);
    bool read = (op_code == RTIO_OP_RX) ||
                (op_code == RTIO_OP_TXRX);

    #ifdef CONFIG_SPI_PERIPHERAL
    data->ctx.recv_frames = 0;
    #endif /* CONFIG_SPI_PERIPHERAL */

    return spi_stm32_configure(dev, spi_config, write, read);
}

static void spi_stm32_iodev_complete(struct device const* dev, int status) {
    struct spi_stm32_data* data = dev->data;
    struct spi_rtio* rtio_ctx = data->rtio_ctx;

    if ((status == 0) && ((rtio_ctx->txn_curr->sqe.flags & RTIO_SQE_TRANSACTION) != 0)) {
        rtio_ctx->txn_curr = rtio_txn_next(rtio_ctx->txn_curr);
        spi_stm32_iodev_start(dev);
    }
    else {
        spi_stm32_cs_control(dev, false);
        while (spi_rtio_complete(rtio_ctx, status)) {
            status = spi_stm32_iodev_prepare_start(dev);
            if (status == 0) {
                spi_stm32_iodev_start(dev);
                break;
            }

            /* Clear chip select and loop to mark transfer completed with an error */
            spi_stm32_cs_control(dev, false);
        }
    }
}

static void spi_stm32_iodev_submit(struct device const* dev, struct rtio_iodev_sqe* iodev_sqe) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct spi_stm32_data* data = dev->data;
    struct spi_rtio* rtio_ctx = data->rtio_ctx;
    int ret;

    if (spi_rtio_submit(rtio_ctx, iodev_sqe)) {
        ret = spi_stm32_iodev_prepare_start(dev);
        if (ret == 0) {
            spi_stm32_iodev_start(dev);
        }
        else {
            spi_stm32_iodev_complete(dev, ret);
        }
    }
}
#endif /* CONFIG_SPI_RTIO */

static int spi_stm32_half_duplex_switch_direction(struct device const* dev) {
    const struct spi_stm32_config* cfg = dev->config;
    SPI_TypeDef* spi = cfg->spi;
    struct spi_stm32_data* data = dev->data;

    if ((LL_SPI_GetMode(spi) == LL_SPI_MODE_MASTER) &&
        !spi_context_tx_on(&data->ctx) && spi_context_rx_on(&data->ctx)) {
        LL_SPI_Disable(spi);
        ll_set_transfer_size(spi, data->rx_len);
        ll_set_transfer_direction(spi, STM32_SPI_HALF_DUPLEX_RX);
        LL_SPI_Enable(spi);

        if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)) {
            LL_SPI_StartMasterTransfer(spi);
        }

        if (IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
            ll_enable_int_eot(spi);
            ll_enable_int_errors(spi);
            ll_enable_int_rx_not_empty(spi);
        }
    }
    else if ((LL_SPI_GetMode(spi) == LL_SPI_MODE_SLAVE) &&
             spi_context_tx_on(&data->ctx) && !spi_context_rx_on(&data->ctx)) {
        LL_SPI_Disable(spi);

        if (!IS_ENABLED(CONFIG_SPI_RTIO)) {
            ll_set_transfer_size(spi, data->tx_len);
        }

        ll_set_transfer_direction(spi, STM32_SPI_HALF_DUPLEX_TX);
        LL_SPI_Enable(spi);

        if (IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
            if (!IS_ENABLED(CONFIG_SPI_RTIO)) {
                ll_enable_int_eot(spi);
            }

            ll_enable_int_errors(spi);
            ll_enable_int_tx_empty(spi);
        }
    }

    return (0);
}

static void spi_stm32_complete(struct device const* dev, int status) {
    const struct spi_stm32_config* cfg = dev->config;
    SPI_TypeDef* spi = cfg->spi;
    struct spi_stm32_data* data = dev->data;
    struct spi_context* ctx = &data->ctx;
    bool will_switch_direction = ((status == 0) &&
                                  (ll_get_transfer_direction(spi) != STM32_SPI_FULL_DUPLEX) &&
                                  spi_stm32_transfer_ongoing(data));

    #ifdef CONFIG_SPI_RTIO
    #if defined(CONFIG_SPI_STM32_INTERRUPT) && defined(CONFIG_SOC_SERIES_STM32H7X)
    /* On H7, with SPI still enabled, the ISR is always called, even if the interrupt
     * enable register is cleared.
     * As a workaround, disable the IRQ at NVIC level to prevent any spurious interrupt.
     */
    irq_disable(cfg->irq_line);
    #endif /* CONFIG_SPI_STM32_INTERRUPT && CONFIG_SOC_SERIES_STM32H7X */

    if ((data->rtio_ctx->txn_head != NULL) &&
        ((ll_get_transfer_direction(spi) == STM32_SPI_FULL_DUPLEX) ||
         !spi_stm32_transfer_ongoing(data))) {
        ll_clear_txtf_ovr_eot_flag(spi);
        ll_disable_int_eot_dxp(spi);
        spi_stm32_iodev_complete(dev, status);
        return;
    }
    #endif /* CONFIG_SPI_RTIO */

    if (IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
        ll_disable_int_txe_rxne(spi);
        ll_disable_int_errors(spi);
        ll_disable_int_eot_dxp(spi);
    }

    /* Flush RX buffer */
    while (DT_HAS_COMPAT_STATUS_OKAY(st_stm32_spi_fifo) &&
           ll_rx_is_not_empty(spi)) {
        (void) LL_SPI_ReceiveData8(spi);

        if (IS_ENABLED(__GTEST)) {
            break;
        }
    }

    spi_operation_t operation = ctx->config->operation;

    if (LL_SPI_GetMode(spi) == LL_SPI_MODE_MASTER) {
        #ifdef SPI_SR_FTLVL
        /* Disable procedure: the TX FIFO empties before BSY is checked */
        while ((LL_SPI_GetTxFIFOLevel(spi) != 0U) && LL_SPI_IsEnabled(spi)) {
            if (IS_ENABLED(__GTEST)) {
                break;
            }
        }
        #endif /* SPI_SR_FTLVL */

        while (ll_spi_is_busy(spi) && LL_SPI_IsEnabled(spi)) {
            if (IS_ENABLED(__GTEST)) {
                break;
            }

            if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)) {
                uint32_t width = SPI_WORD_SIZE_GET(operation);
                /* In non-FIFO mode (TSIZE == 0), the TXC flag is not raised at the end
                 * of 9, 17 or 25 bit transfer, so disable the SPI in these cases to
                 * avoid being stuck.
                 */
                if ((ll_get_transfer_size(spi) == 0) &&
                    ((width == 9U) || (width == 17U) || (width == 25U))) {
                    ll_disable_spi(spi);
                }
            }

            if (STM32_SPI_HALF_DUPLEX_RX == ll_get_transfer_direction(spi)) {
                ll_disable_spi(spi);
            }

            #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
            /* MASRX suspend holds TXC back; RXP still set means the RX DMA gave up */
            if (LL_SPI_IsActiveFlag_SUSP(spi) && LL_SPI_IsActiveMasterTransfer(spi)) {
                if (LL_SPI_IsActiveFlag_RXP(spi)) {
                    ll_disable_spi(spi);
                }
                else {
                    LL_SPI_ClearFlag_SUSP(spi);
                }
            }
            #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */
        }

        /* Half-duplex master TX->RX keeps the transfer ongoing: hold a GPIO CS
         * asserted across the direction switch instead of toggling it.
         */
        if (!will_switch_direction) {
            spi_stm32_cs_control(dev, false);
        }
    }

    /* BSY flag is cleared when MODF flag is raised */
    if (LL_SPI_IsActiveFlag_MODF(spi)) {
        LL_SPI_ClearFlag_MODF(spi);
    }

    ll_clear_txtf_ovr_eot_flag(spi);

    #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
    LL_SPI_ClearFlag_SUSP(spi);
    #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */

    ll_set_transfer_size(spi, 0);

    #ifdef CONFIG_SPI_PERIPHERAL
    bool peripheral_hd_tx = spi_context_is_peripheral(ctx) &&
                            (operation & SPI_HALF_DUPLEX)  &&
                            (ll_get_transfer_direction(spi) == STM32_SPI_HALF_DUPLEX_TX);
    #else
    bool peripheral_hd_tx = false;
    #endif

    /*
     * Keep SPE enabled for SPI_HOLD_ON_CS or Peripheral Half-Duplex TX.
     * Application must call spi_release() to disable SPE.
     */
    if (!peripheral_hd_tx && !(operation & SPI_HOLD_ON_CS)) {
        ll_disable_spi(spi);
    }
    else {
        #if defined(CONFIG_SPI_STM32_INTERRUPT) && defined(CONFIG_SOC_SERIES_STM32H7X)
        /* On H7, with SPI still enabled, the ISR is always called, even if the interrupt
         * enable register is cleared.
         * As a workaround, disable the IRQ at NVIC level.
         */
        irq_disable(cfg->irq_line);
        #endif /* CONFIG_SPI_STM32_INTERRUPT && CONFIG_SOC_SERIES_STM32H7X */
    }

    if (will_switch_direction) {
        spi_stm32_half_duplex_switch_direction(dev);
    }
    else {
        #if defined(CONFIG_SPI_ASYNC) && !defined(CONFIG_SPI_RTIO)
        /* transceive() leaves the lock of a successful async transfer to this path */
        if (data->ctx.asynchronous) {
            spi_stm32_pm_policy_state_lock_put(dev);
        }
        #endif /* CONFIG_SPI_ASYNC && !CONFIG_SPI_RTIO */
        spi_context_complete(&data->ctx, dev, status);
    }
}

#if defined(CONFIG_SPI_STM32_INTERRUPT)
__maybe_unused
static void /**/spi_stm32_isr(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct spi_stm32_config* cfg = dev->config;
    struct spi_stm32_data* data = dev->data;
    SPI_TypeDef* spi = cfg->spi;
    int ret;

    #if defined(CONFIG_SPI_RTIO)
    /* With RTIO, an interrupt can occur even though they
     * are all previously disabled. Ignore it then.
     */
    if (ll_are_int_disabled(spi)) {
        return;
    }
    #endif /* CONFIG_SPI_RTIO */

    /* Some spurious interrupts are triggered when SPI is not enabled; ignore them.
     */
    if (!LL_SPI_IsEnabled(spi)) {
        return;
    }

    #ifdef CONFIG_SPI_STM32_DMA_CACHED_MEMORY
    /*
     * A DMA transfer, told by TXDMAEN/RXDMAEN: transceive_dma() clears them at its end even
     * with SPE kept on, which the STM32U5 allows (RM0456, SPI_CFG1).
     */
    if (LL_SPI_IsEnabledDMAReq_RX(spi) || LL_SPI_IsEnabledDMAReq_TX(spi)) {
        if (spi_stm32_get_err(spi) != 0) {
            ll_disable_int_errors(spi);
            if (IS_ENABLED(CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND)) {
                /* TXC stays set: EOTIE would re-enter until the thread runs */
                ll_disable_int_eot(spi);
            }

            data->status_flags |= SPI_STM32_DMA_ERROR_FLAG;
            k_sem_give(&data->status_sem);

            return;
        }

        /* EOTIE covers SUSP and TXC too; only enabled with MASRX (transceive_dma) */
        if (IS_ENABLED(CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND) &&
            LL_SPI_IsEnabledIT_EOT(spi)) {
            struct dma_status tx_status;
            struct dma_status rx_status;

            if (LL_SPI_IsActiveFlag_SUSP(spi) && LL_SPI_IsActiveMasterTransfer(spi)) {
                /* Resuming before the RX DMA has drained the FIFO would overrun */
                if (spi_stm32_rx_fifo_drained(spi, SPI_STM32_SUSP_SPIN_US)) {
                    LL_SPI_ClearFlag_SUSP(spi);
                }
                else {
                    LL_SPI_DisableIT_EOT(spi);
                    data->status_flags |= SPI_STM32_DMA_SUSPEND_FLAG;
                    k_sem_give(&data->status_sem);
                }
            }
            else if (LL_SPI_IsActiveFlag_TXC(spi)       &&
                     (dma_get_status(data->dma_tx.dma_dev,
                                     data->dma_tx.channel,
                                     &tx_status) == 0)  &&
                     (tx_status.pending_length == 0U)   &&
                     (dma_get_status(data->dma_rx.dma_dev,
                                     data->dma_rx.channel,
                                     &rx_status) == 0)  &&
                     (rx_status.pending_length == 0U)) {
                /*
                 * TXC stays set. Not before the RX DMA is done: a suspend on the
                 * last frames still needs this interrupt.
                 */
                LL_SPI_DisableIT_EOT(spi);
            }
        }

        return;
    }
    #endif /* CONFIG_SPI_STM32_DMA_CACHED_MEMORY */

    if (!spi_stm32_transfer_ongoing(data)) {
        if (ll_rx_is_not_empty(spi)) {
            (void) LL_SPI_ReceiveData8(spi);
        }

        LL_SPI_ClearFlag_OVR(spi);
    }

    ret = spi_stm32_get_err(spi);
    if (ret != 0) {
        spi_stm32_complete(dev, ret);
        return;
    }

    if (spi_stm32_transfer_ongoing(data)) {
        ret = spi_stm32_shift_frames(spi, data);
        if (ret) {
            spi_stm32_complete(dev, ret);
            return;
        }
    }

    if ((DT_HAS_COMPAT_STATUS_OKAY(st_stm32_spi_fifo) && !DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)) &&
        (LL_SPI_GetMode(spi) == LL_SPI_MODE_MASTER) &&
        (STM32_SPI_HALF_DUPLEX_RX == ll_get_transfer_direction(spi)) &&
        !spi_context_rx_on(&data->ctx)) {
        /* In half-duplex RX controller mode, disable the SPI as soon as the last byte is
         * received to stop the transfer and prevent further reception of dummy bytes.
         */
        ll_disable_spi(spi);
        spi_stm32_complete(dev, ret);
        return;
    }

    uint32_t transfer_dir = ll_get_transfer_direction(spi);

    if (!ll_spi_is_busy(spi) &&
        (((transfer_dir == STM32_SPI_FULL_DUPLEX)    && !spi_stm32_transfer_ongoing(data)) ||
         ((transfer_dir == STM32_SPI_HALF_DUPLEX_TX) && !spi_context_tx_on(&data->ctx))    ||
         ((transfer_dir == STM32_SPI_HALF_DUPLEX_RX) && !spi_context_rx_on(&data->ctx)))) {
        spi_stm32_complete(dev, ret);
    }
}

#define SPI_EVENT_ERROR       (1UL << 1U)
#define SPI_EVENT_COMPLETE    (1UL << 2U)
#define SPI_EVENT_RX_OVERFLOW (1UL << 3U)
#define SPI_EVENT_ALL         (SPI_EVENT_ERROR | SPI_EVENT_COMPLETE | SPI_EVENT_RX_OVERFLOW)
#define SPI_EVENT_INTERNAL_TRANSFER_COMPLETE (1UL << 30U)   /* Internal flag to report that an event occurred */

#if DT_HAS_ANY_STPM3X_SPI_ISR
BUILD_ASSERT(IS_ENABLED(CONFIG_SPI_ASYNC), "STPM3X SPI requires CONFIG_SPI_ASYNC");

/**
 * @brief Receive data in 32 Bit mode
 * @param[in] spi  SPI peripheral
 * @param[in] data SPI device data structure
 * @return None
 */
static inline void stpm3x_hal_spi_rx_isr(SPI_TypeDef* spi, struct spi_stm32_data* data) {
    /**
     * Receive data in 32 Bit mode when
     * SPI_CFG1_FTHLV is LL_SPI_FIFO_TH_04DATA
     */
    uint32_t rx_frame;

    rx_frame = LL_SPI_ReceiveData32(spi);
    UNALIGNED_PUT(rx_frame, (uint32_t*)data->ctx.rx_buf);
    LL_SPI_DisableIT_RXP(spi);
}

/**
 * @brief SPI close transfer for STPM3x devices
 * @param[in] spi  SPI peripheral
 * @param[in] data SPI device data structure
 * @return None
 */
static void stpm3x_hal_spi_cls_xfer(SPI_TypeDef* spi,
                                    struct spi_stm32_data* data) {
    uint32_t itflag = spi->SR;

    /* Clear EOT and TXTF flag */
    LL_SPI_ClearFlag(spi, (SPI_IFCR_EOTC | SPI_IFCR_TXTFC));

    /* Disable SPI peripheral */
    LL_SPI_Disable(spi);

    /* Disable ITs */
    LL_SPI_DisableIT(spi, (SPI_IT_EOT | SPI_IT_TXP | SPI_IT_RXP | SPI_IT_DXP |
                           SPI_IT_UDR | SPI_IT_OVR | SPI_IT_FRE | SPI_IT_MODF));

    /* Report UnderRun error for non RX Only communication */
    if ((itflag & SPI_FLAG_UDR) != 0UL) {                       /* data->State != HAL_SPI_STATE_BUSY_RX */
        SET_BIT(data->ErrorCode, HAL_SPI_ERROR_UDR);
        LL_SPI_ClearFlag_UDR(spi);
    }

    /* Report OverRun error for non TX Only communication */
    if ((itflag & SPI_FLAG_OVR) != 0UL) {                       /* data->State != HAL_SPI_STATE_BUSY_TX */
        SET_BIT(data->ErrorCode, HAL_SPI_ERROR_OVR);
        LL_SPI_ClearFlag_OVR(spi);
    }

    /* Check if CRC error occurred */
    if ((itflag & SPI_FLAG_CRCERR) != 0UL) {
        SET_BIT(data->ErrorCode, HAL_SPI_ERROR_CRC);
        LL_SPI_ClearFlag_CRCERR(spi);
    }

    /* SPI Mode Fault error interrupt occurred */
    if ((itflag & SPI_FLAG_MODF) != 0UL) {
        SET_BIT(data->ErrorCode, HAL_SPI_ERROR_MODF);
        LL_SPI_ClearFlag_MODF(spi);
    }

    /* SPI Frame error interrupt occurred */
    if ((itflag & SPI_FLAG_FRE) != 0UL) {
        SET_BIT(data->ErrorCode, HAL_SPI_ERROR_FRE);
        LL_SPI_ClearFlag_FRE(spi);
    }
}

/**
 * @brief SPI IRQ handler for STPM3x devices (low level)
 * @param[in] spi  SPI peripheral
 * @param[in] data SPI device data structure
 * @return None
 */
static void stpm3x_hal_spi_irq_hndl_ll(SPI_TypeDef* spi,
                                       struct spi_stm32_data* data) {
    /* @see STPM3X_SPI::irq_hndl, HAL_SPI_IRQHandler */
    uint32_t itsource = spi->IER;
    uint32_t itflag   = spi->SR;
    uint32_t trigger  = (itsource & itflag);
    uint32_t handled  = 0UL;
    HAL_SPI_StateTypeDef State = data->State;

    /* SPI in mode Transmitter and Receiver */
    if (HAL_IS_BIT_CLR(trigger, SPI_FLAG_OVR) &&
        HAL_IS_BIT_CLR(trigger, SPI_FLAG_UDR) &&
        HAL_IS_BIT_SET(trigger, SPI_FLAG_DXP)) {
        stpm3x_hal_spi_rx_isr(spi, data);

        handled = 1UL;
    }

    if (handled != 0UL) {
        return;
    }

    /* SPI End Of Transfer: DMA or IT based transfer */
    if (HAL_IS_BIT_SET(trigger, SPI_FLAG_EOT)) {
        /* Clear EOT/TXTF/SUSP flag */
        spi->IFCR = (SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_SUSPC);

        /* Disable EOT interrupt */
        LL_SPI_DisableIT_EOT(spi);

        /* Call SPI Standard close procedure */
        stpm3x_hal_spi_cls_xfer(spi, data);

        data->State = HAL_SPI_STATE_READY;
        if (data->ErrorCode != HAL_SPI_ERROR_NONE) {
            bsp_hal_spi_err_callback(spi, data->ErrorCode);
            return;
        }

        if (State == HAL_SPI_STATE_BUSY_TX_RX) {
            bsp_hal_spi_tx_rx_cplt_callback(spi);
        }

        return;
    }

    if (HAL_IS_BIT_SET(itflag, SPI_FLAG_SUSP) &&
        HAL_IS_BIT_SET(itsource, SPI_FLAG_EOT)) {
        /* Abort on going, clear SUSP flag to avoid infinite looping */
        LL_SPI_ClearFlag_SUSP(spi);

        return;
    }

    /* SPI in Error Treatment */
    if ((trigger & (SPI_FLAG_MODF | SPI_FLAG_OVR | SPI_FLAG_FRE | SPI_FLAG_UDR)) != 0UL) {
        /* SPI Overrun error interrupt occurred */
        if ((trigger & SPI_FLAG_OVR) != 0UL) {
            SET_BIT(data->ErrorCode, HAL_SPI_ERROR_OVR);
            LL_SPI_ClearFlag_OVR(spi);
        }

        /* SPI Mode Fault error interrupt occurred */
        if ((trigger & SPI_FLAG_MODF) != 0UL) {
            SET_BIT(data->ErrorCode, HAL_SPI_ERROR_MODF);
            LL_SPI_ClearFlag_MODF(spi);
        }

        /* SPI Frame error interrupt occurred */
        if ((trigger & SPI_FLAG_FRE) != 0UL) {
            SET_BIT(data->ErrorCode, HAL_SPI_ERROR_FRE);
            LL_SPI_ClearFlag_FRE(spi);
        }

        /* SPI Underrun error interrupt occurred */
        if ((trigger & SPI_FLAG_UDR) != 0UL) {
            SET_BIT(data->ErrorCode, HAL_SPI_ERROR_UDR);
            LL_SPI_ClearFlag_UDR(spi);
        }

        if (data->ErrorCode != HAL_SPI_ERROR_NONE) {
            /* Disable SPI peripheral */
            LL_SPI_Disable(spi);

            /* Disable all interrupts */
            LL_SPI_DisableIT(spi, (SPI_IT_EOT | SPI_IT_RXP | SPI_IT_TXP | SPI_IT_MODF |
                                   SPI_IT_OVR | SPI_IT_FRE | SPI_IT_UDR));

            /* Restore data->State to Ready */
            data->State = HAL_SPI_STATE_READY;

            bsp_hal_spi_err_callback(spi, data->ErrorCode);
        }

        return;
    }
}

/**
 * @brief SPI IRQ handler for STPM3x devices (top level)
 * @param[in] spi  SPI peripheral
 * @param[in] data SPI device data structure
 * @param[in] irq_n IRQ number
 * @return SPI event
 */
static uint32_t stpm3x_hal_spi_irq_hndl_asynch(SPI_TypeDef* spi,
                                               struct spi_stm32_data* data,
                                               IRQn_Type irq_n) {
    uint32_t event;

    stpm3x_hal_spi_irq_hndl_ll(spi, data);

    event = 0U;
    if (data->State == HAL_SPI_STATE_READY) {
        /* When HAL SPI is back to READY state, check if there was an error */
        int err = data->ErrorCode;
        if (err != HAL_SPI_ERROR_NONE) {
            /* something went wrong and the transfer has definitely completed */
            event = (SPI_EVENT_ERROR | SPI_EVENT_INTERNAL_TRANSFER_COMPLETE);

            if (err & HAL_SPI_ERROR_OVR) {
                event |= SPI_EVENT_RX_OVERFLOW;                 /* buffer overrun */
            }
        }
        else { /* else we're done */
            event = (SPI_EVENT_COMPLETE | SPI_EVENT_INTERNAL_TRANSFER_COMPLETE);
        }

        /* Disable the interrupt */
        NVIC_DisableIRQ(irq_n);
        NVIC_ClearPendingIRQ(irq_n);
    }

    return (event & (SPI_EVENT_ALL | SPI_EVENT_INTERNAL_TRANSFER_COMPLETE));
}

/**
 * @brief SPI interrupt handler for STPM3x devices
 * @param[in] dev SPI device structure
 */
__maybe_unused static void /**/spi_stpm3x_isr(struct device const* dev) {
    const struct spi_stm32_config* cfg = dev->config;
    struct spi_stm32_data* data = dev->data;
    struct spi_context* ctx = &data->ctx;
    uint32_t event;

    event = stpm3x_hal_spi_irq_hndl_asynch(cfg->spi, data, cfg->irq_line);
    if (ctx->callback && (event & SPI_EVENT_ALL)) {
        ctx->callback(dev, (event & SPI_EVENT_ALL), ctx->callback_data);
    }
}
#endif /* DT_HAS_ANY_STPM3X_SPI_ISR */
#endif /* CONFIG_SPI_STM32_INTERRUPT */

static void spi_stm32_set_transfer_direction(struct device const* dev,
                                             struct spi_config const* config,
                                             bool write, bool read) {
    const struct spi_stm32_config* cfg = dev->config;
    SPI_TypeDef* spi = cfg->spi;

    if (config->operation & SPI_HALF_DUPLEX) {
        /* For half-duplex transfers, if both TX and RX are active:
         * For the controller, Tx is done first, then Rx.
         * For the peripheral, Rx is done first, then Tx.
         * We need to know which direction to start with in each case, hence why we need
         * the write and read flags.
         */
        if (SPI_OP_MODE_GET(config->operation) == SPI_OP_MODE_CONTROLLER) {
            if (write) {
                ll_set_transfer_direction(spi, STM32_SPI_HALF_DUPLEX_TX);
            }
            else {
                ll_set_transfer_direction(spi, STM32_SPI_HALF_DUPLEX_RX);
            }
        }
        else {
            if (read) {
                ll_set_transfer_direction(spi, STM32_SPI_HALF_DUPLEX_RX);
            }
            else {
                ll_set_transfer_direction(spi, STM32_SPI_HALF_DUPLEX_TX);
            }
        }
    }
    else {
        ll_set_transfer_direction(spi, STM32_SPI_FULL_DUPLEX);
    }
}

static int spi_stm32_configure(struct device const* dev,
                               struct spi_config const* config,
                               bool write, bool read) {
    struct spi_stm32_config const* cfg = dev->config;
    struct spi_stm32_data* data = dev->data;
    static uint32_t const scaler[] = {
        #ifdef STM32_SPI_BAUD_RATE_PRESCALER_BYPASS
        STM32_SPI_BAUD_RATE_PRESCALER_BYPASS,
        #endif /* STM32_SPI_BAUD_RATE_PRESCALER_BYPASS */
        STM32_SPI_BAUD_RATE_PRESCALER_2,
        STM32_SPI_BAUD_RATE_PRESCALER_4,
        STM32_SPI_BAUD_RATE_PRESCALER_8,
        STM32_SPI_BAUD_RATE_PRESCALER_16,
        STM32_SPI_BAUD_RATE_PRESCALER_32,
        STM32_SPI_BAUD_RATE_PRESCALER_64,
        STM32_SPI_BAUD_RATE_PRESCALER_128,
        STM32_SPI_BAUD_RATE_PRESCALER_256
    };
    SPI_TypeDef* spi = cfg->spi;
    uint32_t clock;
    int br;
    const int shift = (scaler[0] == STM32_SPI_BAUD_RATE_PRESCALER_2) ? 1 : 0;
    spi_operation_t operation = config->operation;

    #ifndef CONFIG_SPI_RTIO
    if (spi_context_configured(&data->ctx, config)) {
        spi_stm32_set_transfer_direction(dev, config, write, read);
        return (0);
    }
    #endif /* CONFIG_SPI_RTIO */

    if (!spi_stm32_is_data_width_supported(dev, SPI_WORD_SIZE_GET(operation))) {
        return (-ENOTSUP);
    }

    /* configure the frame format Motorola (default) or TI */
    if ((operation & SPI_FRAME_FORMAT_TI) == SPI_FRAME_FORMAT_TI) {
        #ifdef LL_SPI_PROTOCOL_TI
        LL_SPI_SetStandard(spi, LL_SPI_PROTOCOL_TI);
        #else
        LOG_ERR("Frame Format TI not supported");
        /* on stm32F1 or some stm32L1 (cat1,2) without SPI_CR2_FRF */
        return (-ENOTSUP);
        #endif
        #if defined(LL_SPI_PROTOCOL_MOTOROLA) && defined(SPI_CR2_FRF)
    }
    else {
        LL_SPI_SetStandard(spi, LL_SPI_PROTOCOL_MOTOROLA);
        #endif
    }

    if (IS_ENABLED(STM32_SPI_DOMAIN_CLOCK_SUPPORT) && (cfg->pclk_len > 1)) {
        if (clock_control_get_rate(DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE),
                                   (clock_control_subsys_t)&cfg->pclken[1], &clock) < 0) {
            LOG_ERR("Failed call clock_control_get_rate(pclk[1])");
            return (-EIO);
        }
    }
    else {
        if (clock_control_get_rate(DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE),
                                   (clock_control_subsys_t)&cfg->pclken[0], &clock) < 0) {
            LOG_ERR("Failed call clock_control_get_rate(pclk[0])");
            return (-EIO);
        }
    }

    /* When the scaler table does not have the LL_SPI_BAUDRATEPRESCALER_BYPASS value, the n-th
     * value of the table corresponds to a prescaler of value 2^(n+1). So in this case, it is
     * necessary to add 1 (= shift variable) to the index.
     * When the scaler table has the LL_SPI_BAUDRATEPRESCALER_BYPASS value, the n-th
     * value of the table corresponds to a prescaler of value 2^n. So in this case, there is
     * nothing to add (shift = 0).
     */
    for (br = 0; br < ARRAY_SIZE(scaler); ++br) {
        uint32_t clk = clock >> (br + shift);

        if (clk <= config->frequency) {
            break;
        }
    }

    if (br >= ARRAY_SIZE(scaler)) {
        LOG_ERR("Unsupported frequency %uHz, max %uHz, min %uHz",
                config->frequency, clock >> shift,
                clock >> (ARRAY_SIZE(scaler) - 1 + shift));
        return (-EINVAL);
    }

    ll_disable_spi(spi);
    LL_SPI_SetBaudRatePrescaler(spi, scaler[br]);

    #if defined(SPI_CFG2_IOSWP)
    if (cfg->ioswp) {
        ll_spi_swap_sdo_sdi(spi);
    }
    #endif

    #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
    if (cfg->gpio_control) {
        LL_SPI_EnableGPIOControl(cfg->spi);
    }
    else {
        LL_SPI_DisableGPIOControl(cfg->spi);
    }
    #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */

    if (SPI_MODE_GET(config->operation) & SPI_MODE_CPOL) {
        LL_SPI_SetClockPolarity(spi, STM32_SPI_CLOCK_POLARITY_HIGH);
    }
    else {
        LL_SPI_SetClockPolarity(spi, STM32_SPI_CLOCK_POLARITY_LOW);
    }

    if (SPI_MODE_GET(operation) & SPI_MODE_CPHA) {
        LL_SPI_SetClockPhase(spi, STM32_SPI_CLOCK_PHASE_2_EDGE);
    }
    else {
        LL_SPI_SetClockPhase(spi, STM32_SPI_CLOCK_PHASE_1_EDGE);
    }

    if ((operation & SPI_TRANSFER_LSB) != 0) {
        LL_SPI_SetTransferBitOrder(spi, LL_SPI_LSB_FIRST);
    }
    else {
        LL_SPI_SetTransferBitOrder(spi, LL_SPI_MSB_FIRST);
    }

    spi_stm32_set_transfer_direction(dev, config, write, read);

    #if defined(CONFIG_SPI_EXTENDED_MODES)  /* #CUSTOM@NDRS */
    if ((operation & SPI_CRC_ENABLE) != 0U) {
        LL_SPI_EnableCRC(spi);
    }
    else {
        LL_SPI_DisableCRC(spi);
    }
    #else
    LL_SPI_DisableCRC(spi);
    #endif /* CONFIG_SPI_EXTENDED_MODES */

    if (spi_cs_is_gpio(config) || cfg->soft_nss) {
        if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) &&
            (SPI_OP_MODE_GET(operation) == SPI_OP_MODE_CONTROLLER) &&
            (LL_SPI_GetNSSPolarity(spi) == LL_SPI_NSS_POLARITY_LOW)) {
            LL_SPI_SetInternalSSLevel(spi, LL_SPI_SS_LEVEL_HIGH);
        }

        LL_SPI_SetNSSMode(spi, LL_SPI_NSS_SOFT);
    }
    else {
        if ((operation & SPI_OP_MODE_PERIPHERAL) != 0U) {
            LL_SPI_SetNSSMode(spi, LL_SPI_NSS_HARD_INPUT);
        }
        else {
            LL_SPI_SetNSSMode(spi, LL_SPI_NSS_HARD_OUTPUT);
        }
    }

    if ((operation & SPI_OP_MODE_PERIPHERAL) != 0U) {
        LL_SPI_SetMode(spi, LL_SPI_MODE_SLAVE);
    }
    else {
        LL_SPI_SetMode(spi, LL_SPI_MODE_MASTER);
    }

    #if ANY_SPI_DATA_WIDTH_IS(STM32_SPI_DATA_WIDTH_FULL_4_TO_32_BIT) || \
        ANY_SPI_DATA_WIDTH_IS(STM32_SPI_DATA_WIDTH_FULL_4_TO_16_BIT)
    LL_SPI_SetDataWidth(spi, table_datawidth[SPI_WORD_SIZE_GET(operation) -
                        STM32_SPI_DATA_WIDTH_MIN]);
    #else
    LL_SPI_SetDataWidth(spi, table_datawidth[bits2bytes(operation) - 1U]);
    #endif

    if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)) {
        LL_SPI_SetMasterSSIdleness(spi,  cfg->mssi_clocks);
        LL_SPI_SetInterDataIdleness(spi, cfg->midi_clocks << SPI_CFG2_MIDI_Pos);
    }

    #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
    bool use_dma = false;

    #if defined(CONFIG_SPI_STM32_DMA)
    use_dma = (data->dma_tx.dma_dev != NULL) && (data->dma_rx.dma_dev != NULL);
    #endif /* CONFIG_SPI_STM32_DMA */

    if (!use_dma) {
        /* Configure the FIFO threshold if not using DMA */
        /* Do not use bits2bytes here, we want to get 3 for 24-bit operation */
        uint8_t dfs = DIV_ROUND_UP(SPI_WORD_SIZE_GET(operation), 8U);

        data->fifo_threshold = MAX(1, cfg->fifo_byte_threshold / dfs);
    }
    else {
        /* When using DMA, set the threshold to 1. A higher value doesn't bring better
         * performance, and is complicated to handle without using the TSIZE register.
         * And using TSIZE requires to disable and re-enable the SPI for each new buffer
         * in the DMA transaction.
         */
        data->fifo_threshold = 1;
    }

    #if defined(CONFIG_SPI_EXTENDED_MODES)  /* #CUSTOM@NDRS */
    if ((operation & SPI_STPM3X_DRV) != 0U) {
        /* Override to LL_SPI_FIFO_TH_04DATA: SPI_STPM3X_DRV uses 4-byte transactions */
        data->fifo_threshold = 4;
    }
    #endif /* CONFIG_SPI_EXTENDED_MODES */

    LL_SPI_SetFIFOThreshold(spi, table_fifo_threshold[data->fifo_threshold - 1]);
    #elif DT_HAS_COMPAT_STATUS_OKAY(st_stm32_spi_fifo)
    data->fifo_threshold = 1;
    LL_SPI_SetRxFIFOThreshold(spi, LL_SPI_RX_FIFO_TH_QUARTER);
    #else
    data->fifo_threshold = 1;
    #endif

    /* At this point, it's mandatory to set this on the context! */
    data->ctx.config = config;

    LOG_DBG("Installed config %p: freq %uHz (div = %u), mode %u/%u/%u, peripheral %u",
            config, clock >> (br + shift), 1 << (br + shift),
            (SPI_MODE_GET(operation) & SPI_MODE_CPOL) ? 1 : 0,
            (SPI_MODE_GET(operation) & SPI_MODE_CPHA) ? 1 : 0,
            (SPI_MODE_GET(operation) & SPI_MODE_LOOP) ? 1 : 0,
            config->peripheral);

    return (0);
}

static int spi_stm32_release(struct device const* dev, struct spi_config const* config) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct spi_stm32_data* data = dev->data;
    const struct spi_stm32_config* cfg = dev->config;

    spi_context_unlock_unconditionally(&data->ctx);
    ll_disable_spi(cfg->spi);

    return (0);
}

#ifndef CONFIG_SPI_RTIO
static int32_t spi_stm32_count_bufset_frames(struct spi_config const* config,
                                             struct spi_buf_set const* bufs) {
    if (bufs == NULL) {
        return (0);
    }

    uint32_t num_bytes = 0;
    size_t count = bufs->count;
    struct spi_buf const* buffers = bufs->buffers;

    for (size_t i = 0; i < count; i++) {
        num_bytes += buffers[i].len;
    }

    size_t dfs = bits2bytes(config->operation);

    if ((num_bytes % dfs) != 0) {
        return (-EINVAL);
    }

    int frames = (num_bytes / dfs);

    return (frames);
}
#endif /* CONFIG_SPI_RTIO */

static int32_t spi_stm32_set_transfer_size(struct device const* dev,
                                           struct spi_config const* config,
                                           struct spi_buf_set const* tx_bufs,
                                           struct spi_buf_set const* rx_bufs) {
    struct spi_stm32_data* data = dev->data;
    const struct spi_stm32_config* cfg = dev->config;
    SPI_TypeDef* spi = cfg->spi;
    uint32_t transfer_dir = ll_get_transfer_direction(spi);
    int32_t tx_frames;
    int32_t rx_frames;

    #ifdef CONFIG_SPI_RTIO
    if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
        tx_frames = spi_context_longest_current_buf(&data->ctx);
        rx_frames = tx_frames;
    }
    else {
        tx_frames = data->ctx.tx.len;
        rx_frames = data->ctx.rx.len;
    }
    #else /* CONFIG_SPI_RTIO */
    tx_frames = spi_stm32_count_bufset_frames(config, tx_bufs);
    rx_frames = spi_stm32_count_bufset_frames(config, rx_bufs);

    if (tx_frames < 0) {
        return (tx_frames);
    }

    if (rx_frames < 0) {
        return (rx_frames);
    }

    if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
        uint32_t frames = MAX(tx_frames, rx_frames);

        tx_frames = frames;
        rx_frames = frames;
    }
    #endif /* CONFIG_SPI_RTIO */

    #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
    if (!IS_ENABLED(CONFIG_SPI_RTIO) ||
        (SPI_OP_MODE_GET(config->operation) == SPI_OP_MODE_CONTROLLER)) {
        uint32_t frames = (transfer_dir != STM32_SPI_HALF_DUPLEX_RX) ? tx_frames : rx_frames;

        if (frames <= cfg->fifo_max_transfer_size) {
            if (LL_SPI_IsEnabled(spi)) {
                /* SPI needs to be disabled to set the transfer size */
                ll_disable_spi(spi);
            }

            ll_set_transfer_size(spi, (uint32_t)frames);
        }
        else {
            LOG_INF("Buffer size exceeds maximal supported value. "
                    "Falling back to non-FIFO mode. "
                    "This may result in performance degradation.");

            if ((ll_get_transfer_size(spi) != 0U) || (data->fifo_threshold != 1)) {
                if (LL_SPI_IsEnabled(spi)) {
                    /* SPI needs to be disabled to set the transfer size */
                    ll_disable_spi(spi);
                }

                /* Set transfer size to 0 and set the FIFO threshold to 1 frame */
                ll_set_transfer_size(spi, 0U);
                data->fifo_threshold = 1;
                LL_SPI_SetFIFOThreshold(spi, table_fifo_threshold[0]);
            }
        }
    }
    #endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) */

    data->tx_len = tx_frames;
    data->rx_len = rx_frames;

    return (0);
}

#if !defined(CONFIG_SPI_RTIO)
/* STPM3X's specific function */
bool spi_stpm3x_is_active(struct spi_dt_spec const* spec) {
    struct spi_stm32_data const* data = spec->bus->data;
    HAL_SPI_StateTypeDef State = data->State;

    switch (State) {
        case HAL_SPI_STATE_RESET :
        case HAL_SPI_STATE_READY :
        case HAL_SPI_STATE_ERROR :
            return (false);

        default :
            return (true);
    }
}

#if DT_HAS_COMPAT_STATUS_OKAY(st_stpm3x_spi)
BUILD_ASSERT(IS_ENABLED(CONFIG_SPI_ASYNC), "STPM3X SPI requires CONFIG_SPI_ASYNC");
BUILD_ASSERT(IS_ENABLED(CONFIG_SPI_EXTENDED_MODES),
             "STPM3X SPI requires CONFIG_SPI_EXTENDED_MODES");

/**
 * @brief Start a 4-byte STPM3X full-duplex transfer; completion is reported through the
 *        callback registered with spi_stpm3x_init().
 *
 * Design contract: this path bypasses the spi_context lock, so the caller must guarantee
 * - exactly one task uses the SPI instance (no other spi_transceive() or STPM3X call on it),
 * - no new transfer is started until the previous one completed (callback or
 *   spi_stpm3x_is_active() returned false),
 * - it is called from thread context after spi_stpm3x_init(), with tx[] holding 4 bytes
 *   and rx[] room for 4 bytes, both valid until completion.
 *
 * @param[in]  spec SPI device tree specification
 * @param[in]  tx   4 bytes to transmit
 * @param[out] rx   4 bytes received
 * @return 0 (the transfer is always started)
 */
int spi_stpm3x_transceive_dt(struct spi_dt_spec const* spec,
                             uint8_t const tx[],
                             uint8_t rx[]) {
    struct spi_stm32_config const* cfg = spec->bus->config;
    struct spi_stm32_data* data = spec->bus->data;
    struct spi_context* ctx = &data->ctx;
    SPI_TypeDef* spi = cfg->spi;

    // Register the thunking handler
    IRQn_Type irq_n = cfg->irq_line;

    // Enable the interrupt
    NVIC_DisableIRQ(irq_n);
    NVIC_ClearPendingIRQ(irq_n);
    NVIC_EnableIRQ(irq_n);

    // Flush FIFO
    #if defined(SPI_FLAG_FRLVL)             // STM32F0 STM32F3 STM32F7 STM32L4
    LL_SPIEx_FlushRxFifo(spi);
    #endif

    // Set the function for IT treatment
    // @note already set in _spi_init_direct with HAL_SPI_Set_TxISR_Rx_ISR_8BIT
    data->ErrorCode = HAL_SPI_ERROR_NONE;
    data->State     = HAL_SPI_STATE_BUSY_TX_RX;

    ctx->rx_buf = rx;
    ctx->rx.len = 0U;
    ctx->tx.len = 0U;

    // Set the number of data at current transfer
    MODIFY_REG(spi->CR2, SPI_CR2_TSIZE, 4U);

    /* Enable SPI peripheral */
    LL_SPI_Enable(spi);

    __IO uint8_t* ptxdr_8bits = (__IO uint8_t*)(&(spi->TXDR));

    // Transmit data in 8 Bit mode and put in TxFIFO
    *ptxdr_8bits = tx[0];
    *ptxdr_8bits = tx[1];
    *ptxdr_8bits = tx[2];
    *ptxdr_8bits = tx[3];

    // Enable EOT, RXP, DXP, UDR, OVR, FRE, MODF and TSERF interrupts
    // No TXP since we already put all of data into TxFIFO
    LL_SPI_EnableIT(spi, (SPI_IT_EOT | SPI_IT_RXP  |
                          SPI_IT_DXP | SPI_IT_UDR  | SPI_IT_OVR |
                          SPI_IT_FRE | SPI_IT_MODF | SPI_IT_TSERF));

    // Master transfer start
    SET_BIT(spi->CR1, SPI_CR1_CSTART);

    return (0);
}

/**
 * @brief SPI STPM3X specific initialization
 * @param[in] spec SPI device tree specification
 * @param[in] cb   Callback function
 * @param[in] userdata Callback user data
 * @return 0 on success, negative error code on failure
 */
int spi_stpm3x_init(struct spi_dt_spec const* spec,
                    spi_callback_t cb,
                    void* userdata) {
    struct spi_stm32_data* data = spec->bus->data;
    int ret;

    ret = spi_stm32_configure(spec->bus, &spec->config, false, false);
    if (ret == 0) {
        data->State = HAL_SPI_STATE_READY;
        data->ctx.callback = cb;
        data->ctx.callback_data = userdata;
    }

    return (ret);
}
#endif /* DT_HAS_COMPAT_STATUS_OKAY(st_stpm3x_spi) */
#endif /* !CONFIG_SPI_RTIO */

#if defined(CONFIG_SPI_STM32_DMA)
#if !defined(CONFIG_SPI_RTIO)

#define SPI_STM32_DMA_TIMEOUT_MIN_MS        1000U

/* Clocks per frame on the wire, idle clocks between frames (midi-clock) included */
static inline uint32_t spi_stm32_frame_clocks(struct device const* dev,
                                              struct spi_config const* config) {
    uint32_t clocks = SPI_WORD_SIZE_GET(config->operation);

    #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
    const struct spi_stm32_config* cfg = dev->config;

    clocks += cfg->midi_clocks;
    #else
    ARG_UNUSED(dev);
    #endif /* st_stm32h7_spi */

    return (clocks);
}

/* Longest time on the wire, in ms, whose timeout (plus the tolerance) still fits in K_MSEC() */
#define SPI_STM32_DMA_WIRE_MS_MAX (INT32_MAX - CONFIG_SPI_COMPLETION_TIMEOUT_TOLERANCE)

/*
 * Count at half the requested SCK: the prescaler gives an SCK above half of it, unless the
 * requested SCK is above the fastest SCK. In 32 bits: the rate is rounded down to whole clocks
 * per ms (or the period up to whole ms), which only lengthens the timeout.
 */
static __noinline k_timeout_t spi_stm32_dma_timeout(struct spi_config const* config,
                                                    uint32_t frames, uint32_t frame_clocks) {
    const uint32_t half_freq = (config->frequency / 2U);
    uint32_t wire_ms;

    if (half_freq >= MSEC_PER_SEC) {
        uint32_t const clocks_per_ms = (half_freq / MSEC_PER_SEC);

        /* ceil(frames * frame_clocks / clocks_per_ms) without a product that overflows */
        uint32_t const whole = (frames / clocks_per_ms);
        uint32_t const part  = (frames % clocks_per_ms);

        /* part < clocks_per_ms, so wire_ms <= (whole + 1) * frame_clocks */
        if (whole >= SPI_STM32_DMA_WIRE_MS_MAX / frame_clocks) {
            return K_MSEC(INT32_MAX);
        }

        wire_ms = ((whole * frame_clocks) + DIV_ROUND_UP(part * frame_clocks, clocks_per_ms));
    }
    else {
        uint32_t const ms_per_clock = DIV_ROUND_UP(MSEC_PER_SEC, MAX(half_freq, 1U));

        if (frames > SPI_STM32_DMA_WIRE_MS_MAX / ms_per_clock / frame_clocks) {
            return K_MSEC(INT32_MAX);
        }

        wire_ms = (frames * frame_clocks * ms_per_clock);
    }

    return K_MSEC(MAX(wire_ms + CONFIG_SPI_COMPLETION_TIMEOUT_TOLERANCE,
                      SPI_STM32_DMA_TIMEOUT_MIN_MS));
}

/*
 * At most 0.5 s on the wire at half the requested SCK and at most 0.5 s of tolerance: the 1 s
 * minimum. spi_stm32_dma_timeout() stays out of line, off the path of short transfers.
 */
static inline k_timeout_t spi_stm32_dma_wait_timeout(struct device const* dev) {
    struct spi_stm32_data* data = dev->data;
    struct spi_config const* config = data->ctx.config;
    uint32_t const frames = MAX(data->tx_len, data->rx_len);
    uint32_t const frame_clocks = spi_stm32_frame_clocks(dev, config);

    if ((CONFIG_SPI_COMPLETION_TIMEOUT_TOLERANCE <= 500) &&
        (frames <= (config->frequency / 4U) / frame_clocks)) {
        return K_MSEC(SPI_STM32_DMA_TIMEOUT_MIN_MS);
    }

    return spi_stm32_dma_timeout(config, frames, frame_clocks);
}

static int wait_dma_rx_tx_done(struct device const* dev) {
    struct spi_stm32_data* data = dev->data;
    int ret;
    k_timeout_t timeout;

    /*
     * In peripheral mode we do not know when the transaction will start. Hence,
     * it doesn't make sense to have timeout in this case.
     */
    if (IS_ENABLED(CONFIG_SPI_PERIPHERAL) &&
        spi_context_is_peripheral(&data->ctx)) {
        timeout = K_FOREVER;
    }
    else {
        timeout = spi_stm32_dma_wait_timeout(dev);
    }

    #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
    /* One deadline for the whole transfer, however often the thread is woken */
    const k_timepoint_t end = sys_timepoint_calc(timeout);
    #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */

    while (1) {
        #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
        ret = k_sem_take(&data->status_sem, sys_timepoint_timeout(end));
        #else
        ret = k_sem_take(&data->status_sem, timeout);
        #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */

        if (ret != 0) {
            if (IS_ENABLED(CONFIG_SPI_STM32_DMA_CACHED_MEMORY)) {
                /*
                 * Without the error interrupt an overrun only shows up as this
                 * timeout
                 */
                const struct spi_stm32_config* cfg = dev->config;
                int err = spi_stm32_get_err(cfg->spi);

                if (err != 0) {
                    return (err);
                }

                LOG_ERR("SPI DMA transfer timed out");
            }

            #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
            /* k_sem_take() says -EBUSY for the K_NO_WAIT of a passed deadline */
            return (-EAGAIN);
            #else
            return (ret);
            #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */
        }

        if ((data->status_flags & SPI_STM32_DMA_ERROR_FLAG) != 0U) {
            return (-EIO);
        }

        #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
        if ((data->status_flags & SPI_STM32_DMA_SUSPEND_FLAG) != 0U) {
            const struct spi_stm32_config *scfg = dev->config;

            /* Handed over by spi_stm32_isr(): resume once the RX FIFO is drained */
            while (!spi_stm32_rx_fifo_drained(scfg->spi, 10U) &&
                   !sys_timepoint_expired(end)) {
                k_yield();
            }

            if (!LL_SPI_IsActiveFlag_RXP(scfg->spi)) {
                unsigned int key = irq_lock();

                data->status_flags &= ~SPI_STM32_DMA_SUSPEND_FLAG;
                LL_SPI_ClearFlag_SUSP(scfg->spi);
                LL_SPI_EnableIT_EOT(scfg->spi);
                irq_unlock(key);
            }
            /* Both DMAs may be done by now: status_sem (limit 1) merged their gives */
        }
        #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */

        if ((data->status_flags & SPI_STM32_DMA_DONE_FLAG) == SPI_STM32_DMA_DONE_FLAG) {
            return (0);
        }
    }

    return (ret);
}

#if defined(CONFIG_SPI_STM32_DMA_CACHED_MEMORY)
/* Check if a buffer of @bufs is in cached memory and not aligned on the cache line size */
static bool spi_stm32_buf_is_cached_unaligned(struct spi_buf_set const* bufs) {
    if (bufs == NULL) {
        return (false);
    }

    for (size_t i = 0; i < bufs->count; i++) {
        const uintptr_t buf = (uintptr_t)bufs->buffers[i].buf;
        const size_t len = bufs->buffers[i].len;

        if ((buf != 0U) && stm32_buf_is_cached(buf, len) &&
            !stm32_buf_is_cache_line_aligned(buf, len)) {
            return (true);
        }
    }

    return (false);
}
#elif defined(CONFIG_DCACHE)
static bool is_dummy_buffer(const struct spi_buf* buf) {
    return (buf->buf == NULL);
}

static bool spi_buf_set_in_nocache(struct spi_buf_set const* bufs) {
    size_t count;

    count = bufs->count;
    struct spi_buf const* buffers = bufs->buffers;
    for (size_t i = 0; i < count; i++) {
        struct spi_buf const* buf = &buffers[i];

        if (!is_dummy_buffer(buf) &&
            !stm32_buf_in_nocache((uintptr_t)buf->buf, buf->len)) {
            return (false);
        }
    }

    return (true);
}
#endif /* CONFIG_DCACHE */
#endif /* !CONFIG_SPI_RTIO */

#if defined(CONFIG_SPI_ASYNC) || defined(CONFIG_SPI_RTIO)
static void spi_stm32_dma_callback_async(const struct device* spi_dev, uint32_t channel, int status) {
    struct spi_stm32_data* data = spi_dev->data;
    struct spi_context* ctx = &data->ctx;
    struct spi_config const* config = data->ctx.owner;
    const struct spi_stm32_config* cfg = spi_dev->config;
    SPI_TypeDef* spi = cfg->spi;
    unsigned int key = irq_lock();
    int ret;
    __maybe_unused size_t dma_len;

    if (status < 0) {
        LOG_ERR("DMA callback error with channel %d.", channel);
        ret = -EIO;
        goto end;
    }

    if (ctx == NULL) {
        LOG_ERR("spi_context struct ptr is NULL");
        ret = -EINVAL;
        goto end;
    }

    ret = spi_stm32_get_err(spi);
    if (ret) {
        LOG_ERR("SPI error %d", ret);
        goto end;
    }

    if (config == NULL) {
        LOG_ERR("config struct ptr is NULL");
        ret = -EINVAL;
        goto end;
    }

    /* identify the origin of this callback */
    if (channel == data->dma_tx.channel) {
        /* this part of the transfer ends */
        if (status == DMA_STATUS_BLOCK) {
            LOG_DBG("DMA Tx block is done");
        }
        else if (status == DMA_STATUS_COMPLETE) {
            LOG_DBG("DMA Tx transfer is done");
        }

        /* Never wait for the TX FIFO here: SPE may still be clear */
        data->status_flags |= SPI_STM32_DMA_TX_DONE_FLAG;
    }
    else if (channel == data->dma_rx.channel) {
        /* this part of the transfer ends */
        if (status == DMA_STATUS_BLOCK) {
            LOG_DBG("DMA Rx block is done");
        }
        else if (status == DMA_STATUS_COMPLETE) {
            LOG_DBG("DMA Rx transfer is done");
        }

        spi_stm32_dma_rx_done(spi_dev, config);
        data->status_flags |= SPI_STM32_DMA_RX_DONE_FLAG;
    }
    else {
        LOG_ERR("DMA callback channel %d is not valid.", channel);
        ret = -EINVAL;
    }

    if ((data->status_flags & SPI_STM32_DMA_DONE_FLAG) == SPI_STM32_DMA_DONE_FLAG) {
        #ifndef CONFIG_SPI_RTIO
        dma_len = spi_context_max_continuous_chunk(&data->ctx);
        if (dma_len != 0U) {
            data->tx_len = data->ctx.tx.len;
            data->rx_len = data->ctx.rx.len;
            data->status_flags = 0U;

            ret = spi_dma_move_buffers(spi_dev, dma_len);
            if (ret != 0) {
                LOG_ERR("spi_dma_move_buffers err %d", ret);
                goto end;
            }

            ret = spi_dma_start(spi_dev, STM32_SPI_FULL_DUPLEX, false);
            if (ret != 0) {
                LOG_ERR("spi_dma_start err %d", ret);
                goto end;
            }

            goto unlock;
        }
        #endif /* !CONFIG_SPI_RTIO */
    }
    else {
        goto unlock;
    }

end :
    LOG_DBG("SPI DMA transfer has ended with status %d", ret);

    /* The Config. Reg. on some mcus is write un-protected when SPI is disabled */
    LL_SPI_DisableDMAReq_TX(spi);
    LL_SPI_DisableDMAReq_RX(spi);

    if (dma_stop(data->dma_rx.dma_dev, data->dma_rx.channel)) {
        LOG_ERR("Rx dma_stop failed");
    }

    if (dma_stop(data->dma_tx.dma_dev, data->dma_tx.channel)) {
        LOG_ERR("Tx dma_stop failed");
    }

    /* spi complete relies on SPI Status Reg which cannot be disabled */
    spi_stm32_complete(spi_dev, ret);

unlock :
    irq_unlock(key);
}
#endif /* CONFIG_SPI_ASYNC || CONFIG_SPI_RTIO */

#ifndef CONFIG_SPI_RTIO
/* This function is executed in the interrupt context */
static void spi_stm32_dma_callback_sync(const struct device* spi_dev, uint32_t channel, int status) {
    struct spi_stm32_data* data = spi_dev->data;

    if (status < 0) {
        LOG_ERR("DMA callback error with channel %d.", channel);
        data->status_flags |= SPI_STM32_DMA_ERROR_FLAG;
    }
    else {
        /* identify the origin of this callback */
        if (channel == data->dma_tx.channel) {
            /* this part of the transfer ends */
            data->status_flags |= SPI_STM32_DMA_TX_DONE_FLAG;
        }
        else if (channel == data->dma_rx.channel) {
            /* this part of the transfer ends */
            data->status_flags |= SPI_STM32_DMA_RX_DONE_FLAG;
        }
        else {
            LOG_ERR("DMA callback channel %d is not valid.", channel);
            data->status_flags |= SPI_STM32_DMA_ERROR_FLAG;
        }
    }

    k_sem_give(&data->status_sem);
}
#endif /* !CONFIG_SPI_RTIO */

__maybe_unused
static void spi_stm32_dma_callback(const struct device* dma_dev, void* arg, uint32_t channel, int status) {
    /* arg holds the SPI device
     * Passed in spi_stm32_dma_tx/rx_load()
     */
    const struct device* spi_dev = (const struct device*)arg;
    __maybe_unused struct spi_stm32_data* spi_data = spi_dev->data;

    ARG_UNUSED(dma_dev);

    #ifdef CONFIG_SPI_RTIO
    spi_stm32_dma_callback_async(spi_dev, channel, status);
    return;
    #else
    #ifdef CONFIG_SPI_ASYNC
    if (spi_data->ctx.asynchronous) {
        spi_stm32_dma_callback_async(spi_dev, channel, status);
        return;
    }
    #endif /* CONFIG_SPI_ASYNC */

    spi_stm32_dma_callback_sync(spi_dev, channel, status);
    #endif /* CONFIG_SPI_RTIO */
}

#if !defined(CONFIG_SPI_RTIO)
static int spi_stm32_ll_transceive_dma(struct device const* dev,
                                       struct spi_config const* config) {
    const struct spi_stm32_config* cfg = dev->config;
    struct spi_stm32_data* data = dev->data;
    struct spi_context* ctx = &data->ctx;
    SPI_TypeDef* spi = cfg->spi;
    struct dma_config* rx_cfg = &data->dma_rx.dma_cfg;
    struct dma_config* tx_cfg = &data->dma_tx.dma_cfg;
    uint32_t transfer_dir = ll_get_transfer_direction(spi);
    int ret;
    spi_operation_t operation = config->operation;
    size_t dfs = bits2bytes(operation);
    /*
     * Only the first chunk enables the SPI, asserts CS and issues CSTART.
     * This cannot be read from SPE, which SPI_HOLD_ON_CS leaves set
     * between transactions.
     */
    bool first_chunk = true;

    k_sem_reset(&data->status_sem);

    rx_cfg->source_data_size = rx_cfg->source_burst_length = dfs;
    rx_cfg->dest_data_size   = rx_cfg->dest_burst_length   = dfs;
    tx_cfg->source_data_size = tx_cfg->source_burst_length = dfs;
    tx_cfg->dest_data_size   = tx_cfg->dest_burst_length   = dfs;

    #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
    /*
     * Synchronous controller transfers only, where the ISR or the waiting thread releases the
     * suspend. Not below 8-bit frames: MASRX may clock out bits of the next frame (RM0456).
     */
    bool rx_auto_suspend = (SPI_OP_MODE_GET(operation) == SPI_OP_MODE_CONTROLLER) &&
                           (SPI_WORD_SIZE_GET(operation) >= 8U);

    #ifdef CONFIG_SPI_ASYNC
    rx_auto_suspend = rx_auto_suspend && !data->ctx.asynchronous;
    #endif /* CONFIG_SPI_ASYNC */

    if (rx_auto_suspend) {
        LL_SPI_EnableMasterRxAutoSuspend(spi);
    }
    #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */

    /* Set request before enabling (otherwise SPI CFG1 reg may be write protected) */
    spi_dma_enable_requests(spi);

    do {
        data->status_flags = 0;

        if (transfer_dir == STM32_SPI_FULL_DUPLEX) {
            data->tx_len = data->rx_len = spi_context_max_continuous_chunk(ctx);
            ret = spi_dma_move_buffers(dev, data->tx_len);
        }
        else if (transfer_dir == STM32_SPI_HALF_DUPLEX_TX) {
            data->tx_len = ctx->tx.len;
            ret = spi_dma_move_tx_buffers(dev, data->tx_len);
        }
        else {
            data->rx_len = ctx->rx.len;
            ret = spi_dma_move_rx_buffers(dev, data->rx_len);
        }

        if (ret != 0) {
            break;
        }

        ret = spi_dma_start(dev, transfer_dir, first_chunk);
        if (ret != 0) {
            break;
        }

        #if DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi)
        if (first_chunk && (SPI_OP_MODE_GET(operation) == SPI_OP_MODE_CONTROLLER)) {
            LL_SPI_StartMasterTransfer(spi);
        }
        #endif /* st_stm32h7_spi */
        first_chunk = false;

        #ifdef CONFIG_SPI_ASYNC
        if (ctx->asynchronous) {
            ret = spi_context_wait_for_completion(ctx);
            return (ret);
        }
        #endif /* CONFIG_SPI_ASYNC */

        if (IS_ENABLED(CONFIG_SPI_STM32_DMA_CACHED_MEMORY) &&
            IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
            /* An error flagged before this point fires as soon as it is enabled */
            ll_enable_int_errors(spi);
        }

        #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
        if (rx_auto_suspend) {
            /* Brings SUSP (and TXC) to spi_stm32_isr() to release a MASRX suspend */
            LL_SPI_EnableIT_EOT(spi);
        }
        #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */

        ret = wait_dma_rx_tx_done(dev);
        if (ret != 0) {
            break;
        }

        spi_stm32_dma_tx_done(dev);
        spi_stm32_dma_rx_done(dev, config);

        if ((transfer_dir == STM32_SPI_HALF_DUPLEX_TX) &&
            !spi_context_tx_on(ctx) &&
            spi_context_rx_on(ctx)) {
            ll_disable_spi(spi);
            ll_set_transfer_direction(spi, STM32_SPI_HALF_DUPLEX_RX);
            transfer_dir = STM32_SPI_HALF_DUPLEX_RX;
            LL_SPI_Enable(spi);

            if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) &&
                (SPI_OP_MODE_GET(operation) == SPI_OP_MODE_CONTROLLER)) {
                LL_SPI_StartMasterTransfer(spi);
            }
        }
    } while (spi_stm32_transfer_ongoing(data));

    /* spi complete relies on SPI Status Reg which cannot be disabled */
    spi_stm32_complete(dev, ret);

    #ifdef CONFIG_SPI_PERIPHERAL
    bool peripheral_hd_tx = spi_context_is_peripheral(ctx) &&
                            (operation & SPI_HALF_DUPLEX)  &&
                            (ll_get_transfer_direction(spi) == STM32_SPI_HALF_DUPLEX_TX);
    #else
    bool peripheral_hd_tx = false;
    #endif

    /* Keep SPE enabled for SPI_HOLD_ON_CS or Peripheral Half-Duplex TX */
    if (!peripheral_hd_tx && !(operation & SPI_HOLD_ON_CS)) {
        ll_disable_spi(spi);
    }

    /* The Config. Reg. on some mcus is write un-protected when SPI is disabled */
    ll_dma_disable_req_tx_rx(spi);

    #ifdef CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND
    LL_SPI_DisableMasterRxAutoSuspend(spi);
    #endif /* CONFIG_SPI_STM32_DMA_RX_AUTO_SUSPEND */

    int err;

    err = dma_stop(data->dma_rx.dma_dev, data->dma_rx.channel);
    if (err != 0) {
        LOG_DBG("Rx dma_stop failed with error %d", err);
    }

    err = dma_stop(data->dma_tx.dma_dev, data->dma_tx.channel);
    if (err != 0) {
        LOG_DBG("Tx dma_stop failed with error %d", err);
    }

    #ifdef CONFIG_SPI_PERIPHERAL
    if (spi_context_is_peripheral(ctx) && (ret == 0)) {
        ret = ctx->recv_frames;
    }
    #endif /* CONFIG_SPI_PERIPHERAL */

    return (ret);
}
#endif /* !CONFIG_SPI_RTIO */
#endif /* CONFIG_SPI_STM32_DMA */

static int spi_stm32_ll_transceive(struct device const* dev,
                                   struct spi_config const* config,
                                   struct spi_buf_set const* tx_bufs,
                                   struct spi_buf_set const* rx_bufs,
                                   bool asynchronous,
                                   spi_callback_t cb,
                                   void* userdata) {
    struct spi_stm32_data* data = dev->data;
    struct spi_context* ctx = &data->ctx;
    int ret;
    bool use_dma = false;
    const struct spi_stm32_config* cfg = dev->config;
    __maybe_unused SPI_TypeDef* spi = cfg->spi;

    #if defined(CONFIG_SPI_STM32_DMA)
    if ((SPI_OP_MODE_GET(config->operation) == SPI_OP_MODE_CONTROLLER) &&
        ((config->operation & SPI_HALF_DUPLEX) == 0U)) {
        /* DMA can only be used for full-duplex controller mode */
        use_dma = (data->dma_tx.dma_dev != NULL) && (data->dma_rx.dma_dev != NULL);
    }
    else {
        LOG_ERR("SPI DMA is only supported for full-duplex controller mode");
        return (-ENOTSUP);
    }
    #endif /* CONFIG_SPI_STM32_DMA */

    /* #CUSTOM@NDRS: keep this early return (as upstream does).
     * Without it, an async call with no buffers is never completed, so the
     * bus lock and the PM policy lock are never released.
     */
    if ((tx_bufs == NULL) && (rx_bufs == NULL)) {
        return (0);
    }

    #if defined(CONFIG_SPI_STM32_DMA_CACHED_MEMORY)
    /* Invalidating a shared cache line would discard the CPU's writes to its other data */
    if (use_dma && spi_stm32_buf_is_cached_unaligned(rx_bufs)) {
        LOG_WRN_ONCE("SPI DMA needs cached RX buffers whose start and length are "
                     "multiples of the data cache line size, falling back to %s mode",
                     IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT) ? "interrupt" : "polling");
        use_dma = false;
    }
    #elif defined(CONFIG_DCACHE) && defined(CONFIG_SPI_STM32_DMA) && !defined(CONFIG_SPI_RTIO)
    if (use_dma &&
        (((tx_bufs != NULL) && !spi_buf_set_in_nocache(tx_bufs)) ||
         ((rx_bufs != NULL) && !spi_buf_set_in_nocache(rx_bufs)))) {
        LOG_WRN_ONCE("SPI DMA transfers not supported on cached memory.");

        if (IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
            LOG_WRN_ONCE("Falling back to interrupt mode.");
        }
        else {
            LOG_WRN_ONCE("Falling back to polling mode.");
        }

        use_dma = false;
    }
    #endif /* CONFIG_DCACHE && CONFIG_SPI_STM32_DMA && !CONFIG_SPI_RTIO */

    if (asynchronous && !IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT) && !use_dma) {
        LOG_ERR("Asynchronous transfer needs interrupts or DMA");
        return (-ENOTSUP);
    }

    spi_context_lock(&data->ctx, asynchronous, cb, userdata, config);

    spi_stm32_pm_policy_state_lock_get(dev);

    #ifdef CONFIG_SPI_RTIO
    ret = spi_rtio_transceive(data->rtio_ctx, config, tx_bufs, rx_bufs);
    #else /* CONFIG_SPI_RTIO */
    ret = spi_stm32_configure(dev, config, (tx_bufs != NULL), (rx_bufs != NULL));
    if (ret != 0) {
        goto end;
    }

    /* Set buffers info */
    spi_context_buffers_setup(ctx, tx_bufs, rx_bufs, bits2bytes(config->operation));

    if (!spi_stm32_transfer_ongoing(data)) {
        if (config->operation & SPI_HOLD_ON_CS) {
            spi_stm32_cs_control(dev, true);
        }
        goto end;
    }

    /* Flush RX buffer */
    while (ll_rx_is_not_empty(spi)) {
        (void) LL_SPI_ReceiveData8(spi);
    }
    LL_SPI_ClearFlag_OVR(spi);

    #ifdef CONFIG_SPI_STM32_DMA
    if (use_dma) {
        /* Make sure DXP and EOT interrupts are disabled before starting the transfer */
        ll_disable_int_eot_dxp(spi);

        ret = spi_stm32_ll_transceive_dma(dev, config);
        goto end;
    }
    #endif /* CONFIG_SPI_STM32_DMA */

    ret = spi_stm32_set_transfer_size(dev, config, tx_bufs, rx_bufs);
    if (ret != 0) {
        goto end;
    }

    spi_stm32_msg_start(dev, (rx_bufs == NULL));

    if (IS_ENABLED(CONFIG_SPI_STM32_INTERRUPT)) {
        do {
            ret = spi_context_wait_for_completion(ctx);
        } while ((ret == 0) && spi_stm32_transfer_ongoing(data) && !asynchronous);
    }
    else {
        uint32_t dir = ll_get_transfer_direction(spi);
        uint32_t mode = LL_SPI_GetMode(spi);

        while ((ret == 0) && spi_stm32_transfer_ongoing(data)) {
                ret = spi_stm32_shift_frames(spi, data);

            if ((ret == 0) &&
                (((dir == STM32_SPI_HALF_DUPLEX_TX) && (mode == LL_SPI_MODE_MASTER) &&
                  (data->tx_len == 0) && spi_context_rx_on(&data->ctx)) ||
                 ((dir == STM32_SPI_HALF_DUPLEX_RX) && (mode == LL_SPI_MODE_SLAVE) &&
                  (data->rx_len == 0) && spi_context_tx_on(&data->ctx)))) {
                /* First half-duplex phase done: spi_stm32_complete() waits for
                 * the transfer to finish then switches direction, reusing the
                 * same completion path as interrupt mode.
                 */
                spi_stm32_complete(dev, ret);
                dir = ll_get_transfer_direction(spi);
            }
        }

        spi_stm32_complete(dev, ret);
    }

end :
    #endif /* CONFIG_SPI_RTIO */

    if ((ret != 0) || !asynchronous || IS_ENABLED(CONFIG_SPI_RTIO)) {
        spi_stm32_pm_policy_state_lock_put(dev);
    }

    #ifdef CONFIG_SPI_PERIPHERAL
    if (spi_context_is_peripheral(&data->ctx) && (ret == 0)) {
        ret = data->ctx.recv_frames;
    }
    #endif /* CONFIG_SPI_PERIPHERAL */

    spi_context_release(&data->ctx, ret);

    return (ret);
}

static int spi_stm32_transceive_sync(struct device const* dev,
                                     struct spi_config const* config,
                                     struct spi_buf_set const* tx_bufs,
                                     struct spi_buf_set const* rx_bufs) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    int ret;

    ret = spi_stm32_ll_transceive(dev, config, tx_bufs, rx_bufs,
                                  false, NULL, NULL);

    return (ret);
}

#ifdef CONFIG_SPI_ASYNC
static int spi_stm32_transceive_async(struct device const* dev,
                                      struct spi_config const* config,
                                      struct spi_buf_set const* tx_bufs,
                                      struct spi_buf_set const* rx_bufs,
                                      spi_callback_t cb,
                                      void* userdata) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    int ret;

    ret = spi_stm32_ll_transceive(dev, config, tx_bufs, rx_bufs,
                                  true, cb, userdata);

    return (ret);
}
#endif /* CONFIG_SPI_ASYNC */

static DEVICE_API(spi, spi_stm32_driver_api) = {
    .transceive = spi_stm32_transceive_sync,
    #ifdef CONFIG_SPI_ASYNC
    .transceive_async = spi_stm32_transceive_async,
    #endif
    #ifdef CONFIG_SPI_RTIO
    .iodev_submit = spi_stm32_iodev_submit,
    #endif
    .release = spi_stm32_release,
};

static int spi_stm32_pinctrl_apply(struct device const* dev, uint8_t id) {
    const struct spi_stm32_config* config = dev->config;
    int ret;

    if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32_spi_subghz) &&
        config->is_subghzspi) {
        /*
         * Skip call to pinctrl_apply_state() for SUBGHZSPI.
         * The function would error out because that node
         * lacks pinctrl, but this is known and expected.
         */
        return (0);
    }

    /* Move pins to requested state */
    ret = pinctrl_apply_state(config->pcfg, id);
    if ((id == PINCTRL_STATE_SLEEP) && (ret == -ENOENT)) {
        /* Sleep state is optional */
        ret = 0;
    }

    return (ret);
}

static int spi_stm32_pm_action(struct device const* dev, enum pm_device_action action) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    __maybe_unused struct spi_stm32_data* data = dev->data;
    const struct spi_stm32_config* config = dev->config;
    const struct device* const clk = DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE);
    int ret;

    switch (action) {
        case PM_DEVICE_ACTION_RESUME :
            /* Configure pins for active mode */
            ret = spi_stm32_pinctrl_apply(dev, PINCTRL_STATE_DEFAULT);
            if (ret < 0) {
                return (ret);
            }

            /* Enable clock */
            ret = clock_control_on(clk, (clock_control_subsys_t)&config->pclken[0]);
            if (ret != 0) {
                LOG_ERR("Could not enable SPI clock");
                return (ret);
            }

            /* @warning critical part the peripheral keeps always control of all associated GPIOs
             * When SPI master has to be disabled temporary for a specific configuration reason (e.g. CRC
             * reset, CPHA or HDDIR change) setting this bit prevents any glitches on the associated
             * outputs configured at alternate function mode by keeping them forced at state corresponding
             * the current SPI configuration. Only done when requested by st,gpio-control,
             * consistent with spi_stm32_configure().
             */
            if (DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi) && config->gpio_control) {
                LL_SPI_EnableGPIOControl(config->spi);          /* #CUSTOM@NDRS */
            }

            /* (re-)init SPI context and all CS configuration */
            ret = spi_context_cs_configure_all(&data->ctx);
            if (ret < 0) {
                return (ret);
            }
            break;

        case PM_DEVICE_ACTION_SUSPEND :
            /* Stop device clock. */
            ret = clock_control_off(clk, (clock_control_subsys_t)&config->pclken[0]);
            if (ret != 0) {
                LOG_ERR("Could not disable SPI clock");
                return (ret);
            }

            /* Configure pins for sleep mode */
            ret = spi_stm32_pinctrl_apply(dev, PINCTRL_STATE_SLEEP);
            return (ret);

        case PM_DEVICE_ACTION_TURN_ON :
            /* Configure pins for sleep mode */
            ret = spi_stm32_pinctrl_apply(dev, PINCTRL_STATE_SLEEP);
            return (ret);

        case PM_DEVICE_ACTION_TURN_OFF :
            break;

        default :
            return (-ENOTSUP);
    }

    return (0);
}

static int spi_stm32_init(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct spi_stm32_data* data = dev->data;
    const struct spi_stm32_config* cfg = dev->config;
    int ret;

    if (IS_ENABLED(STM32_SPI_DOMAIN_CLOCK_SUPPORT) && (cfg->pclk_len > 1)) {
        ret = clock_control_configure(DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE),
                                      (clock_control_subsys_t)&cfg->pclken[1],
                                      NULL);
        if (ret < 0) {
            LOG_ERR("Could not select SPI domain clock");
            return (ret);
        }
    }

    /* For easier access during operation, cache the overrun character in the
     * runtime data structure, replicated to every byte so that packed 16/32-bit
     * FIFO writes and DMA dummy reads shift out ORC for each frame.
     */
    data->orc = (cfg->orc & 0xFFU) * 0x01010101U;

    #if defined(CONFIG_SPI_STM32_INTERRUPT)
    cfg->irq_config(dev);
    #endif /* CONFIG_SPI_STM32_INTERRUPT */

    #ifdef CONFIG_SPI_STM32_DMA
    if ((data->dma_rx.dma_dev != NULL) && !device_is_ready(data->dma_rx.dma_dev)) {
        LOG_ERR("%s device not ready", data->dma_rx.dma_dev->name);
        return (-ENODEV);
    }

    if ((data->dma_tx.dma_dev != NULL) && !device_is_ready(data->dma_tx.dma_dev)) {
        LOG_ERR("%s device not ready", data->dma_tx.dma_dev->name);
        return (-ENODEV);
    }

    LOG_DBG("SPI with DMA transfer");

    #endif /* CONFIG_SPI_STM32_DMA */

    #ifdef CONFIG_SPI_RTIO
    spi_rtio_init(data->rtio_ctx, dev);
    #endif /* CONFIG_SPI_RTIO */

    spi_context_unlock_unconditionally(&data->ctx);

    ret = pm_device_driver_init(dev, spi_stm32_pm_action);

    return (ret);
}

#if defined(CONFIG_SPI_STM32_INTERRUPT)
#define STM32_SPI_IRQ_CONNECT(id)                   \
    COND_CODE_1(DT_INST_PROP_OR(id, stpm3x_isr, 0), \
        (IRQ_CONNECT(DT_INST_IRQN(id),              \
                     DT_INST_IRQ(id, priority),     \
                     spi_stpm3x_isr,                \
                     DEVICE_DT_INST_GET(id), 0)),   \
        (IRQ_CONNECT(DT_INST_IRQN(id),              \
                     DT_INST_IRQ(id, priority),     \
                     spi_stm32_isr,                 \
                     DEVICE_DT_INST_GET(id), 0))    \
    )

#define STM32_SPI_IRQ_HANDLER_DECL(id)      \
    static void spi_stm32_irq_config_func_##id(struct device const* dev)

#define STM32_SPI_IRQ_HANDLER_FUNC(id)      \
    .irq_config = spi_stm32_irq_config_func_##id, \
    .irq_line = DT_INST_IRQN(id),

#define STM32_SPI_IRQ_HANDLER(id)           \
    static void spi_stm32_irq_config_func_##id(struct device const* dev) { \
        STM32_SPI_IRQ_CONNECT(id);          \
        irq_enable(DT_INST_IRQN(id));       \
    }

#else
#define STM32_SPI_IRQ_CONNECT(id)
#define STM32_SPI_IRQ_HANDLER_DECL(id)
#define STM32_SPI_IRQ_HANDLER_FUNC(id)
#define STM32_SPI_IRQ_HANDLER(id)
#endif /* CONFIG_SPI_STM32_INTERRUPT */

#define SPI_DMA_CHANNEL_INIT(index, dir, src_dev, dest_dev)             \
    .dma_dev = DEVICE_DT_GET(STM32_DT_INST_DMA_CTLR(index, dir)),       \
    .channel = DT_INST_DMAS_CELL_BY_NAME(index, dir, channel),          \
    .dma_cfg = {                                                        \
        .dma_slot = STM32_DT_INST_DMA_SLOT(index, dir),                 \
        .channel_direction = src_dev##_TO_##dest_dev,                   \
        .source_data_size = STM32_DMA_CONFIG_##src_dev##_DATA_SIZE(     \
            STM32_DT_INST_DMA_CHANNEL_CONFIG(index, dir)),              \
        .dest_data_size = STM32_DMA_CONFIG_##dest_dev##_DATA_SIZE(      \
            STM32_DT_INST_DMA_CHANNEL_CONFIG(index, dir)),              \
        /* use single transfers (burst length = data size) */           \
        .source_burst_length = STM32_DMA_CONFIG_##src_dev##_DATA_SIZE(  \
            STM32_DT_INST_DMA_CHANNEL_CONFIG(index, dir)),              \
        .dest_burst_length = STM32_DMA_CONFIG_##dest_dev##_DATA_SIZE(   \
            STM32_DT_INST_DMA_CHANNEL_CONFIG(index, dir)),              \
        .channel_priority = STM32_DMA_CONFIG_PRIORITY(                  \
            STM32_DT_INST_DMA_CHANNEL_CONFIG(index, dir)),              \
        .dma_callback = spi_stm32_dma_callback,                         \
        .block_count  = 2,                                              \
    },                                                                  \
    .src_addr_increment = STM32_DMA_ADDR_INC_##src_dev,                 \
    .dst_addr_increment = STM32_DMA_ADDR_INC_##dest_dev,                \
    .fifo_threshold = STM32_DMA_FEATURES_FIFO_THRESHOLD(                \
        STM32_DT_INST_DMA_FEATURES(index, dir)),                        \

#ifdef CONFIG_SPI_STM32_DMA
#define SPI_DMA_CHANNEL(id, dir, src, dest) \
    .dma_##dir = {                          \
        COND_CODE_1(DT_INST_DMAS_HAS_NAME(id, dir), \
                    (SPI_DMA_CHANNEL_INIT(id, dir, src, dest)), \
                    (NULL))                 \
    },

#define SPI_DMA_STATUS_SEM(id)              \
    .status_sem = Z_SEM_INITIALIZER(spi_stm32_dev_data_##id.status_sem, 0, 1),

#define SPI_DMA_TX_FILL_DEFINE(id)          \
    static struct spi_stm32_tx_fill spi_stm32_tx_fill_##id __nocache;

#define SPI_DMA_TX_FILL_INIT(id)            \
    .tx_fill = &spi_stm32_tx_fill_##id.word,
#else
#define SPI_DMA_CHANNEL(id, dir, src, dest)
#define SPI_DMA_STATUS_SEM(id)
#define SPI_DMA_TX_FILL_DEFINE(id)
#define SPI_DMA_TX_FILL_INIT(id)
#endif /* CONFIG_SPI_STM32_DMA */

#define SPI_STM32_CHECK_FIFO(id)                                \
    IF_ENABLED(DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi),       \
        (BUILD_ASSERT(DT_INST_PROP(id, st_fifo_threshold) <= DT_INST_PROP(id, fifo_size), \
                      "FIFO threshold should be less than or equal to FIFO size.")))

/* clang-format off */
#define STM32_SPI_INIT(id)                                      \
    SPI_STM32_CHECK_FIFO(id);                                   \
                                                                \
    STM32_SPI_IRQ_HANDLER_DECL(id);                             \
                                                                \
    PINCTRL_DT_INST_DEFINE(id);                                 \
                                                                \
    static const struct stm32_pclken pclken_##id[] =            \
                              STM32_DT_INST_CLOCKS(id);         \
                                                                \
    static struct spi_stm32_config DT_CONST spi_stm32_cfg_##id = { \
        .spi      = (SPI_TypeDef*)DT_INST_REG_ADDR(id),         \
        .pcfg     = PINCTRL_DT_INST_DEV_CONFIG_GET(id),         \
        .pclken   = pclken_##id,                                \
        .pclk_len = DT_INST_NUM_CLOCKS(id),                     \
        .orc      = DT_INST_PROP_OR(id, overrun_character, 0),  \
        .datawidth = CONCAT(STM32_SPI_DATA_WIDTH_,              \
            DT_INST_STRING_UPPER_TOKEN(id, st_spi_data_width)), \
        .ioswp    = DT_INST_PROP(id, ioswp),                    \
        STM32_SPI_IRQ_HANDLER_FUNC(id)                          \
        IF_ENABLED(DT_INST_NODE_HAS_COMPAT(id, st_stm32_spi_subghz), \
                   (.is_subghzspi = true,))                     \
        IF_ENABLED(DT_HAS_COMPAT_STATUS_OKAY(st_stm32h7_spi), ( \
            .gpio_control = DT_INST_PROP(id, st_gpio_control),  \
            .midi_clocks  = DT_INST_PROP(id, midi_clock),       \
            .mssi_clocks  = DT_INST_PROP(id, mssi_clock),       \
            .fifo_size    = DT_INST_PROP(id, fifo_size),        \
            .fifo_max_transfer_size = DT_INST_PROP(id, fifo_max_transfer_size), \
            .fifo_byte_threshold = DT_INST_PROP(id, st_fifo_threshold), \
        ))                                                      \
        .soft_nss = DT_INST_PROP(id, st_soft_nss),              \
    };                                                          \
                                                                \
    IF_ENABLED(CONFIG_SPI_RTIO,                                 \
        (SPI_RTIO_DEFINE(spi_stm32_rtio_##id,                   \
                         CONFIG_SPI_STM32_RTIO_SQ_SIZE,         \
                         CONFIG_SPI_STM32_RTIO_CQ_SIZE)))       \
                                                                \
    SPI_DMA_TX_FILL_DEFINE(id)                                  \
                                                                \
    static struct spi_stm32_data spi_stm32_dev_data_##id = {    \
        SPI_CONTEXT_INIT_LOCK(spi_stm32_dev_data_##id, ctx),    \
        SPI_CONTEXT_INIT_SYNC(spi_stm32_dev_data_##id, ctx),    \
        SPI_DMA_CHANNEL(id, rx, PERIPHERAL, MEMORY)             \
        SPI_DMA_CHANNEL(id, tx, MEMORY, PERIPHERAL)             \
        SPI_DMA_STATUS_SEM(id)                                  \
        SPI_DMA_TX_FILL_INIT(id)                                \
        SPI_CONTEXT_CS_GPIOS_INITIALIZE(DT_DRV_INST(id), ctx)   \
        IF_ENABLED(CONFIG_SPI_RTIO, (.rtio_ctx = &spi_stm32_rtio_##id,)) \
    };                                                          \
                                                                \
    PM_DEVICE_DT_INST_DEFINE(id, spi_stm32_pm_action);          \
                                                                \
    SPI_DEVICE_DT_INST_DEFINE(id, spi_stm32_init,               \
                              PM_DEVICE_DT_INST_GET(id),        \
                              &spi_stm32_dev_data_##id,         \
                              &spi_stm32_cfg_##id,              \
                              POST_KERNEL, CONFIG_SPI_INIT_PRIORITY, \
                              &spi_stm32_driver_api);           \
                                                                \
    STM32_SPI_IRQ_HANDLER(id)
/* clang-format on */

DT_INST_FOREACH_STATUS_OKAY(STM32_SPI_INIT)

#if (__GTEST == 1) /* #CUSTOM@NDRS */
#include "mcu_reg_stub.h"

#define STM32_SPI_CFG_REG_INIT(id)       \
    zephyr_gtest_spi_stm32_reg_init(DEVICE_DT_GET(DT_DRV_INST(id)), \
                                    &spi_stm32_dev_data_##id, &spi_stm32_cfg_##id);

static void zephyr_gtest_spi_stm32_reg_init(struct device const* dev,
                                            struct spi_stm32_data* data,
                                            struct spi_stm32_config* cfg) {
    uintptr_t base_addr = (uintptr_t)cfg->spi;
    int rc = 0;

    switch (base_addr) {
        case SPI1_BASE : {
            cfg->spi = (SPI_TypeDef*)ut_mcu_spi1_ptr;
            break;
        }

        case SPI2_BASE : {
            cfg->spi = (SPI_TypeDef*)ut_mcu_spi2_ptr;
            break;
        }

        case SPI3_BASE : {
            cfg->spi = (SPI_TypeDef*)ut_mcu_spi3_ptr;
            break;
        }

        #if defined(SPI4_BASE)
        case SPI4_BASE : {
            cfg->spi = (SPI_TypeDef*)ut_mcu_spi4_ptr;
            break;
        }
        #endif

        #if defined(SPI5_BASE)
        case SPI5_BASE : {
            cfg->spi = (SPI_TypeDef*)ut_mcu_spi5_ptr;
            break;
        }
        #endif

        #if defined(SPI6_BASE)
        case SPI6_BASE : {
            cfg->spi = (SPI_TypeDef*)ut_mcu_spi6_ptr;
            break;
        }
        #endif

        default : {
            rc = -EINVAL;
            break;
        }
    }

    if (rc == 0) {
        rc = dev->ops.init(dev);
        if (rc == 0) {
            dev->state->initialized = true;
            dev->state->init_res = 0U;
        }
    }
}

void zephyr_gtest_spi_stm32(void) {
    DT_INST_FOREACH_STATUS_OKAY(STM32_SPI_CFG_REG_INIT)
}

#endif /* (__GTEST == 1) */
