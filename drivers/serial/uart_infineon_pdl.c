/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 * Copyright (c) 2026 Linumiz
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @brief UART driver for Infineon CAT1 MCU family.
 *
 */

#define DT_DRV_COMPAT infineon_scb_uart

#include <string.h>
#include <zephyr/irq.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/pm/policy.h>
#include <zephyr/pm/pm.h>
#include <zephyr/kernel.h>
#include <stdint.h>
#include <stdbool.h>

#include <infineon_kconfig.h>
#include <cy_device_headers.h>
#include <cy_scb_uart.h>
#include <cy_gpio.h>
#include <cy_syslib.h>
#include <cy_sysint.h>
#include <cy_sysclk.h>

#include <zephyr/drivers/clock_control/clock_control_ifx_cat1.h>
#include <zephyr/drivers/clock_control/clock_control_ifx.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/dt-bindings/clock/ifx_clock_source_common.h>

#include <zephyr/logging/log.h>
#include <infineon_scb.h>
LOG_MODULE_REGISTER(uart_ifx, CONFIG_UART_LOG_LEVEL);

#define IFX_UART_OVERSAMPLE_MIN  8UL
#define IFX_UART_OVERSAMPLE_MAX 16UL
#define IFX_UART_MAX_BAUD_PERCENT_DIFFERENCE 10U
#define IFX_UART_DIV_FRAC_STEPS 32U /* The fraction of a 16.5 / 24.5 bit divider has 5 bits */

#if defined(CONFIG_SOC_FAMILY_INFINEON_PSOC4)
#define IFX_UART_RX_FIFO_TRIGGER_LEVEL 7
#define IFX_UART_TX_FIFO_TRIGGER_LEVEL 0
#else
#define IFX_UART_RX_FIFO_TRIGGER_LEVEL 63UL
#define IFX_UART_TX_FIFO_TRIGGER_LEVEL 63UL
#endif /* CONFIG_SOC_FAMILY_INFINEON_PSOC4 */

#define IFX_UART_RX_INT_MASK_NONE 0UL
#define IFX_UART_TX_INT_MASK_NONE 0UL

#define IFX_UART_RTS_RX_FIFO_LEVEL 63UL

#if defined(CONFIG_UART_ASYNC_API)
#include <zephyr/drivers/dma.h>
#include <cy_trigmux.h>

struct ifx_cat1_dma_stream_rx {
    const struct device* dma_dev;
    uint32_t dma_channel;
    struct dma_config dma_cfg;
    struct dma_block_config blk_cfg;
    uint8_t* buf;
    size_t buf_len;
    size_t offset;
    size_t counter;
    uint32_t timeout;
    size_t dma_transmitted_bytes;
    struct k_work_delayable timeout_work;
};

struct ifx_cat1_dma_stream_tx {
    const struct device* dma_dev;
    uint32_t dma_channel;
    struct dma_config dma_cfg;
    struct dma_block_config blk_cfg;
    uint8_t const* buf;
    size_t buf_len;
    size_t dma_transmitted_bytes;
    struct k_work_delayable timeout_work;
};

struct ifx_cat1_uart_async {
    struct device const* uart_dev;
    uart_callback_t cb;
    void* user_data;
    struct ifx_cat1_dma_stream_rx dma_rx;
    struct ifx_cat1_dma_stream_tx dma_tx;
    uint8_t* rx_next_buf;
    size_t rx_next_buf_len;
};

#define CURRENT_BUFFER 0
#define NEXT_BUFFER    1

#endif /* CONFIG_UART_ASYNC_API */

/* Runtime PM reference slots (bit indices in ifx_cat1_uart_data.pm_refs). */
enum ifx_cat1_uart_pm_ref {
    IFX_CAT1_UART_PM_REF_IRQ_TX,
    IFX_CAT1_UART_PM_REF_IRQ_RX,
    IFX_CAT1_UART_PM_REF_ASYNC_TX,
    IFX_CAT1_UART_PM_REF_ASYNC_RX,
    IFX_CAT1_UART_PM_REF_POLL_TX,
    IFX_CAT1_UART_PM_REF_COUNT
};

/* Data structure */
struct ifx_cat1_uart_data {
    struct uart_config cfg;
    struct ifx_cat1_resource_inst hw_resource;

    #if !defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
    struct ifx_cat1_clock clock;
    #endif /* !CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

    #if (defined(COMPONENT_CAT1B) || defined(COMPONENT_CAT1C) || defined(CONFIG_SOC_FAMILY_INFINEON_EDGE))
    uint8_t clock_peri_group;
    #endif

    #if CONFIG_UART_INTERRUPT_DRIVEN
    uart_irq_callback_user_data_t irq_cb;   /* Interrupt Callback */
    void* irq_cb_data;                      /* Interrupt Callback Arg */
    #endif

    bool cts_enabled;
    bool rts_enabled;
    /* Tracks whether the SCB block is powered; poll_in/out checks it so a
     * synchronous print never touches a PM-suspended, clock-gated block.
     */
    bool scb_powered;
    cy_stc_scb_uart_context_t context;
    cy_stc_scb_uart_config_t  scb_config;
    uint32_t baud_rate;

    #if defined(CONFIG_UART_ASYNC_API)
    struct ifx_cat1_uart_async async;
    #endif

    #if defined(CONFIG_PM_DEVICE_RUNTIME)
    /* One bit per transfer session (enum ifx_cat1_uart_pm_ref); set while
     * that session holds a runtime PM ref. Atomic keeps get/put race-free.
     */
    ATOMIC_DEFINE(pm_refs, IFX_CAT1_UART_PM_REF_COUNT);

    /* Runtime PM get/put nesting depth; poll_out reads it to keep a fault
     * print out of the PM spinlock. An ISR can nest, hence a count.
     */
    atomic_t pm_critical;
    #endif
};

/* Device config structure */
struct ifx_cat1_uart_config {
    const struct pinctrl_dev_config* pcfg;
    CySCB_Type* reg_addr;
    struct uart_config dt_cfg;
    uint16_t irq_num;
    uint8_t irq_priority;
    uint8_t scb_num;
    bool msb_first;                         /* #CUSTOM@NDRS: devicetree msb-first,
                                             * TX_CTRL and RX_CTRL MSB_FIRST
                                             */
    en_clk_dst_t clk_dst;

    #if CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2
    const struct device* clk_dev;
    struct ifx_clk_peri clk_info;
    #endif /* CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */
};

typedef void (*ifx_cat1_uart_event_callback_t)(void* callback_arg);

static uint8_t const data_bits_lut[] = {
    [UART_CFG_DATA_BITS_5] = 5, [UART_CFG_DATA_BITS_6] = 6, [UART_CFG_DATA_BITS_7] = 7,
    [UART_CFG_DATA_BITS_8] = 8, [UART_CFG_DATA_BITS_9] = 9,
};

static uint8_t const stop_bits_lut[] = {
    [UART_CFG_STOP_BITS_1] = CY_SCB_UART_STOP_BITS_1,
    [UART_CFG_STOP_BITS_2] = CY_SCB_UART_STOP_BITS_2,
};

#if defined(CONFIG_PM_DEVICE_RUNTIME)
/*
 * Take a runtime PM ref per transfer session so an idle UART can suspend. The
 * atomic per-slot bit makes get/put race-free between the opening thread and the
 * closing ISR/DMA callback; get() returns true only if it took the ref, so an
 * error unwind releases only what it acquired. block_power adds a TX power lock;
 * RX omits it to stay a DeepSleep wake source.
 */
static inline bool ifx_cat1_uart_pm_ref_get(struct device const* dev,
                                            enum ifx_cat1_uart_pm_ref ref, bool block_power) {
    struct ifx_cat1_uart_data* data = dev->data;
    bool took = false;
    int ret;

    /* A set bit means another session already holds this slot's ref. */
    if (atomic_test_and_set_bit(data->pm_refs, ref) == false) {
        /* Bracket the PM calls for poll_out; on failure clear the slot so the
         * matching put cannot underflow the usage count.
         */
        atomic_inc(&data->pm_critical);
        ret = pm_device_runtime_get(dev);

        if (ret == 0 && block_power) {
            pm_policy_device_power_lock_get(dev);
        }
        atomic_dec(&data->pm_critical);

        if (ret < 0) {
            atomic_clear_bit(data->pm_refs, ref);
        }
        else {
            took = true;
        }
    }

    return (took);
}

static inline void ifx_cat1_uart_pm_ref_put(struct device const* dev,
                                            enum ifx_cat1_uart_pm_ref ref, bool block_power) {
    struct ifx_cat1_uart_data* data = dev->data;
    unsigned int key;

    /* A clear bit means this slot holds no ref; nothing to release. */
    if (atomic_test_and_clear_bit(data->pm_refs, ref)) {
        atomic_inc(&data->pm_critical);
        if (block_power) {
            pm_policy_device_power_lock_put(dev);
        }

        /* PM_DEVICE_ISR_SAFE runs SUSPEND inline, and pm_action refuses it with
         * -EBUSY while the shifter drains, handing the usage count back. Park that
         * count in POLL_TX, which the TX-done IRQ SUSPEND just armed releases only
         * once drained; irq_lock keeps that IRQ out until the slot is taken. Re-take
         * the power lock unconditionally so the POLL_TX put stays balanced.
         * The synchronous put is ISR safe here and, unlike put_async, does not
         * depend on CONFIG_PM_DEVICE_RUNTIME_ASYNC.
         */
        key = irq_lock();
        if ((pm_device_runtime_put(dev) == -EBUSY) &&
            !atomic_test_and_set_bit(data->pm_refs, IFX_CAT1_UART_PM_REF_POLL_TX)) {
            pm_policy_device_power_lock_get(dev);
        }
        irq_unlock(key);

        atomic_dec(&data->pm_critical);
    }
}
#else
static inline bool ifx_cat1_uart_pm_ref_get(struct device const* dev, enum ifx_cat1_uart_pm_ref ref,
                                            bool block_power) {
    ARG_UNUSED(dev);
    ARG_UNUSED(ref);
    ARG_UNUSED(block_power);
    return (false);
}

static inline void ifx_cat1_uart_pm_ref_put(struct device const* dev, enum ifx_cat1_uart_pm_ref ref,
                                            bool block_power) {
    ARG_UNUSED(dev);
    ARG_UNUSED(ref);
    ARG_UNUSED(block_power);
}
#endif /* CONFIG_PM_DEVICE_RUNTIME */

static inline uint32_t convert_uart_parity_z_to_cy(uint32_t parity) {
    uint32_t cy_parity;

    switch (parity) {
        case UART_CFG_PARITY_ODD :
            cy_parity = CY_SCB_UART_PARITY_ODD;
            break;

        case UART_CFG_PARITY_EVEN :
            cy_parity = CY_SCB_UART_PARITY_EVEN;
            break;

        default :
            /* UART_CFG_PARITY_NONE and unsupported modes */
            cy_parity = CY_SCB_UART_PARITY_NONE;
            break;
    }

    return (cy_parity);
}

static inline uint32_t convert_uart_stop_bits_z_to_cy(uint32_t sb) {
    uint32_t cy_sb;

    if (sb <= UART_CFG_STOP_BITS_2) {
        cy_sb = stop_bits_lut[sb];
    }
    else {
        cy_sb = CY_SCB_UART_STOP_BITS_1;
        LOG_WRN("Invalid stop bits (%u), defaulting to 1 stop bit", sb);
    }

    return (cy_sb);
}

static inline uint32_t convert_uart_data_bits_z_to_cy(uint32_t db) {
    uint32_t cy_db;

    if (db <= UART_CFG_DATA_BITS_9) {
        cy_db = data_bits_lut[db];
    }
    else {
        cy_db = 1U;
        LOG_WRN("Invalid data bits (%u), defaulting to 1 bit", db);
    }

    return (cy_db);
}

static inline uint32_t ifx_uart_baud_diff(uint32_t actual, uint32_t baud) {
    return (actual > baud) ? (((actual - baud) * 100U) / baud)
                           : (((baud - actual) * 100U) / baud);
}

static inline uint32_t ifx_uart_divider(uint32_t freq, uint32_t baud, uint32_t oversample) {
    return (freq + ((baud * oversample) / 2U)) / (baud * oversample);
}

#if !defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
/* The oversample and divider that ifx_uart_baud_plan() chose, and the baud rate they give. */
struct ifx_uart_baud_plan {
    uint32_t oversample;
    uint32_t divider; /* integer part, 0 when no setting fits */
    uint32_t frac;    /* 1/32 steps, always 0 for an integer-only divider */
    uint32_t actual;
};

/*
 * Divider in 1/32 steps, rounded to nearest. An integer divider (and every 8 and 16 bit divider)
 * gives a multiple of 32, so both kinds share one representation.
 */
static uint32_t ifx_uart_div32(uint32_t freq, uint32_t baud, uint32_t oversample, bool frac) {
    uint64_t const den = (uint64_t)baud * oversample;
    uint32_t div32;

    if (frac) {
        div32 = (uint32_t)((((uint64_t)freq * IFX_UART_DIV_FRAC_STEPS) + (den / 2U)) / den);
    }
    else {
        div32 = ifx_uart_divider(freq, baud, oversample) * IFX_UART_DIV_FRAC_STEPS;
    }

    return (div32);
}

static uint32_t ifx_uart_baud_from_div32(uint32_t freq, uint32_t div32, uint32_t oversample) {
    uint32_t baud = 0U;

    if (div32 != 0U) {
        baud = (uint32_t)(((uint64_t)freq * IFX_UART_DIV_FRAC_STEPS) /
                          ((uint64_t)div32 * oversample));
    }

    return (baud);
}

/*
 * Worst-case displacement of a sample point, in ppm of a bit. The stop bit of a character is
 * sampled 9.5 bit times after the start edge, so:
 * - the baud rate error adds up: 9.5 x error;
 * - a divider with a fraction moves each edge by up to one source clock cycle, which is
 *   baud / freq of a bit. This does not add up from bit to bit.
 * A divider without a fraction has no such jitter. The error is compared in absolute terms: an
 * integer percentage rounds every sub-1% candidate to 0 and can leave a several-tenths-of-a-percent
 * error that causes intermittent framing errors on sustained transfers.
 */
static uint32_t ifx_uart_sample_error(uint32_t freq, uint32_t baud, uint32_t actual,
                                      uint32_t div32) {
    uint32_t const error = (actual > baud) ? (actual - baud) : (baud - actual);
    uint32_t score = (uint32_t)((9500000ULL * error) / baud);

    if ((div32 % IFX_UART_DIV_FRAC_STEPS) != 0U) {
        score += (uint32_t)(((uint64_t)baud * 1000000ULL) / freq);
    }

    return (score);
}

/*
 * Select the oversample factor and divider with the smallest sample point displacement. A 16.5 or
 * 24.5 bit divider is tried both as an integer and with its fraction, so a fraction is used only
 * where it lowers the displacement. The first candidate with the smallest score wins (the integer
 * one, then the smaller oversample).
 * plan->divider stays 0 when no candidate gives a divider of at least 1.
 */
static void ifx_uart_baud_plan(uint32_t freq, uint32_t baud, bool is_frac,
                               struct ifx_uart_baud_plan* plan) {
    uint32_t best_score = UINT32_MAX;

    plan->oversample = IFX_UART_OVERSAMPLE_MIN;
    plan->divider = 0U;
    plan->frac    = 0U;
    plan->actual  = 0U;

    for (uint32_t i = IFX_UART_OVERSAMPLE_MIN; i < (IFX_UART_OVERSAMPLE_MAX + 1); i++) {
        for (uint32_t k = 0U; k < (is_frac ? 2U : 1U); k++) {
            uint32_t const div32 = ifx_uart_div32(freq, baud, i, (k != 0U));
            uint32_t actual;
            uint32_t score;

            if (div32 < IFX_UART_DIV_FRAC_STEPS) {
                continue;
            }

            actual = ifx_uart_baud_from_div32(freq, div32, i);
            score = ifx_uart_sample_error(freq, baud, actual, div32);

            if (score < best_score) {
                best_score       = score;
                plan->oversample = i;
                plan->divider    = (div32 / IFX_UART_DIV_FRAC_STEPS);
                plan->frac       = (div32 % IFX_UART_DIV_FRAC_STEPS);
                plan->actual     = actual;
            }
        }
    }
}
#endif /* !CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

static inline uint32_t ifx_uart_mem_width(uint32_t data_width) {
    #if defined(CONFIG_UART_INFINEON_PDL_BYTE_WIDTH_ONLY)
    /* SCB v2 (M0S8) has no MEM_WIDTH field, byte-width only */
    ARG_UNUSED(data_width);
    return (0U);
    #elif defined(CONFIG_SOC_FAMILY_INFINEON_PSOC4)
    return (data_width <= CY_SCB_BYTE_WIDTH) ? CY_SCB_CTRL_MEM_WIDTH_BYTE
                                             : CY_SCB_CTRL_MEM_WIDTH_HALFWORD;
    #else
    return (data_width <= CY_SCB_BYTE_WIDTH) ? CY_SCB_MEM_WIDTH_BYTE
                                             : CY_SCB_MEM_WIDTH_HALFWORD;
    #endif
}

cy_rslt_t ifx_cat1_uart_set_baud(struct device const* dev, uint32_t baudrate) {
    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    struct ifx_cat1_uart_data* data = dev->data;
    cy_rslt_t status;

    #if !defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
    struct ifx_uart_baud_plan plan;
    bool is_frac;
    #endif /* !CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

    uint32_t peri_frequency;

    if (data->baud_rate != baudrate) {
        data->baud_rate = baudrate;
    }

    Cy_SCB_UART_Disable(base, NULL);

    #if defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
    /* if clock-div is present in respective clock phandle, this will only
     * assign to the resepctive peripheral. if clock-div property is not
     * present then it will configure divider with requested frequency
     */
    peri_frequency = IFX_UART_OVERSAMPLE_MIN * baudrate;
    status = clock_control_set_rate(config->clk_dev,
                                    (clock_control_subsys_t)&config->clk_info,
                                    &peri_frequency);
    if (status == 0) {
        Cy_SCB_UART_Enable(base);
    }
    #else
    #if defined(COMPONENT_CAT1A)
    peri_frequency = Cy_SysClk_ClkPeriGetFrequency();
    #elif defined(COMPONENT_CAT1B) || defined(COMPONENT_CAT1C) || \
          defined(CONFIG_SOC_FAMILY_INFINEON_EDGE)
    uint8_t hfclk = ifx_cat1_utils_peri_pclk_get_hfclk(data->clock_peri_group);

    peri_frequency = Cy_SysClk_ClkHfGetFrequency(hfclk);
    #else
    peri_frequency = Cy_SysClk_ClkHfGetFrequency();
    #endif

    /* A 16.5 or 24.5 bit divider gets a fraction where it lowers the sample error, see ifx_uart_baud_plan() */
    is_frac = ifx_cat1_utils_peri_is_fract_div(&data->clock);
    ifx_uart_baud_plan(peri_frequency, baudrate, is_frac, &plan);

    data->scb_config.oversample = plan.oversample;

    if ((plan.divider == 0U) || (ifx_uart_baud_diff(plan.actual, baudrate) >
                                 IFX_UART_MAX_BAUD_PERCENT_DIFFERENCE)) {
        status = -EINVAL;
    }
    else {
        /* Disable, reprogram, then re-enable so the new rate takes effect. */
        (void) ifx_cat1_utils_peri_pclk_disable_divider(config->clk_dst, &data->clock);

        if (is_frac) {
            status = ifx_cat1_utils_peri_pclk_set_frac_divider(config->clk_dst, &data->clock,
                                                               (plan.divider - 1), plan.frac);
        }
        else {
            status = ifx_cat1_utils_peri_pclk_set_divider(config->clk_dst, &data->clock,
                                                          (plan.divider - 1));
        }

        /* A failed set leaves the register unchanged, so this re-enables the old rate. */
        (void) ifx_cat1_utils_peri_pclk_enable_divider(config->clk_dst, &data->clock);
    }

    if (status == CY_RSLT_SUCCESS) {
        /* Configure the UART interface */
        #if ((CY_IP_MXSCB_VERSION >= 2) || (CY_IP_MXS22SCB_VERSION >= 1))
        SCB_CTRL(base) =
            _BOOL2FLD(SCB_CTRL_ADDR_ACCEPT, data->scb_config.acceptAddrInFifo) |
            _BOOL2FLD(SCB_CTRL_MEM_WIDTH, ifx_uart_mem_width(data->scb_config.dataWidth)) |
            _VAL2FLD(SCB_CTRL_OVS, plan.oversample - 1) |
            _VAL2FLD(SCB_CTRL_MODE, CY_SCB_CTRL_MODE_UART);
        #else /* Older versions of the block */
        SCB_CTRL(base) =
            _BOOL2FLD(SCB_CTRL_ADDR_ACCEPT, data->scb_config.acceptAddrInFifo) |
            _BOOL2FLD(SCB_CTRL_BYTE_MODE, (data->scb_config.dataWidth <= CY_SCB_BYTE_WIDTH)) |
            _VAL2FLD(SCB_CTRL_OVS, plan.oversample - 1) |
            _VAL2FLD(SCB_CTRL_MODE, CY_SCB_CTRL_MODE_UART);
        #endif

        Cy_SCB_UART_Enable(base);
    }
    #endif /* CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

    return (status);
}

/*
 * ifx_cat1_uart_get_num_in_tx_fifo() and ifx_cat1_uart_get_tx_active() are
 * exported by the upstream PDL driver but intentionally not provided here:
 * nothing in the tree calls them.
 */

/* Add or drop the TX-done cause in the interrupt mask; callers serialize the RMW. */
static inline void ifx_cat1_uart_tx_done_irq_set(CySCB_Type* base, bool enable) {
    uint32_t mask = Cy_SCB_GetTxInterruptMask(base);

    Cy_SCB_SetTxInterruptMask(base, enable ? (mask | CY_SCB_TX_INTR_UART_DONE)
                                           : (mask & ~CY_SCB_TX_INTR_UART_DONE));
}

static int ifx_cat1_uart_poll_in(struct device const* dev, unsigned char* c) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    struct ifx_cat1_uart_data* data = dev->data;
    uint32_t read_value;
    int ret = -1;

    /* Block may be clock-gated by a PM suspend; report no data, never fault. */
    if (data->scb_powered) {
        read_value = Cy_SCB_UART_Get(base);
        if (read_value != CY_SCB_UART_RX_NO_DATA) {
            *c = (uint8_t)read_value;
            ret = 0;
        }
    }

    return (ret);
}

/* Queue one char, then block until the shifter drains it. */
static inline void ifx_cat1_uart_put_drain(CySCB_Type* base, unsigned char c) {
    while (Cy_SCB_UART_Put(base, c) == 0) {
        /* pass */
    }

    while (!Cy_SCB_UART_IsTxComplete(base)) {
        /* pass */
    }
}

static void ifx_cat1_uart_poll_out(struct device const* dev, unsigned char c) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    struct ifx_cat1_uart_data* data = dev->data;
    unsigned int key;

    #if defined(CONFIG_PM_DEVICE_RUNTIME)
    /* First byte of a burst takes a ref, which resumes the block, and arms
     * TX-done; the ISR drops both once the shifter drains. A pre-kernel print and
     * a fault print taken inside our own PM section (pm_critical != 0) skip this:
     * the latter would recurse into the PM spinlock it already holds.
     */
    if (IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN) && !k_is_pre_kernel() &&
        atomic_get(&data->pm_critical) == 0) {
        bool took = ifx_cat1_uart_pm_ref_get(dev, IFX_CAT1_UART_PM_REF_POLL_TX, true);

        if (took || atomic_test_bit(data->pm_refs, IFX_CAT1_UART_PM_REF_POLL_TX)) {
            while (Cy_SCB_UART_Put(base, c) == 0) {
                /* pass */
            }

            /* ISR clears mask and ref together, so arm once per burst. Leave
             * the latch set so an already-drained byte fires the ISR at once.
             */
            if (took) {
                key = irq_lock();
                ifx_cat1_uart_tx_done_irq_set(base, true);
                irq_unlock(key);
            }

            return;
        }
        /* get() failed: fall through to the gated path. */
    }
    #endif /* CONFIG_PM_DEVICE_RUNTIME */

    /* poll_out() must block until the character is sent, so drain the shifter. */
    if (data->scb_powered) {
        ifx_cat1_uart_put_drain(base, c);
    }
    else {
        /* Gated (suspended instance, or a fault print on a runtime-suspended
         * console): re-enable the SCB, emit, drain and re-gate under a lock.
         */
        key = irq_lock();
        Cy_SCB_UART_Enable(base);
        ifx_cat1_uart_put_drain(base, c);
        Cy_SCB_UART_Disable(base, NULL);
        irq_unlock(key);
    }
}

static int ifx_cat1_uart_err_check(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;

    uint32_t status = Cy_SCB_UART_GetRxFifoStatus(base);
    int errors = 0;

    if (status & CY_SCB_UART_RX_OVERFLOW) {
        errors |= UART_ERROR_OVERRUN;
    }

    if (status & CY_SCB_UART_RX_ERR_PARITY) {
        errors |= UART_ERROR_PARITY;
    }

    if (status & CY_SCB_UART_RX_ERR_FRAME) {
        errors |= UART_ERROR_FRAMING;
    }

    return (errors);
}

static int ifx_cat1_uart_configure(struct device const* dev, struct uart_config const* cfg) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    __ASSERT_NO_MSG(cfg != NULL);

    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    cy_stc_scb_uart_config_t* scb_config = &data->scb_config;
    cy_rslt_t result;

    /* Configure parity, data and stop bits */
    Cy_SCB_UART_Disable(base, NULL);
    scb_config->dataWidth = convert_uart_data_bits_z_to_cy(cfg->data_bits);
    scb_config->stopBits  = convert_uart_stop_bits_z_to_cy(cfg->stop_bits);
    scb_config->parity    = convert_uart_parity_z_to_cy(cfg->parity);
    scb_config->enableCts = cfg->flow_ctrl;
    scb_config->rtsRxFifoLevel = cfg->flow_ctrl ? IFX_UART_RTS_RX_FIFO_LEVEL : 0UL;

    (void) Cy_SCB_UART_Init(base, scb_config, NULL);
    Cy_SCB_UART_Enable(base);

    /* Configure the baud rate */
    result = ifx_cat1_uart_set_baud(dev, cfg->baudrate);

    /* Enable RTS/CTS flow control */
    if ((result == CY_RSLT_SUCCESS) && cfg->flow_ctrl) {
        Cy_SCB_UART_EnableCts(base);
    }

    /* A failed set_baud leaves the block disabled (never re-enabled). */
    data->scb_powered = (result == CY_RSLT_SUCCESS);

    if (result != CY_RSLT_SUCCESS) {
        return (-ENOTSUP);
    }

    /* Cache the configuration only after it has been applied, so a rejected
     * reconfigure does not poison a later uart_config_get().
     */
    data->cfg = *cfg;

    return (0);
};

static int ifx_cat1_uart_config_get(struct device const* dev, struct uart_config* cfg) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    ARG_UNUSED(dev);

    struct ifx_cat1_uart_data* data = dev->data;
    int ret = -EINVAL;

    if (cfg != NULL) {
        *cfg = data->cfg;
        ret = 0;
    }

    return (ret);
}

#if defined(CONFIG_UART_INTERRUPT_DRIVEN)
/* Fill FIFO with data */
static int ifx_cat1_uart_fifo_fill(struct device const* dev, uint8_t const* tx_data, int size) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    uint32_t tx_length;

    tx_length = Cy_SCB_UART_PutArray(base, (void*)tx_data, size);

    return ((int)tx_length);
}

/* Read data from FIFO */
static int ifx_cat1_uart_fifo_read(struct device const* dev, uint8_t* rx_data, int const size) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    uint32_t rx_length;

    rx_length = Cy_SCB_UART_GetArray(base, rx_data, size);

    return ((int)rx_length);
}

void ifx_cat1_uart_enable_event(struct device const* dev, uint32_t event, bool enable) {
    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;

    uint32_t tx_mask = 0x00;
    uint32_t rx_mask = 0x00;

    uint32_t current_tx_mask = Cy_SCB_GetTxInterruptMask(base);
    uint32_t current_rx_mask = Cy_SCB_GetRxInterruptMask(base);

    irq_disable(config->irq_num);

    #if !defined(CONFIG_INFINEON_INTC_SYSINTC)
    k_irq_clear_pending(config->irq_num);
    #endif /* CONFIG_INFINEON_INTC_SYSINTC */

    if ((event & CY_SCB_UART_TRANSMIT_EMTPY) != 0U) {
        tx_mask |= CY_SCB_UART_TX_EMPTY;
    }

    if ((event & CY_SCB_UART_TRANSMIT_ERR_EVENT) != 0U) {
        /* Omit underflow condition as the interrupt perpetually triggers
         * Standard mode only uses OVERFLOW irq
         */
        if (data->scb_config.uartMode == CY_SCB_UART_STANDARD) {
            tx_mask |= (CY_SCB_UART_TX_OVERFLOW | CY_SCB_UART_TRANSMIT_ERR);
        }
        else if (data->scb_config.uartMode == CY_SCB_UART_SMARTCARD) {
            /* SMARTCARD mode uses OVERFLOW, NACK, and ARB_LOST irq's */
            tx_mask |= (CY_SCB_UART_TX_OVERFLOW | CY_SCB_TX_INTR_UART_NACK |
                        CY_SCB_TX_INTR_UART_ARB_LOST | CY_SCB_UART_TRANSMIT_ERR);
        }
        else {
            /* LIN Mode only uses OVERFLOW, ARB_LOST irq's */
            tx_mask |= (CY_SCB_UART_TX_OVERFLOW | CY_SCB_TX_INTR_UART_ARB_LOST |
                        CY_SCB_UART_TRANSMIT_ERR);
        }
    }

    if ((event & CY_SCB_UART_RECEIVE_NOT_EMTPY) != 0U) {
        rx_mask |= CY_SCB_UART_RX_NOT_EMPTY;
    }

    if ((event & CY_SCB_UART_RECEIVE_ERR_EVENT) != 0U) {
        /* Omit underflow condition as the interrupt perpetually triggers. */
        rx_mask |= CY_SCB_UART_RECEIVE_ERR;
    }

    if (enable && (tx_mask != 0U)) {
        Cy_SCB_ClearTxInterrupt(base, tx_mask);
    }

    if (enable && (rx_mask != 0U)) {
        Cy_SCB_ClearRxInterrupt(base, rx_mask);
    }

    Cy_SCB_SetTxInterruptMask(base, (enable ? (current_tx_mask | tx_mask)
                                            : (current_tx_mask & ~tx_mask)));
    Cy_SCB_SetRxInterruptMask(base, (enable ? (current_rx_mask | rx_mask)
                                            : (current_rx_mask & ~rx_mask)));

    irq_enable(config->irq_num);
}

static void ifx_cat1_uart_irq_tx_enable(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    /* get() is ISR-safe (may block only in thread context). */
    (void) ifx_cat1_uart_pm_ref_get(dev, IFX_CAT1_UART_PM_REF_IRQ_TX, true);
    ifx_cat1_uart_enable_event(dev, (uint32_t)CY_SCB_UART_TRANSMIT_EMTPY, 1);
}

static void ifx_cat1_uart_irq_tx_disable(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    ifx_cat1_uart_enable_event(dev, (uint32_t)CY_SCB_UART_TRANSMIT_EMTPY, 0);
    /* Safe from an ISR callback: async put is used. */
    ifx_cat1_uart_pm_ref_put(dev, IFX_CAT1_UART_PM_REF_IRQ_TX, true);
}

/* Check if UART TX buffer can accept a new char */
static int ifx_cat1_uart_irq_tx_ready(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    uint32_t mask = Cy_SCB_GetTxInterruptStatusMasked(base);

    return (((mask & (CY_SCB_UART_TX_NOT_FULL | SCB_INTR_TX_EMPTY_Msk)) != 0U) ? 1 : 0);
}

/* Check if UART TX block finished transmission */
static int ifx_cat1_uart_irq_tx_complete(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;

    /* FIFO empty and shifter idle; context.txStatus is only set by Cy_SCB_UART_Transmit(). */
    return Cy_SCB_UART_IsTxComplete(base) ? 1 : 0;
}

static void ifx_cat1_uart_irq_rx_enable(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    /* get() is ISR-safe (may block only in thread context). */
    (void) ifx_cat1_uart_pm_ref_get(dev, IFX_CAT1_UART_PM_REF_IRQ_RX, false);
    ifx_cat1_uart_enable_event(dev, (uint32_t)CY_SCB_UART_RECEIVE_NOT_EMTPY, 1);
}

static void ifx_cat1_uart_irq_rx_disable(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    ifx_cat1_uart_enable_event(dev, (uint32_t)CY_SCB_UART_RECEIVE_NOT_EMTPY, 0);
    /* Safe from an ISR callback: async put is used. */
    ifx_cat1_uart_pm_ref_put(dev, IFX_CAT1_UART_PM_REF_IRQ_RX, false);
}

/* Check if UART RX buffer has a received char */
static int ifx_cat1_uart_irq_rx_ready(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    struct ifx_cat1_uart_data* data = dev->data;

    uint32_t number_available = Cy_SCB_UART_GetNumInRxFifo(base);

    if (data->context.rxRingBuf != NULL) {
        /* Cy_SCB_UART_GetNumInRingBufferFast() exists only in the PSE8xx PDL */
        #if defined(CONFIG_SOC_FAMILY_INFINEON_EDGE)
        number_available += Cy_SCB_UART_GetNumInRingBufferFast(&data->context);
        #else
        number_available += Cy_SCB_UART_GetNumInRingBuffer(base, &data->context);
        #endif
    }

    return (number_available) ? 1 : 0;
}

static void ifx_cat1_uart_irq_err_enable(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    ifx_cat1_uart_enable_event(dev,
                               (CY_SCB_UART_TRANSMIT_ERR_EVENT | CY_SCB_UART_RECEIVE_ERR_EVENT),
                               1);
}

static void ifx_cat1_uart_irq_err_disable(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    ifx_cat1_uart_enable_event(dev,
                               (CY_SCB_UART_TRANSMIT_ERR_EVENT | CY_SCB_UART_RECEIVE_ERR_EVENT),
                               0);
}

static int ifx_cat1_uart_irq_is_pending(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    int rx_pending = 0;
    int tx_pending = 0;

    /*
     * Report pending state from live hardware state, not the latched
     * cause register which the ISR clears before the callback runs.
     * Gate on the interrupt mask: rx_ready() reflects raw FIFO occupancy,
     * so an ungated check would spin the ISR loop when RX is disabled.
     */
    if ((Cy_SCB_GetRxInterruptMask(base) & CY_SCB_UART_RX_NOT_EMPTY) != 0U) {
        rx_pending = ifx_cat1_uart_irq_rx_ready(dev);
    }

    if ((Cy_SCB_GetTxInterruptMask(base) & CY_SCB_UART_TX_EMPTY) != 0U) {
        tx_pending = ifx_cat1_uart_irq_tx_ready(dev);
    }

    return ((rx_pending != 0) || (tx_pending != 0)) ? 1 : 0;
}

/* Start processing interrupts in ISR.
 * This function should be called the first thing in the ISR. Calling
 * uart_irq_rx_ready(), uart_irq_tx_ready(), uart_irq_tx_complete()
 * allowed only after this.
 */
static void ifx_cat1_uart_irq_update(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;

    /*
     * Read interrupt cause and RX FIFO count have a side effect
     * to clear stale interrupt flags, so that FIFO is flushed
     * properly and the current hardware state is reflected.
     * This is required for proper UART operation.
     */
    (void) ifx_cat1_uart_irq_is_pending(dev);
    (void) Cy_SCB_UART_GetNumInRxFifo(base);
}

static void ifx_cat1_uart_irq_callback_set(struct device const* dev,
                                           uart_irq_callback_user_data_t cb, void* cb_data) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_data* data = dev->data;

    /* Store user callback info */
    data->irq_cb = cb;
    data->irq_cb_data = cb_data;
}

static void ifx_cat1_uart_irq_handler(struct device const* dev) {
    /*
     * This function clears the interrupt and makes a callback.
     * It does not handle events.
     */
    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    struct ifx_cat1_uart_data* data = dev->data;

    /* Clear all interrupts that could have been configured */
    uint32_t tx_masked = Cy_SCB_GetTxInterruptStatusMasked(base);
    uint32_t locRxErr = (CY_SCB_UART_RECEIVE_ERR & Cy_SCB_GetRxInterruptStatusMasked(base));
    uint32_t locTxErr = (CY_SCB_UART_TRANSMIT_ERR & tx_masked);
    uint32_t rx_clear = locRxErr | CY_SCB_UART_RX_NOT_EMPTY;
    uint32_t tx_clear = locTxErr | CY_SCB_UART_TX_EMPTY | CY_SCB_UART_TX_OVERFLOW |
                        CY_SCB_TX_INTR_UART_NACK | CY_SCB_TX_INTR_UART_ARB_LOST |
                        CY_SCB_TX_INTR_UART_DONE;

    Cy_SCB_ClearRxInterrupt(base, rx_clear);
    Cy_SCB_ClearTxInterrupt(base, tx_clear);

    /* Call the callback with the callback data.
     * This does not guarantee a separate callback per event.
     */
    if (data->irq_cb != NULL) {
        data->irq_cb(dev, data->irq_cb_data);
    }

    #if defined(CONFIG_PM_DEVICE_RUNTIME)
    /* Release poll_out's ref once the shifter drains; IsTxComplete filters a stale latch. */
    if (((tx_masked & CY_SCB_TX_INTR_UART_DONE) != 0U) && Cy_SCB_UART_IsTxComplete(base)) {
        ifx_cat1_uart_tx_done_irq_set(base, false);
        ifx_cat1_uart_pm_ref_put(dev, IFX_CAT1_UART_PM_REF_POLL_TX, true);
    }
    #endif /* CONFIG_PM_DEVICE_RUNTIME */
}

#endif /* CONFIG_UART_INTERRUPT_DRIVEN */

/* Default Counter configuration structure */
static cy_stc_scb_uart_config_t const _uart_default_config = {
    .uartMode = CY_SCB_UART_STANDARD,
    #if defined(CONFIG_UART_INFINEON_PDL_MP_FIELD_QUIRK)
    .enableMultiProcessorMode = false,
    #else
    .enableMutliProcessorMode = false,
    #endif

    .smartCardRetryOnNack       = false,
    .irdaInvertRx               = false,
    .irdaEnableLowPowerReceiver = false,

    #if ((defined(CY_IP_MXSCB_VERSION)) && (CY_IP_MXSCB_VERSION >= 4))
    .halfDuplexMode = false,
    #endif

    .oversample          = 8,
    .enableMsbFirst      = false,
    .dataWidth           = 8UL,
    .parity              = CY_SCB_UART_PARITY_NONE,
    .stopBits            = CY_SCB_UART_STOP_BITS_1,
    .enableInputFilter   = false,
    .breakWidth          = 11UL,
    .dropOnFrameError    = false,
    .dropOnParityError   = false,

    #if !defined(CONFIG_SOC_FAMILY_INFINEON_PSOC4)
    .breaklevel          = false,
    #else
    .breakLevel          = false,
    #endif

    .receiverAddress     = 0x0UL,
    .receiverAddressMask = 0x0UL,
    .acceptAddrInFifo    = false,
    .enableCts           = false,
    .ctsPolarity         = CY_SCB_UART_ACTIVE_LOW,
    .rtsRxFifoLevel      = 0UL,
    .rtsPolarity         = CY_SCB_UART_ACTIVE_LOW,
    .rxFifoTriggerLevel  = IFX_UART_RX_FIFO_TRIGGER_LEVEL,
    .rxFifoIntEnableMask = IFX_UART_RX_INT_MASK_NONE,
    .txFifoTriggerLevel  = IFX_UART_TX_FIFO_TRIGGER_LEVEL,
    .txFifoIntEnableMask = IFX_UART_TX_INT_MASK_NONE,
};

#if defined(CONFIG_UART_ASYNC_API)
static int ifx_cat1_uart_async_callback_set(struct device const* dev, uart_callback_t callback,
                                            void* user_data) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_data* data = dev->data;

    data->async.cb = callback;
    data->async.user_data = user_data;

    return (0);
}

/* Async DMA helper */
static int ifx_cat1_uart_async_dma_config_buffer(struct device const* dev, bool tx) {
    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_dma_stream_tx* const dma_tx = &data->async.dma_tx;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &data->async.dma_rx;
    int ret;

    if (tx) {
        dma_tx->blk_cfg.source_address = (uint32_t)dma_tx->buf;
        dma_tx->blk_cfg.block_size     = dma_tx->buf_len;

        ret = dma_config(dma_tx->dma_dev, dma_tx->dma_channel,
                         &dma_tx->dma_cfg);
        if (ret == 0) {
            ret = dma_start(dma_tx->dma_dev, dma_tx->dma_channel);
        }
    }
    else {
        dma_rx->blk_cfg.dest_address = (uint32_t)dma_rx->buf;
        dma_rx->blk_cfg.block_size   = dma_rx->buf_len;

        ret = dma_config(dma_rx->dma_dev, dma_rx->dma_channel,
                         &dma_rx->dma_cfg);
        if (ret == 0) {
            ret = dma_start(dma_rx->dma_dev, dma_rx->dma_channel);
        }
    }

    return (ret);
}

static int ifx_cat1_uart_async_tx(struct device const* dev, uint8_t const* tx_data,
                                  size_t tx_data_size, int32_t timeout) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_data* const data = dev->data;
    struct ifx_cat1_dma_stream_tx* const dma_tx = &data->async.dma_tx;
    int ret;

    if (dma_tx->dma_dev == NULL) {
        ret = -ENODEV;
    }
    else if ((tx_data == NULL) || (tx_data_size == 0)) {
        ret = -EINVAL;
    }
    else {
        /* Ref for the whole TX session; get() may sleep, take before irq_lock. */
        bool pm_held = ifx_cat1_uart_pm_ref_get(dev, IFX_CAT1_UART_PM_REF_ASYNC_TX, true);

        unsigned int key = irq_lock();

        /* Reject an overlapping transfer; buf_len is the session's own ownership flag. */
        if (dma_tx->buf_len != 0) {
            ret = -EBUSY;
        }
        else {
            /* Store information about data buffer need to send */
            dma_tx->buf     = tx_data;
            dma_tx->buf_len = tx_data_size;
            dma_tx->blk_cfg.block_size    = 0;
            dma_tx->dma_transmitted_bytes = 0;

            /* Configure dma to transfer */
            ret = ifx_cat1_uart_async_dma_config_buffer(dev, true);
            if (ret != 0) {
                LOG_ERR("Error Tx DMA configure (%d)", ret);
                /* Never started, so no callback will end the session. */
                dma_tx->buf     = NULL;
                dma_tx->buf_len = 0;
            }
            else if (data->cfg.flow_ctrl && (timeout != SYS_FOREVER_US) && (timeout != 0)) {
                /* Configure timeout - per Zephyr API, valid only if flow control is enabled */
                k_work_reschedule(&dma_tx->timeout_work, K_USEC(timeout));
            }
            else {
                /* pass */
            }
        }

        irq_unlock(key);

        if ((ret != 0) && pm_held) {
            /* No completion callback will run; drop only a ref we took. */
            ifx_cat1_uart_pm_ref_put(dev, IFX_CAT1_UART_PM_REF_ASYNC_TX, true);
        }
    }

    return (ret);
}

static int ifx_cat1_uart_async_tx_abort(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_tx* const dma_tx = &async->dma_tx;
    struct uart_event evt;
    struct dma_status stat;
    bool stopped = false;
    int ret;

    if (dma_tx->dma_dev == NULL) {
        ret = -ENODEV;
    }
    else {
        unsigned int key = irq_lock();

        if (dma_tx->buf == NULL) {
            ret = -EFAULT;
        }
        else {
            k_work_cancel_delayable(&dma_tx->timeout_work);

            ret = dma_stop(dma_tx->dma_dev, dma_tx->dma_channel);
            if (ret == 0) {
                ret = dma_get_status(dma_tx->dma_dev, dma_tx->dma_channel, &stat);
                if (ret != 0) {
                    LOG_WRN("Error getting Tx DMA status (%d), assuming 0 bytes sent", ret);
                    evt.data.tx.len = 0;
                    ret = 0;
                }
                else if (dma_tx->buf_len >= stat.pending_length) {
                    evt.data.tx.len = dma_tx->buf_len - stat.pending_length;
                }
                else {
                    evt.data.tx.len = 0;
                }

                evt.type        = UART_TX_ABORTED;
                evt.data.tx.buf = dma_tx->buf;

                if (async->cb) {
                    async->cb(dev, &evt, async->user_data);
                }

                /* DMA is stopped, so end the session; the event above already read buf. */
                dma_tx->buf     = NULL;
                dma_tx->buf_len = 0;
                stopped = true;
            }
            else {
                LOG_ERR("Error stopping Tx DMA (%d)", ret);
            }
        }

        irq_unlock(key);

        /* Release outside the irq_lock (thread context). If not stopped, keep the
         * ref; the DMA completion path releases it.
         */
        if (stopped == true) {
            ifx_cat1_uart_pm_ref_put(dev, IFX_CAT1_UART_PM_REF_ASYNC_TX, true);
        }
    }

    return (ret);
}

/* This callback is called when the dma's tx is done */
static void dma_callback_tx_done(const struct device* dma_dev, void* arg, uint32_t channel,
                                 int status) {
    struct device const* uart_dev = (void*)arg;
    struct ifx_cat1_uart_data* data = uart_dev->data;
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_tx* const dma_tx = &async->dma_tx;

    unsigned int key = irq_lock();

    if (dma_tx->buf != NULL) {
        if (status == 0) {
            k_work_cancel_delayable(&dma_tx->timeout_work);
            dma_stop(dma_tx->dma_dev, dma_tx->dma_channel);

            struct uart_event evt = {
                .type        = UART_TX_DONE,
                .data.tx.buf = dma_tx->buf,
                .data.tx.len = dma_tx->buf_len
            };

            dma_tx->buf     = NULL;
            dma_tx->buf_len = 0;

            if (async->cb) {
                async->cb(uart_dev, &evt, async->user_data);
            }
        }
        else {
            /* DMA error */
            dma_stop(dma_tx->dma_dev, dma_tx->dma_channel);

            data->async.dma_tx.buf = NULL;
            data->async.dma_tx.buf_len = 0;
        }

        /* TX finished (done or error); release from ISR via async put. */
        ifx_cat1_uart_pm_ref_put(uart_dev, IFX_CAT1_UART_PM_REF_ASYNC_TX, true);
    }

    irq_unlock(key);
}

static void ifx_cat1_uart_async_tx_timeout(struct k_work* work) {
    struct k_work_delayable* dwork = k_work_delayable_from_work(work);
    struct ifx_cat1_dma_stream_tx* dma_tx =
        CONTAINER_OF(dwork, struct ifx_cat1_dma_stream_tx, timeout_work);
    struct ifx_cat1_uart_async* async =
        CONTAINER_OF(dma_tx, struct ifx_cat1_uart_async, dma_tx);

    (void) ifx_cat1_uart_async_tx_abort(async->uart_dev);
}

static inline void async_evt_rx_rdy(struct ifx_cat1_uart_data* data) {
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &async->dma_rx;
    struct uart_event event = {
        .type           = UART_RX_RDY,
        .data.rx.buf    = dma_rx->buf,
        .data.rx.len    = dma_rx->counter - dma_rx->offset,
        .data.rx.offset = dma_rx->offset
    };

    dma_rx->offset = dma_rx->counter;

    if ((event.data.rx.len > 0) && async->cb) {
        async->cb(async->uart_dev, &event, async->user_data);
    }
}

static inline void async_evt_rx_buf_request(struct ifx_cat1_uart_data* data) {
    struct ifx_cat1_uart_async* const async = &data->async;
    struct uart_event evt = {
        .type = UART_RX_BUF_REQUEST
    };

    if (async->cb) {
        async->cb(async->uart_dev, &evt, async->user_data);
    }
}

static inline void async_evt_rx_release_buffer(struct ifx_cat1_uart_data* data, int buffer_type) {
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &async->dma_rx;
    struct uart_event event = {
        .type = UART_RX_BUF_RELEASED
    };

    uint8_t* buf = NULL;

    /* Only a held buffer is released; a NULL slot is left untouched. */
    if (buffer_type == NEXT_BUFFER) {
        if (async->rx_next_buf != NULL) {
            buf = async->rx_next_buf;
            async->rx_next_buf = NULL;
            async->rx_next_buf_len = 0;
        }
    }
    else if (dma_rx->buf != NULL) {
        buf = dma_rx->buf;
        dma_rx->buf = NULL;
        dma_rx->buf_len = 0;
    }
    else {
        /* pass */
    }

    if ((buf != NULL) && async->cb) {
        event.data.rx_buf.buf = buf;
        async->cb(async->uart_dev, &event, async->user_data);
    }
}

static inline void async_evt_rx_disabled(struct ifx_cat1_uart_data* data) {
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &async->dma_rx;
    struct uart_event event = {
        .type = UART_RX_DISABLED
    };

    dma_rx->buf     = NULL;
    dma_rx->buf_len = 0;
    dma_rx->offset  = 0;
    dma_rx->counter = 0;

    if (async->cb) {
        async->cb(async->uart_dev, &event, async->user_data);
    }
}

static inline void async_evt_rx_stopped(struct ifx_cat1_uart_data* data,
                                        enum uart_rx_stop_reason reason) {
    struct uart_event event = {
        .type = UART_RX_STOPPED,
        .data.rx_stop.reason = reason
    };
    struct uart_event_rx* rx = &event.data.rx_stop.data;
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &async->dma_rx;
    struct dma_status stat;
    int ret;

    if ((dma_rx->buf_len != 0) && (async->cb != NULL)) {
        rx->buf = dma_rx->buf;

        ret = dma_get_status(dma_rx->dma_dev, dma_rx->dma_channel, &stat);
        if (ret == 0) {
            dma_rx->counter = dma_rx->buf_len - stat.pending_length;
        }

        rx->len    = dma_rx->counter - dma_rx->offset;
        rx->offset = dma_rx->counter;

        async->cb(async->uart_dev, &event, async->user_data);
    }
}

static int ifx_cat1_uart_async_rx_enable(struct device const* dev, uint8_t* rx_data,
                                         size_t rx_data_size, int32_t timeout) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_data* const data = dev->data;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &data->async.dma_rx;
    struct dma_status dma_status;
    int ret;

    if (dma_rx->dma_dev == NULL) {
        ret = -ENODEV;
    }
    else {
        ret = dma_get_status(dma_rx->dma_dev, dma_rx->dma_channel, &dma_status);
        if ((ret == 0) && dma_status.busy) {
            ret = -EBUSY;
        }
    }

    if (ret == 0) {
        /* Ref for the whole RX session; get() may sleep, take before irq_lock. */
        bool pm_held = ifx_cat1_uart_pm_ref_get(dev, IFX_CAT1_UART_PM_REF_ASYNC_RX, false);

        unsigned int key = irq_lock();

        if (dma_rx->buf_len != 0) {
            ret = -ENODEV;
        }
        else {
            /* Store information about data buffer need to send */
            dma_rx->buf                   = rx_data;
            dma_rx->buf_len               = rx_data_size;
            dma_rx->blk_cfg.block_size    = 0;
            dma_rx->dma_transmitted_bytes = 0;
            dma_rx->timeout               = timeout;

            /* Request buffers before enabling rx */
            async_evt_rx_buf_request(data);

            /* Configure dma to transfer */
            ret = ifx_cat1_uart_async_dma_config_buffer(dev, false);
            if (ret != 0) {
                LOG_ERR("Error Rx DMA configure (%d)", ret);
                /* Hand back what the request above took and end the session; otherwise
                 * the buffers are swallowed and a later uart_rx_enable() is rejected.
                 */
                async_evt_rx_release_buffer(data, CURRENT_BUFFER);
                async_evt_rx_release_buffer(data, NEXT_BUFFER);
            }
            else if ((timeout != SYS_FOREVER_US) && (timeout != 0)) {
                /* Configure timeout */
                k_work_reschedule(&dma_rx->timeout_work, K_USEC(timeout));
            }
            else {
                /* pass */
            }
        }

        irq_unlock(key);

        if ((ret != 0) && pm_held) {
            /* RX never started; drop only a ref we took. */
            ifx_cat1_uart_pm_ref_put(dev, IFX_CAT1_UART_PM_REF_ASYNC_RX, false);
        }
    }

    return (ret);
}

/* This callback is called when the dma's rx is ready */
static void dma_callback_rx_rdy(const struct device* dma_dev, void* arg, uint32_t channel,
                                int status) {
    struct device const* uart_dev = (void*)arg;
    struct ifx_cat1_uart_data* data = uart_dev->data;
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &async->dma_rx;
    int ret;

    unsigned int key = irq_lock();

    if (status == 0) {
        /* All data are sent, call user callback */
        k_work_cancel_delayable(&dma_rx->timeout_work);
        dma_rx->counter = dma_rx->buf_len;

        async_evt_rx_rdy(data);
        async_evt_rx_release_buffer(data, CURRENT_BUFFER);

        dma_rx->buf                   = NULL;
        dma_rx->buf_len               = 0;
        dma_rx->blk_cfg.block_size    = 0;
        dma_rx->dma_transmitted_bytes = 0;

        if (async->rx_next_buf == NULL) {
            dma_stop(dma_rx->dma_dev, dma_rx->dma_channel);
            async_evt_rx_disabled(data);

            /* RX ended; release from ISR via async put. */
            ifx_cat1_uart_pm_ref_put(uart_dev, IFX_CAT1_UART_PM_REF_ASYNC_RX, false);
        }
        else {
            dma_rx->buf            = async->rx_next_buf;
            dma_rx->buf_len        = async->rx_next_buf_len;
            dma_rx->offset         = 0;
            dma_rx->counter        = 0;
            async->rx_next_buf     = NULL;
            async->rx_next_buf_len = 0;

            ret = ifx_cat1_uart_async_dma_config_buffer(uart_dev, false);
            if (ret == 0) {
                async_evt_rx_buf_request(data);

                if ((dma_rx->timeout != SYS_FOREVER_US) &&
                    (dma_rx->timeout != 0)) {
                    k_work_reschedule(&dma_rx->timeout_work,
                                      K_USEC(dma_rx->timeout));
                }
            }
            else {
                /* Cannot rearm, so end the session; leaving it would hold the PM
                 * ref and the buffer with RX dead and no event to the app.
                 */
                dma_stop(dma_rx->dma_dev, dma_rx->dma_channel);
                async_evt_rx_release_buffer(data, CURRENT_BUFFER);
                async_evt_rx_release_buffer(data, NEXT_BUFFER);
                async_evt_rx_disabled(data);
                ifx_cat1_uart_pm_ref_put(uart_dev, IFX_CAT1_UART_PM_REF_ASYNC_RX, false);
            }
        }
    }
    else {
        /* DMA error */
        dma_stop(dma_rx->dma_dev, dma_rx->dma_channel);

        async_evt_rx_stopped(data, UART_ERROR_OVERRUN);
        async_evt_rx_release_buffer(data, CURRENT_BUFFER);
        async_evt_rx_release_buffer(data, NEXT_BUFFER);
        async_evt_rx_disabled(data);

        /* RX ended; release from ISR via async put. */
        ifx_cat1_uart_pm_ref_put(uart_dev, IFX_CAT1_UART_PM_REF_ASYNC_RX, false);
    }

    irq_unlock(key);
}

static void ifx_cat1_uart_async_rx_timeout(struct k_work* work) {
    struct k_work_delayable* dwork = k_work_delayable_from_work(work);
    struct ifx_cat1_dma_stream_rx* dma_rx =
        CONTAINER_OF(dwork, struct ifx_cat1_dma_stream_rx, timeout_work);
    struct ifx_cat1_uart_async* async =
        CONTAINER_OF(dma_rx, struct ifx_cat1_uart_async, dma_rx);
    struct ifx_cat1_uart_data* data = CONTAINER_OF(async, struct ifx_cat1_uart_data, async);
    struct dma_status stat;
    int ret;

    unsigned int key = irq_lock();

    if (dma_rx->buf_len > 0) {
        ret = dma_get_status(dma_rx->dma_dev, dma_rx->dma_channel, &stat);
        if (ret == 0) {
            size_t rx_rcv_len = (dma_rx->buf_len - stat.pending_length);

            if ((rx_rcv_len > 0) && (rx_rcv_len == dma_rx->counter)) {
                dma_rx->counter = rx_rcv_len;
                async_evt_rx_rdy(data);
            }
            else {
                dma_rx->counter = rx_rcv_len;
            }
        }

        if ((dma_rx->timeout != SYS_FOREVER_US) && (dma_rx->timeout != 0)) {
            k_work_reschedule(&dma_rx->timeout_work, K_USEC(dma_rx->timeout));
        }
    }

    irq_unlock(key);
}

static int ifx_cat1_uart_async_rx_disable(struct device const* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &data->async.dma_rx;
    struct dma_status stat;
    unsigned int key;
    int ret;

    key = irq_lock();

    k_work_cancel_delayable(&dma_rx->timeout_work);

    if (dma_rx->buf_len == 0) {
        __ASSERT_NO_MSG(dma_rx->buf == NULL);
        ret = -EINVAL;
    }
    else {
        dma_stop(dma_rx->dma_dev, dma_rx->dma_channel);

        ret = dma_get_status(dma_rx->dma_dev, dma_rx->dma_channel, &stat);
        if (ret == 0) {
            size_t rx_rcv_len = (dma_rx->buf_len - stat.pending_length);

            if (rx_rcv_len > dma_rx->offset) {
                dma_rx->counter = rx_rcv_len;
                async_evt_rx_rdy(data);
            }
        }

        async_evt_rx_release_buffer(data, CURRENT_BUFFER);
        async_evt_rx_release_buffer(data, NEXT_BUFFER);
        async_evt_rx_disabled(data);

        /* RX is disabled regardless of the status read above. */
        ret = 0;
    }

    irq_unlock(key);

    if (ret == 0) {
        /* RX ended; release outside the irq_lock (thread context). */
        ifx_cat1_uart_pm_ref_put(dev, IFX_CAT1_UART_PM_REF_ASYNC_RX, false);
    }

    return (ret);
}

static int ifx_cat1_uart_async_rx_buf_rsp(struct device const* dev, uint8_t* buf, size_t len) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_uart_async* const async = &data->async;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &async->dma_rx;
    int ret;

    unsigned int key = irq_lock();

    if (dma_rx->buf_len == 0U) {
        ret = -EACCES;
    }
    else if (async->rx_next_buf_len != 0U) {
        ret = -EBUSY;
    }
    else {
        async->rx_next_buf     = buf;
        async->rx_next_buf_len = len;
        ret = 0;
    }

    irq_unlock(key);

    return (ret);
}

#endif /* CONFIG_UART_ASYNC_API */

#if defined(CONFIG_UART_ASYNC_API) && defined(CONFIG_UART_WIDE_DATA)
static int ifx_cat1_uart_async_tx_u16(struct device const* dev, uint16_t const* tx_data,
                                      size_t buf_size, int32_t timeout) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    return ifx_cat1_uart_async_tx(dev, (const uint8_t*)tx_data, (buf_size * 2), timeout);
}

static int ifx_cat1_uart_async_rx_enable_u16(struct device const* dev, uint16_t* buf, size_t len,
                                             int32_t timeout) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    return ifx_cat1_uart_async_rx_enable(dev, (uint8_t*)buf, (len * 2), timeout);
}

static int ifx_cat1_uart_async_rx_buf_rsp_u16(struct device const* dev, uint16_t* buf, size_t len) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    return ifx_cat1_uart_async_rx_buf_rsp(dev, (uint8_t*)buf, (len * 2));
}
#endif /* CONFIG_UART_ASYNC_API && CONFIG_UART_WIDE_DATA */

#if defined(CONFIG_UART_ASYNC_API)
/* Route the SCB DMA triggers; must be redone after power loss. */
static void ifx_cat1_uart_dma_trigmux_connect(const struct device *dev) {
    #if defined(CONFIG_SOC_FAMILY_INFINEON_EDGE) || defined(COMPONENT_CAT1B)
    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_dma_stream_rx const* const dma_rx = &data->async.dma_rx;
    struct ifx_cat1_dma_stream_tx const* const dma_tx = &data->async.dma_tx;

    if (dma_rx->dma_dev != NULL) {
        #if defined(CONFIG_SOC_FAMILY_INFINEON_EDGE)
        Cy_TrigMux_Connect(
            PERI_0_TRIG_IN_MUX_0_SCB_RX_TR_OUT0 + data->hw_resource.block_num,
            PERI_0_TRIG_OUT_MUX_0_PDMA0_TR_IN0 + dma_rx->dma_channel, false,
            TRIGGER_TYPE_LEVEL);
        #elif defined(CONFIG_SOC_DIE_PSC3M6)
        /* PSC3M6 trigger mux has 6 entries per SCB, so stride is 6. */
        Cy_TrigMux_Connect(
            TRIG_IN_MUX_0_SCB_RX0 + (6 * data->hw_resource.block_num),
            TRIG_OUT_MUX_0_PDMA0_TR_IN0 + dma_rx->dma_channel,
            false, TRIGGER_TYPE_LEVEL);
        #else
        Cy_TrigMux_Connect(
            TRIG_IN_MUX_0_SCB_RX0 + (3 * data->hw_resource.block_num),
            TRIG_OUT_MUX_0_PDMA0_TR_IN0 + dma_rx->dma_channel,
            false, TRIGGER_TYPE_LEVEL);
        #endif
    }

    if (dma_tx->dma_dev != NULL) {
        #if defined(CONFIG_SOC_FAMILY_INFINEON_EDGE)
        Cy_TrigMux_Connect(
            PERI_0_TRIG_IN_MUX_0_SCB_TX_TR_OUT0 + data->hw_resource.block_num,
            PERI_0_TRIG_OUT_MUX_0_PDMA0_TR_IN0 + dma_tx->dma_channel, false,
            TRIGGER_TYPE_EDGE);
        #elif defined(CONFIG_SOC_DIE_PSC3M6)
        Cy_TrigMux_Connect(
            TRIG_IN_MUX_0_SCB_TX0 + (6 * data->hw_resource.block_num),
            TRIG_OUT_MUX_0_PDMA0_TR_IN0 + dma_tx->dma_channel,
            false, TRIGGER_TYPE_EDGE);
        #else
        Cy_TrigMux_Connect(
            TRIG_IN_MUX_0_SCB_TX0 + (3 * data->hw_resource.block_num),
            TRIG_OUT_MUX_0_PDMA0_TR_IN0 + dma_tx->dma_channel,
            false, TRIGGER_TYPE_EDGE);
        #endif
    }
    #else
    ARG_UNUSED(dev);
    #endif
}
#endif /* CONFIG_UART_ASYNC_API */

static int ifx_cat1_uart_init(struct device const* dev) {
    struct ifx_cat1_uart_data* data = dev->data;
    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    int ret;

    /* Dedicate SCB HW resource */
    data->hw_resource.type      = IFX_RSC_SCB;
    data->hw_resource.block_num = config->scb_num;

    /* Configure dt provided device signals when available */
    ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
    if (ret < 0) {
        return (ret);
    }

    data->scb_config = _uart_default_config;

    /* #CUSTOM@NDRS: uart_configure() re-inits from this stored config,
     * so the bit order survives it
     */
    data->scb_config.enableMsbFirst = config->msb_first;

    #if defined(CONFIG_UART_ASYNC_API)
    data->scb_config.rxFifoTriggerLevel = 0;
    data->scb_config.txFifoTriggerLevel = 1;
    #endif

    #if defined(CONFIG_INFINEON_INTC_SYSINTC)
    /* Only interrupt-driven instances install a handler */
    if (IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN)) {
        irq_enable(config->irq_num);
    }
    #endif /* CONFIG_INFINEON_INTC_SYSINTC */

    #if !defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
    /* Connect this SCB to the peripheral clock */
    cy_rslt_t result = ifx_cat1_utils_peri_pclk_assign_divider(config->clk_dst, &data->clock);
    if (result != CY_RSLT_SUCCESS) {
        return (-EIO);
    }

    /* #CUSTOM@NDRS: the Cy_SCB_UART_Init() status is intentionally not checked here;
     * upstream skips irq_enable()/Cy_SCB_UART_Enable() and returns  -ENOTSUP on failure.
     */
    (void) Cy_SCB_UART_Init(base, &data->scb_config, &data->context);
    /* Only interrupt-driven instances install a handler */
    if (IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN)) {
        irq_enable(config->irq_num);
    }
    Cy_SCB_UART_Enable(base);
    #endif /* CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

    #if (CONFIG_SOC_FAMILY_INFINEON_CAT1C && CONFIG_UART_INTERRUPT_DRIVEN && \
        !CONFIG_INFINEON_INTC_SYSINTC)
    /* Enable the UART interrupt */
    enable_sys_int(config->irq_num, config->irq_priority,
                   (void (*)(void const*))(void*)ifx_cat1_uart_irq_handler, &data->obj);
    #endif

    /* Perform initial Uart configuration */
    ret = ifx_cat1_uart_configure(dev, &config->dt_cfg);

    #if defined(CONFIG_UART_ASYNC_API)
    struct ifx_cat1_uart_async* async = &data->async;
    struct ifx_cat1_dma_stream_rx* const dma_rx = &async->dma_rx;
    struct ifx_cat1_dma_stream_tx* const dma_tx = &async->dma_tx;

    async->uart_dev = dev;
    if (dma_rx->dma_dev != NULL) {
        if (!device_is_ready(dma_rx->dma_dev)) {
            return (-ENODEV);
        }

        dma_rx->blk_cfg.source_address   = (uint32_t)&base->RX_FIFO_RD;
        dma_rx->blk_cfg.source_addr_adj  = DMA_ADDR_ADJ_NO_CHANGE;
        dma_rx->blk_cfg.dest_addr_adj    = DMA_ADDR_ADJ_INCREMENT;
        dma_rx->dma_cfg.head_block       = &dma_rx->blk_cfg;
        dma_rx->dma_cfg.user_data        = (void*)dev;
        dma_rx->dma_cfg.dma_callback     = dma_callback_rx_rdy;
        dma_rx->dma_cfg.source_handshake = 0;
    }

    if (dma_tx->dma_dev != NULL) {
        if (!device_is_ready(dma_tx->dma_dev)) {
            return (-ENODEV);
        }

        dma_tx->blk_cfg.dest_address     = (uint32_t)&base->TX_FIFO_WR;
        dma_tx->blk_cfg.source_addr_adj  = DMA_ADDR_ADJ_INCREMENT;
        dma_tx->blk_cfg.dest_addr_adj    = DMA_ADDR_ADJ_NO_CHANGE;
        dma_tx->dma_cfg.head_block       = &dma_tx->blk_cfg;
        dma_tx->dma_cfg.user_data        = (void*)dev;
        dma_tx->dma_cfg.dma_callback     = dma_callback_tx_done;
        dma_tx->dma_cfg.source_handshake = 1;
    }

    ifx_cat1_uart_dma_trigmux_connect(dev);

    k_work_init_delayable(&dma_tx->timeout_work, ifx_cat1_uart_async_tx_timeout);
    k_work_init_delayable(&dma_rx->timeout_work, ifx_cat1_uart_async_rx_timeout);
    #endif /* CONFIG_UART_ASYNC_API */

    /* Interrupt-driven instances are runtime-managed; poll_out drives get/put. */
    if ((ret == 0) && IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN)) {
        ret = pm_device_runtime_enable(dev);
    }

    return (ret);
}

#ifdef CONFIG_PM_DEVICE
static int ifx_cat1_uart_pm_action(struct device const* dev, enum pm_device_action action) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct ifx_cat1_uart_config const* const config = dev->config;
    CySCB_Type* base = config->reg_addr;
    struct ifx_cat1_uart_data* data = dev->data;
    int ret = 0;

    switch (action) {
        case PM_DEVICE_ACTION_SUSPEND :
            /* Refuse mid-TX; gating truncates the frame. With interrupt-driven,
             * arm the TX-done IRQ to wake and retry a tickless suspend; the IRQ
             * handler clears CY_SCB_TX_INTR_UART_DONE. Without it the retry waits
             * for the next scheduled wake - never busy-wait here (idle path).
             */
            if (Cy_SCB_UART_IsTxComplete(base) == false) {
                #ifdef CONFIG_UART_INTERRUPT_DRIVEN
                Cy_SCB_ClearTxInterrupt(base, CY_SCB_TX_INTR_UART_DONE);
                ifx_cat1_uart_tx_done_irq_set(base, true);
                #endif /* CONFIG_UART_INTERRUPT_DRIVEN */
                ret = -EBUSY;
            }
            else {
                #ifdef CONFIG_UART_INTERRUPT_DRIVEN
                /* TX drained: drop the wake interrupt if a prior attempt armed it. */
                ifx_cat1_uart_tx_done_irq_set(base, false);
                #endif /* CONFIG_UART_INTERRUPT_DRIVEN */

                /* Leave enabled for a wakeup source; gating would disable RX DeepSleep wake. */
                if (pm_device_wakeup_is_enabled(dev) == false) {
                    /* Clock gate the block; clock tree left untouched. */
                    data->scb_powered = false;
                    Cy_SCB_UART_Disable(base, NULL);
                }
            }
            break;

        case PM_DEVICE_ACTION_RESUME :
            /* Re-enable the block; configuration is retained. */
            Cy_SCB_UART_Enable(base);
            data->scb_powered = true;
            break;

        #if defined(CONFIG_PM_S2RAM) || defined(CONFIG_PM_DEVICE_POWER_DOMAIN)
        case PM_DEVICE_ACTION_TURN_ON : {
            /*
             * Power was lost: re-init the UART - re-apply pinctrl, re-assign
             * the clock divider, and replay the cached runtime config.
             */
            #if !defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
            cy_rslt_t result;
            #endif /* !CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

            ret = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
            if (ret >= 0) {
                #if !defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
                result = ifx_cat1_utils_peri_pclk_assign_divider(config->clk_dst, &data->clock);
                if (result != CY_RSLT_SUCCESS) {
                    ret = -EIO;
                }
                #endif /* !CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

                if (ret != -EIO) {
                    ret = ifx_cat1_uart_configure(dev, &data->cfg);
                }
            }

            if (ret >= 0) {
                #if defined(CONFIG_UART_ASYNC_API)
                /* DMA trigger routing is lost with power; reconnect it. */
                ifx_cat1_uart_dma_trigmux_connect(dev);
                #endif

                /* Only interrupt-driven instances install a handler */
                if (IS_ENABLED(CONFIG_UART_INTERRUPT_DRIVEN)) {
                    irq_enable(config->irq_num);
                }

                ret = 0;
            }
            break;
        }
        #endif /* CONFIG_PM_S2RAM || CONFIG_PM_DEVICE_POWER_DOMAIN */

        default :
            ret = -ENOTSUP;
            break;
    }

    return (ret);
}
#endif /* CONFIG_PM_DEVICE */

static DEVICE_API(uart, ifx_cat1_uart_driver_api) = {
    .poll_in   = ifx_cat1_uart_poll_in,
    .poll_out  = ifx_cat1_uart_poll_out,
    .err_check = ifx_cat1_uart_err_check,

    #ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
    .configure  = ifx_cat1_uart_configure,
    .config_get = ifx_cat1_uart_config_get,
    #endif /* CONFIG_UART_USE_RUNTIME_CONFIGURE */

    #ifdef CONFIG_UART_INTERRUPT_DRIVEN
    .fifo_fill        = ifx_cat1_uart_fifo_fill,
    .fifo_read        = ifx_cat1_uart_fifo_read,
    .irq_tx_enable    = ifx_cat1_uart_irq_tx_enable,
    .irq_tx_disable   = ifx_cat1_uart_irq_tx_disable,
    .irq_tx_ready     = ifx_cat1_uart_irq_tx_ready,
    .irq_rx_enable    = ifx_cat1_uart_irq_rx_enable,
    .irq_rx_disable   = ifx_cat1_uart_irq_rx_disable,
    .irq_tx_complete  = ifx_cat1_uart_irq_tx_complete,
    .irq_rx_ready     = ifx_cat1_uart_irq_rx_ready,
    .irq_err_enable   = ifx_cat1_uart_irq_err_enable,
    .irq_err_disable  = ifx_cat1_uart_irq_err_disable,
    .irq_is_pending   = ifx_cat1_uart_irq_is_pending,
    .irq_update       = ifx_cat1_uart_irq_update,
    .irq_callback_set = ifx_cat1_uart_irq_callback_set,
    #endif /* CONFIG_UART_INTERRUPT_DRIVEN */

    #if defined(CONFIG_UART_ASYNC_API)
    .callback_set = ifx_cat1_uart_async_callback_set,
    .tx           = ifx_cat1_uart_async_tx,
    .tx_abort     = ifx_cat1_uart_async_tx_abort,
    .rx_enable    = ifx_cat1_uart_async_rx_enable,
    .rx_buf_rsp   = ifx_cat1_uart_async_rx_buf_rsp,
    .rx_disable   = ifx_cat1_uart_async_rx_disable,

    #ifdef CONFIG_UART_WIDE_DATA
    .tx_u16 = ifx_cat1_uart_async_tx_u16,
    .rx_enable_u16 = ifx_cat1_uart_async_rx_enable_u16,
    .rx_buf_rsp_u16 = ifx_cat1_uart_async_rx_buf_rsp_u16,
    #endif /* CONFIG_UART_WIDE_DATA */
    #endif /* CONFIG_UART_ASYNC_API */
};

#if defined(CONFIG_UART_ASYNC_API)

#define UART_DMA_CHANNEL_INIT(index, dir, ch_dir, src_data_size, dst_data_size) \
    .dma_dev     = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(index, dir)),        \
    .dma_channel = DT_INST_DMAS_CELL_BY_NAME(index, dir, channel),              \
    .dma_cfg     = {                                                            \
        .channel_direction    = ch_dir,                                         \
        .source_data_size     = src_data_size,                                  \
        .dest_data_size       = dst_data_size,                                  \
        .source_burst_length  = 1,                                              \
        .dest_burst_length    = 0,                                              \
        .block_count          = 1,                                              \
        .complete_callback_en = 0,                                              \
    },

#define UART_DMA_CHANNEL(index, dir, ch_dir, src_data_size, dst_data_size)      \
    .async.dma_##dir = {COND_CODE_1(                                            \
        DT_INST_DMAS_HAS_NAME(index, dir),                                      \
        (UART_DMA_CHANNEL_INIT(index, dir, ch_dir, src_data_size, dst_data_size)), \
        (NULL))},

#else
#define UART_DMA_CHANNEL(index, dir, ch_dir, src_data_size, dst_data_size)
#endif /* CONFIG_UART_ASYNC_API */

#if ((CONFIG_SOC_FAMILY_INFINEON_CAT1C) && !defined(CONFIG_INFINEON_INTC_SYSINTC))
#define IRQ_INFO(n) \
    .irq_num      = IFX_SCB_INST_SYS_INT(n, SYS_INT_NUM), \
    .irq_priority = IFX_SCB_INST_SYS_INT(n, SYS_INT_PRI)
#else
#define IRQ_INFO(n) .irq_num = IFX_SCB_INST_IRQN(n), .irq_priority = IFX_SCB_INST_IRQ(n, priority)
#endif

#if defined(COMPONENT_CAT1B) || \
    (defined(COMPONENT_CAT1C) && !defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)) || \
    defined(CONFIG_SOC_FAMILY_INFINEON_EDGE)
#define PERI_INFO(n) .clock_peri_group = DT_PROP_BY_IDX(DT_INST_PHANDLE(n, clocks), peri_group, 1),
#else
#define PERI_INFO(n)
#endif

#if (CONFIG_UART_INTERRUPT_DRIVEN)
#define INTERRUPT_DRIVEN_UART_INIT(n, t)                        \
    void uart_handle_events_func_##t##_##n(void) {              \
        ifx_cat1_uart_irq_handler(DEVICE_DT_INST_GET(n));       \
    }                                                           \
                                                                \
    static void ifx_cat1_uart_irq_config_func_##t##_##n(void) { \
        IRQ_CONNECT(IFX_SCB_INST_IRQN(n), IFX_SCB_INST_IRQ(n, priority), \
                    uart_handle_events_func_##t##_##n, DEVICE_DT_INST_GET(n), 0); \
    }

#define CALL_UART_IRQ_CONFIG(n, t) ifx_cat1_uart_irq_config_func_##t##_##n()
#else
#define INTERRUPT_DRIVEN_UART_INIT(n, t)
#define CALL_UART_IRQ_CONFIG(n, t)
#endif

#if defined(CONFIG_SOC_FAMILY_INFINEON_EDGE)
#define UART_PERI_CLOCK_INIT(n)                                 \
    .clock = {                                                  \
        .block = IFX_CAT1_PERIPHERAL_GROUP_ADJUST(              \
                    DT_PROP_BY_IDX(DT_INST_PHANDLE(n, clocks), peri_group, 0), \
                    DT_PROP_BY_IDX(DT_INST_PHANDLE(n, clocks), peri_group, 1), \
                    DT_INST_PROP_BY_PHANDLE(n, clocks, div_type)), \
        .channel = DT_INST_PROP_BY_PHANDLE(n, clocks, channel), \
    },                                                          \
    PERI_INFO(n)
#elif defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
#define UART_PERI_CLOCK_INIT(n)
#else
#define UART_PERI_CLOCK_INIT(n)                                 \
    .clock = {                                                  \
        .block = IFX_CAT1_PERIPHERAL_GROUP_ADJUST(              \
                    DT_PROP_BY_IDX(DT_INST_PHANDLE(n, clocks), peri_group, 1), \
                    DT_INST_PROP_BY_PHANDLE(n, clocks, div_type)), \
        .channel = DT_INST_PROP_BY_PHANDLE(n, clocks, channel), \
    },                                                          \
    PERI_INFO(n)
#endif
#if defined(CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2)
#define CLOCK_GET(n) .clk_dev = DEVICE_DT_GET(DT_PARENT(DT_INST_CLOCKS_CTLR(n))), \
                     .clk_info = IFX_SCB_INST_CLK_PERI_SPEC(n),
#else
#define CLOCK_GET(n)
#endif /* CONFIG_CLOCK_CONTROL_IFX_PERI_CLOCK_V2 */

#define INFINEON_CAT1_UART_INIT(n, t)                           \
    IFX_SCB_ASSERT_SINGLE_MODE(n);                              \
    PINCTRL_DT_INST_DEFINE(n);                                  \
    INTERRUPT_DRIVEN_UART_INIT(n, t)                            \
    static struct ifx_cat1_uart_data ifx_cat1_uart_##t##_##n##_data = { \
        UART_PERI_CLOCK_INIT(n)                                 \
        UART_DMA_CHANNEL(n, tx, MEMORY_TO_PERIPHERAL, 1, 1)     \
        UART_DMA_CHANNEL(n, rx, PERIPHERAL_TO_MEMORY, 1, 1)     \
    };                                                          \
                                                                \
    static int ifx_cat1_uart_init_##t##_##n(struct device const* dev) { \
        CALL_UART_IRQ_CONFIG(n, t);                             \
        return ifx_cat1_uart_init(dev);                         \
    }                                                           \
                                                                \
    PM_DEVICE_DT_INST_DEFINE_FROM(n, IFX_SCB_INST_HW_NODE(n), ifx_cat1_uart_pm_action, \
                                  PM_DEVICE_ISR_SAFE);          \
                                                                \
    static struct ifx_cat1_uart_config DT_CONST ifx_cat1_uart_##t##_##n##_cfg = { \
        .dt_cfg.baudrate  = DT_INST_PROP(n, current_speed),     \
        .dt_cfg.parity    = DT_INST_ENUM_IDX_OR(n, parity, UART_CFG_PARITY_NONE),   \
        .dt_cfg.stop_bits = DT_INST_ENUM_IDX_OR(n, stop_bits, UART_CFG_STOP_BITS_1),\
        .dt_cfg.data_bits = DT_INST_ENUM_IDX_OR(n, data_bits, UART_CFG_DATA_BITS_8),\
        .dt_cfg.flow_ctrl = DT_INST_PROP(n, hw_flow_control),   \
        .pcfg             = PINCTRL_DT_INST_DEV_CONFIG_GET(n),  \
        .reg_addr         = (CySCB_Type*)IFX_SCB_INST_REG_ADDR(n), \
        .clk_dst          = IFX_SCB_INST_CLK_DST(n),            \
        .scb_num          = DT_PROP(IFX_SCB_INST_HW_NODE(n), scb_index), \
        .msb_first        = DT_INST_PROP_OR(n, msb_first, false), \
        CLOCK_GET(n)                                            \
        IRQ_INFO(n)                                             \
    };                                                          \
                                                                \
    DEVICE_DT_INST_DEFINE(n, ifx_cat1_uart_init_##t##_##n, PM_DEVICE_DT_INST_GET(n), \
                          &ifx_cat1_uart_##t##_##n##_data, &ifx_cat1_uart_##t##_##n##_cfg, \
                          PRE_KERNEL_1, CONFIG_SERIAL_INIT_PRIORITY, \
                          &ifx_cat1_uart_driver_api);

DT_INST_FOREACH_STATUS_OKAY_VARGS(IFX_SCB_INST_IF_CHILD, INFINEON_CAT1_UART_INIT, scb)

DT_INST_FOREACH_STATUS_OKAY(IFX_SCB_ASSERT_CHILD)
DT_FOREACH_STATUS_OKAY(infineon_scb, IFX_SCB_ASSERT_HAS_MODE)

/*
 * A board may instead select the mode by overriding the SCB node's own
 * compatible with "infineon,uart". Instance numbering restarts per
 * compatible, hence the token passed to INFINEON_CAT1_UART_INIT() to keep symbol
 * names distinct.
 */
#ifdef CONFIG_UART_INFINEON_DEPRECATED_COMPAT
#warning "devicetree: 'infineon,uart' is deprecated, enable the SCB's 'infineon,scb-uart' child"
#endif
#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT infineon_uart
DT_INST_FOREACH_STATUS_OKAY_VARGS(INFINEON_CAT1_UART_INIT, dep)

#if (__GTEST == 1) /* #CUSTOM@NDRS */
#include "mcu_reg_stub.h"

#define IFX_CAT1_UART_CFG_REG_INIT(n) \
    zephyr_gtest_uart_ifx_cat1_reg_init(DEVICE_DT_GET(DT_DRV_INST(n)), \
                                        &ifx_cat1_uart_dep_##n##_data, \
                                        &ifx_cat1_uart_dep_##n##_cfg);

static void zephyr_gtest_uart_ifx_cat1_reg_init(struct device const* dev,
                                                struct ifx_cat1_uart_data* data,
                                                struct ifx_cat1_uart_config* cfg) {
    int rc;
    uintptr_t base_addr = (uintptr_t)cfg->reg_addr;

    switch (base_addr) {
        case SCB0_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb0_ptr;
            break;
        }

        case SCB1_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb1_ptr;
            break;
        }

        case SCB2_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb2_ptr;
            break;
        }

        case SCB3_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb3_ptr;
            break;
        }

        case SCB4_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb4_ptr;
            break;
        }

        case SCB5_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb5_ptr;
            break;
        }

        case SCB6_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb6_ptr;
            break;
        }

        case SCB7_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb7_ptr;
            break;
        }

        case SCB8_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb8_ptr;
            break;
        }

        case SCB9_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb9_ptr;
            break;
        }

        case SCB10_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb10_ptr;
            break;
        }

        case SCB11_BASE : {
            cfg->reg_addr = (CySCB_Type*)ut_mcu_scb11_ptr;
            break;
        }

        default : {
            break;
        }
    }

    rc = dev->ops.init(dev);
    if (rc == 0) {
        dev->state->initialized = true;
        dev->state->init_res = 0U;
    }
}

void zephyr_gtest_uart_ifx_cat1(void) {
    DT_INST_FOREACH_STATUS_OKAY(IFX_CAT1_UART_CFG_REG_INIT)
}
#endif
