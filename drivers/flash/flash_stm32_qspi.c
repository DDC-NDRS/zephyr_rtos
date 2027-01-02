/*
 * Copyright (c) 2020 Piotr Mienkowski
 * Copyright (c) 2020 Linaro Limited
 * Copyright (c) 2022 Georgij Cernysiov
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT st_stm32_qspi_nor

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/toolchain.h>
#include <zephyr/arch/cpu.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/util.h>
#include <zephyr/cache.h>
#include <soc.h>
#include <stm32_bitops.h>
#include <stm32_cache.h>
#include <string.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/clock_control/stm32_clock_control.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/flash/stm32_flash_api_extensions.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_stm32.h>
#include <zephyr/drivers/gpio.h>

#ifdef CONFIG_USERSPACE
#include <zephyr/syscall.h>
#include <zephyr/internal/syscall_handler.h>
#endif

#if DT_INST_NODE_HAS_PROP(0, spi_bus_width) && \
    (DT_INST_PROP(0, spi_bus_width) == 4)
#define STM32_QSPI_USE_QUAD_IO 1
#else
#define STM32_QSPI_USE_QUAD_IO 0
#endif

#define STM32_QSPI_NODE DT_INST_PARENT(0)
/* Get the base address of the flash from the DTS st,stm32-qspi node */
#define STM32_QSPI_BASE_ADDRESS DT_REG_ADDR_BY_IDX(STM32_QSPI_NODE, 1)

#define STM32_QSPI_RESET_GPIO   DT_INST_NODE_HAS_PROP(0, reset_gpios)

/* Busy (WIP) limit:
 * twice the maximum time the flash reports in SFDP, for the coarse SFDP encoding
 */
#define STM32_QSPI_WIP_MAX_MARGIN 2U

/*
 * Limit for the interrupt that ends a transfer: a fixed part for a late interrupt or a
 * preempting thread, plus the transfer itself at 1 MB/s, far below any usable clock.
 */
#define STM32_QSPI_SYNC_TMO_MS       1000U
#define STM32_QSPI_SYNC_BYTES_PER_MS 1000U

/*
 * Longest wait for a device that is still busy at init. Covers the sector erase of common
 * devices (MT25QL128ABA: 1 s for 64 KB); a chip erase takes minutes and is not waited for.
 */
#define STM32_QSPI_INIT_BUSY_MAX_MS  3000U

/*
 * Status reads after a write enable. The device sets WEL when the chip select of that command
 * rises, so the first read shows it; the others are margin. More reads do not help: a device
 * that ignored the command (busy, not answering) never sets it.
 */
#define STM32_QSPI_WEL_READ_MAX      10U
#define STM32_QSPI_RESET_CMD    DT_INST_PROP(0, reset_cmd)

#include <stm32_ll_dma.h>
#include <stm32_ll_mdma.h>

#include "spi_nor.h"
#include "jesd216.h"

#include <zephyr/logging/log.h>
#include <zephyr/irq.h>
LOG_MODULE_REGISTER(flash_stm32_qspi, CONFIG_FLASH_LOG_LEVEL);

#define STM32_QSPI_FIFO_THRESHOLD       8
#define STM32_QSPI_CLOCK_PRESCALER_MAX  255

#define STM32_QSPI_UNKNOWN_MODE         (0xFF)

#define STM32_QSPI_USE_DMA              DT_NODE_HAS_PROP(DT_INST_PARENT(0), dmas)
#define STM32_QSPI_DMA_THRESHOLD        64      /* Threshold value in bytes for DMA use #CUSTOM@NDRS */

#if DT_HAS_COMPAT_STATUS_OKAY(st_stm32_qspi_nor)

/* In dual-flash mode, total size is twice the size of one flash component */
#define STM32_QSPI_DOUBLE_FLASH         DT_PROP(DT_NODELABEL(quadspi), dual_flash)

#if STM32_QSPI_DOUBLE_FLASH
#define FLASH_REG_FMT "%04x"
#else
#define FLASH_REG_FMT "%02x"
#endif /* STM32_QSPI_DOUBLE_FLASH */

/*
 * A register of the flash device, such as a status register.
 *
 * When dual-flash mode is enabled, this structure contains the value of the actual register of both
 * flash memories. For example, if an instance of this structure is used to hold the value of the
 * status register, 'flash0_val' and 'flash1_val' will be equal respectively to the value of the
 * status register of the first and second flash memory.
 *
 * This structure is packed as it is directly sent/received over the QSPI bus.
 */
struct flash_reg {
    uint8_t flash0_val;

    #if STM32_QSPI_DOUBLE_FLASH
    uint8_t flash1_val;
    #endif /* STM32_QSPI_DOUBLE_FLASH */
} __packed;

/*
 * Sets a bit in a flash register.
 *
 * In dual-flash mode, the value is updated for both flash memories.
 */
static inline void flash_reg_set_for_all(struct flash_reg* reg, uint8_t bitmask) {
    reg->flash0_val |= bitmask;

    #if STM32_QSPI_DOUBLE_FLASH
    reg->flash1_val |= bitmask;
    #endif /* STM32_QSPI_DOUBLE_FLASH */
}

/*
 * Checks if a bit is set in a flash register.
 *
 * In dual-flash mode, this routine returns true if and only if the bit is set for both flash
 * memories.
 */
static inline bool flash_reg_is_set_for_all(struct flash_reg* reg, uint8_t bitmask) {
    bool is_set = ((reg->flash0_val & bitmask) != 0U);

    #if STM32_QSPI_DOUBLE_FLASH
    is_set = is_set && ((reg->flash1_val & bitmask) != 0U);
    #endif /* STM32_QSPI_DOUBLE_FLASH */

    return (is_set);
}

/*
 * Checks if a bit is clear in a flash register.
 *
 * In dual-flash mode, this routine returns true if and only if the bit is clear for both flash
 * memories.
 */
static inline bool flash_reg_is_clear_for_all(struct flash_reg* reg, uint8_t bitmask) {
    bool is_clear = ((reg->flash0_val & bitmask) == 0U);

    #if STM32_QSPI_DOUBLE_FLASH
    is_clear = is_clear && ((reg->flash1_val & bitmask) == 0U);
    #endif /* STM32_QSPI_DOUBLE_FLASH */

    return (is_clear);
}

/*
 * Gets the raw representation of a flash register, as a uint16_t value where the lower byte is the
 * value for the first flash memory and the upper byte is the value for the second flash memory, if
 * any.
 */
static inline uint16_t flash_reg_to_raw(const struct flash_reg* reg) {
    uint16_t raw = reg->flash0_val;

    #if STM32_QSPI_DOUBLE_FLASH
    raw |= (reg->flash1_val << 8);
    #endif /* STM32_QSPI_DOUBLE_FLASH */

    return (raw);
}

#if STM32_QSPI_USE_DMA
#if defined(CONFIG_SOC_SERIES_STM32H7X)
static const uint32_t table_src_size[] = {
    MDMA_SRC_DATASIZE_BYTE,
    MDMA_SRC_DATASIZE_HALFWORD,
    MDMA_SRC_DATASIZE_WORD
};

static const uint32_t table_dst_size[] = {
    MDMA_DEST_DATASIZE_BYTE,
    MDMA_DEST_DATASIZE_HALFWORD,
    MDMA_DEST_DATASIZE_WORD
};

/* Lookup table to set dma priority from the DTS */
static const uint32_t table_priority[] = {
    MDMA_PRIORITY_LOW,
    MDMA_PRIORITY_MEDIUM,
    MDMA_PRIORITY_HIGH,
    MDMA_PRIORITY_VERY_HIGH
};
#endif /* CONFIG_SOC_SERIES_STM32H7X */
#endif /* STM32_QSPI_USE_DMA */

typedef void (*irq_config_func_t)(struct device const* dev);

struct stm32_dma_stream {
    void* reg;                  /* MDMA_TypeDef, DMA_TypeDef */
    struct device const* dev;
    uint32_t channel;
    struct dma_config cfg;
};

struct flash_stm32_qspi_config {
    struct stm32_pclken pclken;
    irq_config_func_t irq_config;
    size_t flash_size;
    uint32_t max_frequency;
    uint8_t cs_high_time;
    const struct pinctrl_dev_config* pcfg;
    #if STM32_QSPI_RESET_GPIO
    const struct gpio_dt_spec reset;
    #endif

    #if DT_NODE_HAS_PROP(DT_INST(0, st_stm32_qspi_nor), jedec_id)
    uint8_t jedec_id[DT_INST_PROP_LEN(0, jedec_id)];
    #endif /* jedec_id */
};

struct flash_stm32_qspi_data {
    QSPI_HandleTypeDef hqspi;
    struct k_sem sem;
    struct k_sem sync;

    #if defined(CONFIG_FLASH_PAGE_LAYOUT)
    struct flash_pages_layout layout;
    #endif
    struct jesd216_erase_type erase_types[JESD216_NUM_ERASE_TYPES];

    /* WIP limits in ms from the SFDP maximum times (0: not reported, no limit) */
    uint32_t wip_max_ms_pp;
    uint32_t wip_max_ms_ers[JESD216_NUM_ERASE_TYPES];
    uint32_t wip_max_ms_ce;

    /* The device reports program/erase failures in its flag status register (SFDP DW14) */
    bool has_flsr;

    /* Number of bytes per page */
    uint16_t page_size;
    enum jesd216_dw15_qer_type qer_type;
    enum jesd216_mode_type mode;
    int cmd_status;
    struct stm32_dma_stream dma;
    uint8_t qspi_write_cmd;
    uint8_t qspi_read_cmd;
    uint8_t qspi_read_cmd_latency;

    /*
     * If set addressed operations should use 32-bit rather than
     * 24-bit addresses.
     */
    bool flag_access_32bit : 1;
};

static QSPI_CommandTypeDef const qspi_cmd_wren = {
    .Instruction     = SPI_NOR_CMD_WREN,
    .InstructionMode = QSPI_INSTRUCTION_1_LINE
};

static int flash_stm32_qspi_mdma_init(struct flash_stm32_qspi_data* dev_data);
static int flash_stm32_qspi_dma_init(struct flash_stm32_qspi_data* dev_data);

static inline void qspi_lock_thread(struct device const* dev) {
    struct flash_stm32_qspi_data* dev_data = dev->data;

    k_sem_take(&dev_data->sem, K_FOREVER);
}

static inline void qspi_unlock_thread(struct device const* dev) {
    struct flash_stm32_qspi_data* dev_data = dev->data;

    k_sem_give(&dev_data->sem);
}

static inline void qspi_set_address_size(struct device const* dev,
                                         QSPI_CommandTypeDef* cmd) {
    struct flash_stm32_qspi_data const* dev_data = dev->data;

    if (dev_data->flag_access_32bit) {
        cmd->AddressSize = QSPI_ADDRESS_32_BITS;
        return;
    }

    cmd->AddressSize = QSPI_ADDRESS_24_BITS;
}

static inline int qspi_prepare_quad_read(struct device const* dev,
                                         QSPI_CommandTypeDef* cmd) {
    struct flash_stm32_qspi_data const* dev_data = dev->data;

    __ASSERT_NO_MSG((dev_data->mode == JESD216_MODE_114) ||
                    (dev_data->mode == JESD216_MODE_144));

    cmd->Instruction = dev_data->qspi_read_cmd;
    cmd->AddressMode = ((dev_data->mode == JESD216_MODE_114)
                            ? QSPI_ADDRESS_1_LINE
                            : QSPI_ADDRESS_4_LINES);
    cmd->DataMode    = QSPI_DATA_4_LINES;
    cmd->DummyCycles = dev_data->qspi_read_cmd_latency;

    return (0);
}

static inline int qspi_prepare_quad_program(struct device const* dev,
                                            QSPI_CommandTypeDef* cmd) {
    struct flash_stm32_qspi_data const* dev_data = dev->data;

    __ASSERT_NO_MSG(dev_data->qspi_write_cmd == SPI_NOR_CMD_PP_1_1_4 ||
                    dev_data->qspi_write_cmd == SPI_NOR_CMD_PP_1_4_4);

    cmd->Instruction = dev_data->qspi_write_cmd;
    #if defined(CONFIG_USE_MICROCHIP_QSPI_FLASH_WITH_STM32)
    /* Microchip QSPI-NOR flash uses the PP_1_1_4 opcode for the PP_1_4_4 operation */
    if (cmd->Instruction == SPI_NOR_CMD_PP_1_4_4) {
        cmd->Instruction = SPI_NOR_CMD_PP_1_1_4;
    }
    #endif /* CONFIG_USE_MICROCHIP_QSPI_FLASH_WITH_STM32 */
    cmd->AddressMode = ((dev_data->qspi_write_cmd == SPI_NOR_CMD_PP_1_1_4)
                        ? QSPI_ADDRESS_1_LINE
                        : QSPI_ADDRESS_4_LINES);
    cmd->DataMode    = QSPI_DATA_4_LINES;
    cmd->DummyCycles = 0;

    return (0);
}

/*
 * Wait for the interrupt that ends a transfer of size bytes. It may never come (lost
 * interrupt, peripheral stopped): give up, free the peripheral and report the failure
 * instead of blocking the caller and everybody waiting for the device lock.
 */
static int qspi_wait_sync(struct device const* dev, size_t size) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    k_timeout_t const tmo = K_MSEC(STM32_QSPI_SYNC_TMO_MS + (size / STM32_QSPI_SYNC_BYTES_PER_MS));
    int ret;

    ret = k_sem_take(&dev_data->sync, tmo);
    if (ret != 0) {
        LOG_ERR("QSPI transfer did not end");
        (void)HAL_QSPI_Abort(&dev_data->hqspi);
        /* A late interrupt must not end the next transfer */
        k_sem_reset(&dev_data->sync);
        return (-ETIMEDOUT);
    }

    return (dev_data->cmd_status);
}

/*
 * Send a command over QSPI bus.
 */
static int qspi_send_cmd(struct device const* dev, QSPI_CommandTypeDef const* cmd) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    HAL_StatusTypeDef hal_sts;

    LOG_DBG("Instruction 0x%x", cmd->Instruction);

    dev_data->cmd_status = 0;

    hal_sts = HAL_QSPI_Command_IT(&dev_data->hqspi, cmd);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to send QSPI instruction", hal_sts);
        return (-EIO);
    }
    LOG_DBG("CCR 0x%x", dev_data->hqspi.Instance->CCR);

    return (qspi_wait_sync(dev, 0U));
}

/*
 * A DMA read into cached memory needs a buffer of whole cache lines: invalidating a line that
 * is shared with other data would discard that data. Other buffers use the interrupt path.
 */
static bool qspi_read_can_use_dma(uint8_t const* data, size_t size) {
    if ((STM32_QSPI_USE_DMA == 0) || (size < STM32_QSPI_DMA_THRESHOLD)) {
        return (false);
    }

    return (!stm32_buf_is_cached((uintptr_t)data, size) ||
            stm32_buf_is_cache_line_aligned((uintptr_t)data, size));
}

/*
 * Perform a read access over QSPI bus.
 */
static int qspi_read_access(struct device const* dev, QSPI_CommandTypeDef* cmd,
                            uint8_t* data, size_t size) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    bool const use_dma = qspi_read_can_use_dma(data, size);
    bool const invd_cache = use_dma && stm32_buf_is_cached((uintptr_t)data, size);
    HAL_StatusTypeDef hal_sts;
    int ret;

    cmd->NbData = size;

    dev_data->cmd_status = 0;

    hal_sts = HAL_QSPI_Command(&dev_data->hqspi, cmd,
                               HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to send QSPI instruction", hal_sts);
        return (-EIO);
    }

    if (use_dma) {
        if (invd_cache) {
            /* A dirty line written back during the transfer would overwrite the new data */
            (void) sys_cache_data_invd_range(data, size);
        }
        hal_sts = HAL_QSPI_Receive_DMA(&dev_data->hqspi, data);
    }
    else {
        hal_sts = HAL_QSPI_Receive_IT(&dev_data->hqspi, data);
    }

    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to read data", hal_sts);
        return (-EIO);
    }

    ret = qspi_wait_sync(dev, size);
    if (invd_cache) {
        /* The CPU may have loaded lines of the buffer speculatively during the transfer */
        (void) sys_cache_data_invd_range(data, size);
    }

    return (ret);
}

/*
 * Perform a write access over QSPI bus.
 */
static int qspi_write_access(struct device const* dev, QSPI_CommandTypeDef* cmd,
                             uint8_t const* data, size_t size) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    HAL_StatusTypeDef hal_sts;

    LOG_DBG("Instruction 0x%x", cmd->Instruction);

    cmd->NbData = size;

    dev_data->cmd_status = 0;

    hal_sts = HAL_QSPI_Command(&dev_data->hqspi, cmd,
                               HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to send QSPI instruction", hal_sts);
        return (-EIO);
    }

    if ((STM32_QSPI_USE_DMA == 1) &&
        (size >= STM32_QSPI_DMA_THRESHOLD)) {
        if (stm32_buf_is_cached((uintptr_t)data, size)) {
            (void) sys_cache_data_flush_range((void*)data, size);
        }
        hal_sts = HAL_QSPI_Transmit_DMA(&dev_data->hqspi, (uint8_t*)data);
    }
    else {
        hal_sts = HAL_QSPI_Transmit_IT(&dev_data->hqspi, (uint8_t*)data);
    }

    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to read data", hal_sts);
        return (-EIO);
    }
    LOG_DBG("CCR 0x%x", dev_data->hqspi.Instance->CCR);

    return (qspi_wait_sync(dev, size));
}

#if defined(CONFIG_FLASH_JESD216_API)
/*
 * Read Serial Flash ID :
 * perform a read access over SPI bus for read Identification (DataMode is already set)
 * and compare to the jedec-id from the DTYS table exists
 */
static int qspi_read_jedec_id(struct device const* dev, uint8_t* id) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    uint8_t data[JESD216_READ_ID_LEN];
    uint32_t dummy_cycles = DT_INST_PROP(0, st_read_id_dummy_cycles);

    QSPI_CommandTypeDef cmd = {
        .Instruction     = JESD216_CMD_READ_ID,
        .AddressSize     = QSPI_ADDRESS_NONE,
        .DummyCycles     = dummy_cycles,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .AddressMode     = QSPI_ADDRESS_NONE,
        .DataMode        = QSPI_DATA_1_LINE,
        .NbData          = JESD216_READ_ID_LEN,
    };

    HAL_StatusTypeDef hal_sts;

    hal_sts = HAL_QSPI_Command(&dev_data->hqspi, &cmd,
                               HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to send QSPI instruction", hal_sts);
        return (-EIO);
    }

    hal_sts = HAL_QSPI_Receive(&dev_data->hqspi, data, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to read data", hal_sts);
        return (-EIO);
    }

    LOG_DBG("Read JESD216-ID");

    dev_data->cmd_status = 0;
    memcpy(id, data, JESD216_READ_ID_LEN);

    return (0);
}
#endif /* CONFIG_FLASH_JESD216_API */

static int qspi_write_unprotect(const struct device* dev) {
    QSPI_CommandTypeDef cmd_unprotect = {
        .Instruction = SPI_NOR_CMD_ULBPR,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
    };
    int ret;

    ret = qspi_send_cmd(dev, &qspi_cmd_wren);
    if (ret != 0) {
            return (ret);
    }

    ret = qspi_send_cmd(dev, &cmd_unprotect);

    return (ret);
}

/*
 * Read Serial Flash Discovery Parameter
 */
static int qspi_read_sfdp(struct device const* dev, off_t addr, void* data,
                          size_t size) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    HAL_StatusTypeDef hal_sts;
    int ret = 0;

    __ASSERT(data != NULL, "null destination");

    LOG_INF("Reading SFDP");

    #if STM32_QSPI_DOUBLE_FLASH
    /*
     * In dual flash mode, reading the SFDP table would cause the parameters from both flash
     * memories to be read (first byte read would be the first SFDP byte from the first flash,
     * second byte read would be the first SFDP byte from the second flash, ...). Both flash
     * memories are expected to be identical so to have identical SFDP. Therefore, the dual
     * flash mode is disabled during the reading to obtain the SFDP from a single flash memory
     * only.
     */
    stm32_reg_modify_bits(&dev_data->hqspi.Instance->CR, QUADSPI_CR_DFM,
                          QSPI_DUALFLASH_DISABLE);
    LOG_DBG("Dual flash mode disabled while reading SFDP");
    #endif /* STM32_QSPI_DOUBLE_FLASH */

    QSPI_CommandTypeDef cmd = {
        .Instruction     = JESD216_CMD_READ_SFDP,
        .Address         = addr,
        .AddressSize     = QSPI_ADDRESS_24_BITS,
        .DummyCycles     = 8,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .AddressMode     = QSPI_ADDRESS_1_LINE,
        .DataMode        = QSPI_DATA_1_LINE,
        .NbData          = size,
    };

    hal_sts = HAL_QSPI_Command(&dev_data->hqspi, &cmd,
                               HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to send SFDP instruction", hal_sts);
        ret = -EIO;
        goto end;
    }

    hal_sts = HAL_QSPI_Receive(&dev_data->hqspi, (uint8_t*)data,
                               HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: Failed to read SFDP", hal_sts);
        ret = -EIO;
        goto end;
    }

    dev_data->cmd_status = 0;

end :
    #if STM32_QSPI_DOUBLE_FLASH
    /* Re-enable the dual flash mode */
    stm32_reg_modify_bits(&dev_data->hqspi.Instance->CR, QUADSPI_CR_DFM, QSPI_DUALFLASH_ENABLE);
    #endif /* STM32_QSPI_DOUBLE_FLASH */

    return (ret);
}

static bool qspi_address_is_valid(struct device const* dev, off_t addr,
                                  size_t size) {
    const struct flash_stm32_qspi_config* dev_cfg = dev->config;
    size_t flash_size = dev_cfg->flash_size;

    return ((addr >= 0) && ((uint64_t)addr + (uint64_t)size <= flash_size));
}

#ifdef CONFIG_FLASH_STM32_NOR_MEMMAP
/* Must be called inside qspi_lock_thread(). */
static int stm32_qspi_set_memory_mapped(const struct device* dev) {
    int ret;
    HAL_StatusTypeDef hal_sts;
    struct flash_stm32_qspi_data* dev_data = dev->data;

    QSPI_CommandTypeDef cmd = {
        .Instruction     = SPI_NOR_CMD_READ,
        .Address         = 0,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .AddressMode     = QSPI_ADDRESS_1_LINE,
        .DataMode        = QSPI_DATA_1_LINE,
    };

    qspi_set_address_size(dev, &cmd);
    if (IS_ENABLED(STM32_QSPI_USE_QUAD_IO)) {
        ret = qspi_prepare_quad_read(dev, &cmd);
        if (ret < 0) {
            return (ret);
        }
    }

    QSPI_MemoryMappedTypeDef mem_mapped = {
        .TimeOutActivation = QSPI_TIMEOUT_COUNTER_DISABLE,
    };

    hal_sts = HAL_QSPI_MemoryMapped(&dev_data->hqspi, &cmd, &mem_mapped);
    if (hal_sts != 0) {
        LOG_ERR("%d: Failed to enable memory mapped", hal_sts);
        return (-EIO);
    }

    LOG_DBG("MemoryMap mode enabled");
    return (0);
}

static bool stm32_qspi_is_memory_mapped(const struct device* dev) {
    struct flash_stm32_qspi_data* dev_data = dev->data;

    return stm32_reg_read_bits(&dev_data->hqspi.Instance->CCR, QUADSPI_CCR_FMODE) ==
                               QUADSPI_CCR_FMODE;
}

static int stm32_qspi_abort(const struct device* dev) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    HAL_StatusTypeDef hal_sts;

    hal_sts = HAL_QSPI_Abort(&dev_data->hqspi);
    if (hal_sts != HAL_OK) {
        LOG_ERR("%d: QSPI abort failed", hal_sts);
        return (-EIO);
    }

    return (0);
}
#endif

static int flash_stm32_qspi_read(struct device const* dev, off_t addr,
                                 void* data, size_t size) {
    bool is_valid;
    int ret;

    is_valid = qspi_address_is_valid(dev, addr, size);
    if (is_valid == false) {
        LOG_DBG("Error: address or size exceeds expected values: "
                "addr 0x%lx, size %zu", (long)addr, size);
        return (-EINVAL);
    }

    /* read non-zero size */
    if (size == 0) {
        return (0);
    }

    #ifdef CONFIG_FLASH_STM32_NOR_MEMMAP
    qspi_lock_thread(dev);

    /* Do reads through memory-mapping instead of indirect */
    if (!stm32_qspi_is_memory_mapped(dev)) {
        ret = stm32_qspi_set_memory_mapped(dev);
        if (ret != 0) {
            LOG_ERR("READ: failed to set memory mapped");
            goto end;
        }
    }

    __ASSERT_NO_MSG(stm32_qspi_is_memory_mapped(dev));

    uintptr_t mmap_addr = STM32_QSPI_BASE_ADDRESS + addr;

    LOG_DBG("Memory-mapped read from 0x%08lx, len %zu", mmap_addr, size);
    memcpy(data, (void*)mmap_addr, size);
    ret = 0;
    goto end;
    #else
    QSPI_CommandTypeDef cmd = {
        .Instruction     = SPI_NOR_CMD_READ,
        .Address         = addr,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .AddressMode     = QSPI_ADDRESS_1_LINE,
        .DataMode        = QSPI_DATA_1_LINE,
    };

    qspi_set_address_size(dev, &cmd);
    if (IS_ENABLED(STM32_QSPI_USE_QUAD_IO)) {
        ret = qspi_prepare_quad_read(dev, &cmd);
        if (ret < 0) {
            return (ret);
        }
    }

    qspi_lock_thread(dev);

    ret = qspi_read_access(dev, &cmd, data, size);
    goto end;
    #endif

end :
    qspi_unlock_thread(dev);

    return (ret);
}

static int qspi_read_status_register(struct device const* dev, uint8_t reg_num,
                                     struct flash_reg* reg) {
    QSPI_CommandTypeDef cmd = {
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .DataMode = QSPI_DATA_1_LINE,
    };

    switch (reg_num) {
        case 1U :
            cmd.Instruction = SPI_NOR_CMD_RDSR;
            break;

        case 2U :
            cmd.Instruction = SPI_NOR_CMD_RDSR2;
            break;

        case 3U :
            cmd.Instruction = SPI_NOR_CMD_RDSR3;
            break;

        default :
            return (-EINVAL);
    }

    return qspi_read_access(dev, &cmd, (uint8_t *)reg, sizeof(*reg));
}

static int qspi_write_status_register(struct device const* dev, uint8_t reg_num,
                                      struct flash_reg* reg) {
    struct flash_stm32_qspi_data* dev_data = dev->data;
    enum jesd216_dw15_qer_type qer_type = dev_data->qer_type;
    size_t size;
    struct flash_reg regs[4] = {0};
    struct flash_reg* regs_p;
    int ret;

    QSPI_CommandTypeDef cmd = {
        .Instruction     = SPI_NOR_CMD_WRSR,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .DataMode        = QSPI_DATA_1_LINE,
    };

    if (reg_num == 1U) {
        size = sizeof(struct flash_reg);
        memcpy(&regs[0], reg, sizeof(struct flash_reg));
        regs_p = &regs[0];
        /* 1 byte write clears SR2, write SR2 as well */
        if (qer_type == JESD216_DW15_QER_S2B1v1) {
            ret = qspi_read_status_register(dev, 2, &regs[1]);
            if (ret < 0) {
                return (ret);
            }
            size += sizeof(struct flash_reg);
        }
    }
    else if (reg_num == 2U) {
        cmd.Instruction = SPI_NOR_CMD_WRSR2;
        size = sizeof(struct flash_reg);
        memcpy(&regs[1], reg, sizeof(struct flash_reg));
        regs_p = &regs[1];
        /* if SR2 write needs SR1 */
        if ((qer_type == JESD216_DW15_QER_VAL_S2B1v1) ||
            (qer_type == JESD216_DW15_QER_VAL_S2B1v4) ||
            (qer_type == JESD216_DW15_QER_VAL_S2B1v5)) {
            ret = qspi_read_status_register(dev, 1, &regs[0]);
            if (ret < 0) {
                return (ret);
            }
            cmd.Instruction = SPI_NOR_CMD_WRSR;
            size += sizeof(struct flash_reg);
            regs_p = &regs[0];
        }
    }
    else if (reg_num == 3U) {
        cmd.Instruction = SPI_NOR_CMD_WRSR3;
        size = sizeof(struct flash_reg);
        memcpy(&regs[2], reg, sizeof(struct flash_reg));
        regs_p = &regs[2];
    }
    else {
        return (-EINVAL);
    }

    ret = qspi_write_access(dev, &cmd, (uint8_t *)regs_p, size);

    return (ret);
}

/*
 * Wait until WIP clears, at most max_ms (0: no limit). One tick is added to the
 * limit so that the tick granularity cannot end a wait that is still in time.
 *
 * The time is taken before the status read: the caller may be scheduled out between the
 * two, and an old busy status judged with a new time would be a false timeout. Only a
 * read that started after the limit and still shows busy is one.
 */
static int qspi_wait_until_ready(struct device const* dev, uint32_t max_ms) {
    struct flash_reg reg;
    int64_t const start = k_uptime_ticks();
    int64_t const max_ticks = (int64_t)k_ms_to_ticks_ceil64(max_ms) + 1;
    int ret;

    do {
        bool const late = (max_ms != 0U) && ((k_uptime_ticks() - start) > max_ticks);

        ret = qspi_read_status_register(dev, 1, &reg);
        if ((ret == 0) && late && !flash_reg_is_clear_for_all(&reg, SPI_NOR_WIP_BIT)) {
            LOG_ERR("Flash busy for more than %u ms", max_ms);
            ret = -ETIMEDOUT;
        }
    } while ((ret == 0) && !flash_reg_is_clear_for_all(&reg, SPI_NOR_WIP_BIT));

    return (ret);
}

/*
 * The WIP bit only tells that a program or erase ended. Devices with a flag status
 * register also tell whether it failed; the error bits stay set until cleared.
 */
static int qspi_check_flsr(struct device const* dev) {
    struct flash_stm32_qspi_data const* dev_data = dev->data;
    uint8_t const err_msk = SPI_NOR_FLSR_ERASE_FAIL | SPI_NOR_FLSR_PROGRAM_FAIL | SPI_NOR_FLSR_PROT_ERROR;
    struct flash_reg reg;
    QSPI_CommandTypeDef cmd = {
        .Instruction     = SPI_NOR_CMD_RDFLSR,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .DataMode        = QSPI_DATA_1_LINE,
    };
    int ret;

    if (!dev_data->has_flsr) {
        return (0);
    }

    ret = qspi_read_access(dev, &cmd, (uint8_t*)&reg, sizeof(reg));
    if ((ret == 0) && !flash_reg_is_clear_for_all(&reg, err_msk)) {
        LOG_ERR("Program or erase failed, flag status 0x%x", flash_reg_to_raw(&reg));
        cmd.Instruction = SPI_NOR_CMD_CLRFLSR;
        cmd.DataMode    = QSPI_DATA_NONE;
        (void)qspi_send_cmd(dev, &cmd);
        ret = -EIO;
    }

    return (ret);
}

/*
 * Limit for a status register write: the shortest erase limit, an erase takes
 * longer than any status register write.
 */
static uint32_t qspi_wip_max_ms_wrsr(struct device const* dev) {
    struct flash_stm32_qspi_data const* dev_data = dev->data;
    uint32_t max_ms = 0U;

    for (uint8_t ei = 0; ei < JESD216_NUM_ERASE_TYPES; ++ei) {
        uint32_t const ers_ms = dev_data->wip_max_ms_ers[ei];

        if ((ers_ms != 0U) && ((max_ms == 0U) || (ers_ms < max_ms))) {
            max_ms = ers_ms;
        }
    }

    return (max_ms);
}

static int flash_stm32_qspi_write(struct device const* dev, off_t addr,
                                  void const* data, size_t size) {
    struct flash_stm32_qspi_data const* dev_data = dev->data;
    int ret = 0;
    size_t page_size = SPI_NOR_PAGE_SIZE << STM32_QSPI_DOUBLE_FLASH;

    if (!qspi_address_is_valid(dev, addr, size)) {
        LOG_DBG("Error: address or size exceeds expected values: "
                "addr 0x%lx, size %zu", (long)addr, size);
        return (-EINVAL);
    }

    /* write non-zero size */
    if (size == 0) {
        return (0);
    }

    QSPI_CommandTypeDef cmd_pp = {
        .Instruction     = SPI_NOR_CMD_PP,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .AddressMode     = QSPI_ADDRESS_1_LINE,
        .DataMode        = QSPI_DATA_1_LINE,
    };

    qspi_set_address_size(dev, &cmd_pp);
    if (IS_ENABLED(STM32_QSPI_USE_QUAD_IO)) {
        ret = qspi_prepare_quad_program(dev, &cmd_pp);
        if (ret < 0) {
            return (ret);
        }
    }

    qspi_lock_thread(dev);

    #ifdef CONFIG_FLASH_STM32_NOR_MEMMAP
    if (stm32_qspi_is_memory_mapped(dev)) {
        /* Abort ongoing transfer to force CS high/BUSY deasserted */
        ret = stm32_qspi_abort(dev);
        if (ret != 0) {
            LOG_ERR("Failed to abort memory-mapped access before write");
            goto end;
        }
    }
    #endif

    while (size > 0) {
        size_t to_write = size;

        /* Don't write more than a page. */
        if (to_write >= page_size) {
            to_write = page_size;
        }

        /* Don't write across a page boundary */
        if (((addr + to_write - 1U) / page_size) != (addr / page_size)) {
            to_write = page_size - (addr % page_size);
        }

        ret = qspi_send_cmd(dev, &qspi_cmd_wren);
        if (ret != 0) {
            break;
        }

        cmd_pp.Address = addr;
        ret = qspi_write_access(dev, &cmd_pp, data, to_write);
        if (ret != 0) {
            break;
        }

        size -= to_write;
        data  = (uint8_t const*)data + to_write;
        addr += to_write;

        ret = qspi_wait_until_ready(dev, dev_data->wip_max_ms_pp);
        if (ret == 0) {
            ret = qspi_check_flsr(dev);
        }

        if (ret != 0) {
            break;
        }
    }
    goto end;

end:
    qspi_unlock_thread(dev);

    return (ret);
}

static int flash_stm32_qspi_erase(struct device const* dev, off_t addr,
                                  size_t size) {
    const struct flash_stm32_qspi_config* dev_cfg = dev->config;
    struct flash_stm32_qspi_data const* dev_data = dev->data;
    bool is_valid;
    int ret = 0;

    is_valid = qspi_address_is_valid(dev, addr, size);
    if (is_valid == false) {
        LOG_DBG("Error: address or size exceeds expected values: "
                "addr 0x%lx, size %zu", (long)addr, size);
        return (-EINVAL);
    }

    /* erase non-zero size */
    if (size == 0) {
        return (0);
    }

    QSPI_CommandTypeDef cmd_erase = {
        .Instruction     = 0,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
        .AddressMode     = QSPI_ADDRESS_1_LINE,
    };

    qspi_set_address_size(dev, &cmd_erase);
    qspi_lock_thread(dev);

    #ifdef CONFIG_FLASH_STM32_NOR_MEMMAP
    if (stm32_qspi_is_memory_mapped(dev)) {
        /* Abort ongoing transfer to force CS high/BUSY deasserted */
        ret = stm32_qspi_abort(dev);
        if (ret != 0) {
            LOG_ERR("Failed to abort memory-mapped access before erase");
            goto end;
        }
    }
    #endif

    while ((size > 0) && (ret == 0)) {
        uint32_t max_ms = 0U;

        cmd_erase.Address = addr;
        ret = qspi_send_cmd(dev, &qspi_cmd_wren);
        if (ret != 0) {
            break;
        }

        if (size == dev_cfg->flash_size) {
            /* chip erase */
            cmd_erase.Instruction = SPI_NOR_CMD_CE;
            cmd_erase.AddressMode = QSPI_ADDRESS_NONE;
            ret = qspi_send_cmd(dev, &cmd_erase);
            size -= dev_cfg->flash_size;
            max_ms = dev_data->wip_max_ms_ce;
        }
        else {
            const struct jesd216_erase_type* erase_types =
                                                dev_data->erase_types;
            const struct jesd216_erase_type* bet = NULL;

            for (uint8_t ei = 0;
                 ei < JESD216_NUM_ERASE_TYPES; ++ei) {
                const struct jesd216_erase_type* etp =
                                        &erase_types[ei];

                if ((etp->exp != 0) &&
                    SPI_NOR_IS_ALIGNED(addr, etp->exp) &&
                    SPI_NOR_IS_ALIGNED(size, etp->exp) &&
                    ((bet == NULL) || (etp->exp > bet->exp))) {
                    bet = etp;
                    cmd_erase.Instruction = bet->cmd;
                    max_ms = dev_data->wip_max_ms_ers[ei];
                }
            }

            if (bet != NULL) {
                ret = qspi_send_cmd(dev, &cmd_erase);
                addr += BIT(bet->exp);
                size -= BIT(bet->exp);
            }
            else {
                LOG_ERR("Can't erase %zu at 0x%lx",
                        size, (long)addr);
                ret = -EINVAL;
            }
        }

        if (ret == 0) {
            ret = qspi_wait_until_ready(dev, max_ms);
        }

        if (ret == 0) {
            ret = qspi_check_flsr(dev);
        }
    }
    goto end;

end :
    qspi_unlock_thread(dev);

    return (ret);
}

static struct flash_parameters const flash_stm32_qspi_parameters = {
    .write_block_size = 1,
    .erase_value = 0xFF
};

static struct flash_parameters const*
flash_stm32_qspi_get_parameters(struct device const* dev) {
    ARG_UNUSED(dev);

    return (&flash_stm32_qspi_parameters);
}

static int flash_stm32_qspi_get_size(const struct device* dev, uint64_t* size) {
    const struct flash_stm32_qspi_config *dev_cfg = dev->config;

    *size = (uint64_t)dev_cfg->flash_size;

    return (0);
}

static void flash_stm32_qspi_isr(struct device const* dev) {
    struct flash_stm32_qspi_data* dev_data = dev->data;

    HAL_QSPI_IRQHandler(&dev_data->hqspi);
}

/* This function is executed in the interrupt context */
#if STM32_QSPI_USE_DMA
#if defined(CONFIG_SOC_SERIES_STM32H7X) /* #CUSTOM@NDRS */
static void qspi_dma_callback(struct device const* dev, void* arg,
                              uint32_t channel, int status) {
    MDMA_HandleTypeDef* hmdma = arg;

    ARG_UNUSED(dev);

    if (status < 0) {
        LOG_ERR("DMA callback error with channel %d.", channel);
    }

    HAL_MDMA_IRQHandler(hmdma);
}
#else
static void qspi_dma_callback(struct device const* dev, void* arg,
                              uint32_t channel, int status) {
    DMA_HandleTypeDef* hdma = arg;

    ARG_UNUSED(dev);

    if (status < 0) {
        LOG_ERR("DMA callback error with channel %d.", channel);
    }

    HAL_DMA_IRQHandler(hdma);
}
#endif
#endif

__weak HAL_StatusTypeDef HAL_DMA_Abort(DMA_HandleTypeDef* hdma) {
    return (HAL_OK);
}

__weak HAL_StatusTypeDef HAL_DMA_Abort_IT(DMA_HandleTypeDef* hdma) {
    return (HAL_OK);
}

/*
 * Transfer Error callback.
 */
void HAL_QSPI_ErrorCallback(QSPI_HandleTypeDef* hqspi) {
    struct flash_stm32_qspi_data* dev_data =
            CONTAINER_OF(hqspi, struct flash_stm32_qspi_data, hqspi);

    LOG_DBG("Enter");

    dev_data->cmd_status = -EIO;

    k_sem_give(&dev_data->sync);
}

/*
 * Command completed callback.
 */
void HAL_QSPI_CmdCpltCallback(QSPI_HandleTypeDef* hqspi) {
    struct flash_stm32_qspi_data* dev_data =
            CONTAINER_OF(hqspi, struct flash_stm32_qspi_data, hqspi);

    k_sem_give(&dev_data->sync);
}

/*
 * Rx Transfer completed callback.
 */
void HAL_QSPI_RxCpltCallback(QSPI_HandleTypeDef* hqspi) {
    struct flash_stm32_qspi_data* dev_data =
            CONTAINER_OF(hqspi, struct flash_stm32_qspi_data, hqspi);

    k_sem_give(&dev_data->sync);
}

/*
 * Tx Transfer completed callback.
 */
void HAL_QSPI_TxCpltCallback(QSPI_HandleTypeDef* hqspi) {
    struct flash_stm32_qspi_data* dev_data =
            CONTAINER_OF(hqspi, struct flash_stm32_qspi_data, hqspi);

    k_sem_give(&dev_data->sync);
}

/*
 * Status Match callback.
 */
void HAL_QSPI_StatusMatchCallback(QSPI_HandleTypeDef* hqspi) {
    struct flash_stm32_qspi_data* dev_data =
            CONTAINER_OF(hqspi, struct flash_stm32_qspi_data, hqspi);

    k_sem_give(&dev_data->sync);
}

/*
 * Timeout callback.
 */
void HAL_QSPI_TimeOutCallback(QSPI_HandleTypeDef* hqspi) {
    struct flash_stm32_qspi_data* dev_data =
            CONTAINER_OF(hqspi, struct flash_stm32_qspi_data, hqspi);

    LOG_DBG("Enter");

    dev_data->cmd_status = -EIO;

    k_sem_give(&dev_data->sync);
}

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
static void flash_stm32_qspi_pages_layout(struct device const* dev,
                                          const struct flash_pages_layout** layout,
                                          size_t* layout_size) {
    struct flash_stm32_qspi_data const* dev_data = dev->data;

    *layout      = &dev_data->layout;
    *layout_size = 1;
}
#endif

#if defined(CONFIG_FLASH_EX_OP_ENABLED)
#if defined(CONFIG_FLASH_STM32_QSPI_GENERIC_READ)
static int flash_stm32_qspi_generic_read(struct device const* dev, QSPI_CommandTypeDef* cmd,
                                         void* out) {
    int ret;

    #ifdef CONFIG_USERSPACE
    QSPI_CommandTypeDef cmd_copy;

    bool syscall_trap = z_syscall_trap();

    if (syscall_trap) {
        K_OOPS(k_usermode_from_copy(&cmd_copy, cmd, sizeof(cmd_copy)));
        cmd = &cmd_copy;

        K_OOPS(K_SYSCALL_MEMORY_WRITE(out, cmd->NbData));
    }
    #endif

    qspi_lock_thread(dev);
    #ifdef CONFIG_FLASH_STM32_NOR_MEMMAP
    if (stm32_qspi_is_memory_mapped(dev)) {
        /* Abort ongoing transfer to force CS high/BUSY deasserted */
        ret = stm32_qspi_abort(dev);
        if (ret != 0) {
            LOG_ERR("Failed to abort memory-mapped access before generic read");
            goto end;
        }
    }
    #endif

    ret = qspi_read_access(dev, cmd, out, cmd->NbData);
    /* No-op jump: keeps "end" used when CONFIG_FLASH_STM32_NOR_MEMMAP is off */
    goto end;

end :
    qspi_unlock_thread(dev);

    return (ret);
}
#endif /* CONFIG_FLASH_STM32_QSPI_GENERIC_READ */

#if defined(CONFIG_FLASH_STM32_QSPI_GENERIC_WRITE)
static int flash_stm32_qspi_generic_write(struct device const* dev, QSPI_CommandTypeDef* cmd,
                                          void* in) {
    int ret;

    #ifdef CONFIG_USERSPACE
    QSPI_CommandTypeDef cmd_copy;

    bool syscall_trap = z_syscall_trap();

    if (syscall_trap) {
        K_OOPS(k_usermode_from_copy(&cmd_copy, cmd, sizeof(cmd_copy)));
        cmd = &cmd_copy;

        K_OOPS(K_SYSCALL_MEMORY_READ(in, cmd->NbData));
    }
    #endif

    qspi_lock_thread(dev);
    #ifdef CONFIG_FLASH_STM32_NOR_MEMMAP
    if (stm32_qspi_is_memory_mapped(dev)) {
        /* Abort ongoing transfer to force CS high/BUSY deasserted */
        ret = stm32_qspi_abort(dev);
        if (ret != 0) {
            LOG_ERR("Failed to abort memory-mapped access before generic write");
            goto end;
        }
    }
    #endif

    ret = qspi_write_access(dev, cmd, in, cmd->NbData);
    /* No-op jump: keeps "end" used when CONFIG_FLASH_STM32_NOR_MEMMAP is off */
    goto end;

end :
    qspi_unlock_thread(dev);

    return (ret);
}
#endif /* CONFIG_FLASH_STM32_QSPI_GENERIC_WRITE */

static int flash_stm32_qspi_ex_op(struct device const* dev, uint16_t code, const uintptr_t cmd,
                                  void* data) {
    switch (code) {
        #if defined(CONFIG_FLASH_STM32_QSPI_GENERIC_READ)
        case FLASH_STM32_QSPI_EX_OP_GENERIC_READ :
            return flash_stm32_qspi_generic_read(dev, (QSPI_CommandTypeDef*)cmd, data);
        #endif

        #if defined(CONFIG_FLASH_STM32_QSPI_GENERIC_WRITE)
        case FLASH_STM32_QSPI_EX_OP_GENERIC_WRITE :
            return flash_stm32_qspi_generic_write(dev, (QSPI_CommandTypeDef*)cmd, data);
        #endif

        default :
            return (-ENOTSUP);
    }
}
#endif /* CONFIG_FLASH_EX_OP_ENABLED */

static DEVICE_API(flash, flash_stm32_qspi_driver_api) = {
    .read           = flash_stm32_qspi_read,
    .write          = flash_stm32_qspi_write,
    .erase          = flash_stm32_qspi_erase,
    .get_parameters = flash_stm32_qspi_get_parameters,
    .get_size       = flash_stm32_qspi_get_size,

    #if defined(CONFIG_FLASH_PAGE_LAYOUT)
    .page_layout = flash_stm32_qspi_pages_layout,
    #endif

    #if defined(CONFIG_FLASH_JESD216_API)
    .sfdp_read     = qspi_read_sfdp,
    .read_jedec_id = qspi_read_jedec_id,
    #endif /* CONFIG_FLASH_JESD216_API */

    #if defined(CONFIG_FLASH_EX_OP_ENABLED)
    .ex_op = flash_stm32_qspi_ex_op,
    #endif
};

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
static int setup_pages_layout(struct device const* dev) {
    const struct flash_stm32_qspi_config* dev_cfg = dev->config;
    struct flash_stm32_qspi_data* data = dev->data;
    const size_t flash_size   = dev_cfg->flash_size;
    uint32_t layout_page_size = data->page_size;
    uint8_t exp = 0;

    /* Find the smallest erase size. */
    for (size_t i = 0; i < ARRAY_SIZE(data->erase_types); ++i) {
        const struct jesd216_erase_type* etp = &data->erase_types[i];

        if ((etp->cmd != 0) &&
            ((exp == 0) || (etp->exp < exp))) {
            exp = etp->exp;
        }
    }

    if (exp == 0) {
        return (-ENOTSUP);
    }

    uint32_t erase_size = BIT(exp);

    /* We need layout page size to be compatible with erase size */
    if ((layout_page_size % erase_size) != 0) {
        LOG_DBG("layout page %u not compatible with erase size %u",
                layout_page_size, erase_size);
        LOG_DBG("erase size will be used as layout page size");
        layout_page_size = erase_size;
    }

    /* Warn but accept layout page sizes that leave inaccessible
     * space.
     */
    if ((flash_size % layout_page_size) != 0) {
        LOG_INF("layout page %u wastes space with device size %zu",
                layout_page_size, flash_size);
    }

    data->layout.pages_size  = layout_page_size;
    data->layout.pages_count = flash_size / layout_page_size;
    LOG_DBG("layout %u x %u By pages", data->layout.pages_count,
                                       data->layout.pages_size);

    return (0);
}
#endif /* CONFIG_FLASH_PAGE_LAYOUT */

static int qspi_program_addr_4b(struct device const* dev, bool write_enable) {
    int ret;

    /* Send write enable command, if required */
    if (write_enable == true) {
        ret = qspi_send_cmd(dev, &qspi_cmd_wren);
        if (ret != 0) {
            return (ret);
        }
    }

    /* Program the flash memory to use 4 bytes addressing */
    QSPI_CommandTypeDef cmd = {
        .Instruction     = SPI_NOR_CMD_4BA,
        .InstructionMode = QSPI_INSTRUCTION_1_LINE,
    };

    /*
     * No need to Read control register afterwards to verify if 4byte addressing mode
     * is enabled as the effect of the command is immediate
     * and the SPI_NOR_CMD_RDCR is vendor-specific :
     * SPI_NOR_4BYTE_BIT is BIT 5 for Macronix and 0 for Micron or Windbond
     * Moreover bit value meaning is also vendor-specific
     */

    return qspi_send_cmd(dev, &cmd);
}

static int qspi_write_enable(struct device const* dev) {
    struct flash_reg reg;
    int ret;

    ret = qspi_send_cmd(dev, &qspi_cmd_wren);
    if (ret) {
        return (ret);
    }

    for (uint8_t cnt = 0U; cnt < STM32_QSPI_WEL_READ_MAX; ++cnt) {
        ret = qspi_read_status_register(dev, 1U, &reg);
        if ((ret != 0) || flash_reg_is_set_for_all(&reg, SPI_NOR_WEL_BIT)) {
            return (ret);
        }
    }

    LOG_ERR("Write enable latch not set");

    return (-EIO);
}

static int qspi_program_quad_io(struct device const* dev) {
    struct flash_stm32_qspi_data* data = dev->data;
    uint8_t qe_reg_num;
    uint8_t qe_bit;
    struct flash_reg reg;
    int ret;

    switch (data->qer_type) {
        case JESD216_DW15_QER_NONE :
            /* no QE bit, device detects reads based on opcode */
            return (0);

        case JESD216_DW15_QER_S1B6 :
            qe_reg_num = 1U;
            qe_bit = BIT(6U);
            break;

        case JESD216_DW15_QER_S2B7 :
            qe_reg_num = 2U;
            qe_bit = BIT(7U);
            break;

        case JESD216_DW15_QER_S2B1v1 :
            __fallthrough;
        case JESD216_DW15_QER_S2B1v4 :
            __fallthrough;
        case JESD216_DW15_QER_S2B1v5 :
            __fallthrough;
        case JESD216_DW15_QER_S2B1v6 :
            qe_reg_num = 2U;
            qe_bit = BIT(1U);
            break;

        default :
            return (-ENOTSUP);
    }

    ret = qspi_read_status_register(dev, qe_reg_num, &reg);
    if (ret < 0) {
        return (ret);
    }

    /* exit early if QE bit is already set */
    if (flash_reg_is_set_for_all(&reg, qe_bit)) {
        return (0);
    }

    flash_reg_set_for_all(&reg, qe_bit);

    ret = qspi_write_enable(dev);
    if (ret < 0) {
        return (ret);
    }

    ret = qspi_write_status_register(dev, qe_reg_num, &reg);
    if (ret < 0) {
        return (ret);
    }

    ret = qspi_wait_until_ready(dev, qspi_wip_max_ms_wrsr(dev));
    if (ret < 0) {
        return (ret);
    }

    /* validate that QE bit is set */
    ret = qspi_read_status_register(dev, qe_reg_num, &reg);
    if (ret < 0) {
        return (ret);
    }

    if (!flash_reg_is_set_for_all(&reg, qe_bit)) {
        LOG_ERR("Status Register %u [0x" FLASH_REG_FMT "] not set", qe_reg_num,
                flash_reg_to_raw(&reg));
        return (-EIO);
    }

    return (ret);
}

/*
 * WIP limits from the maximum times in SFDP DW10 (erase types) and DW11 (page
 * program, chip erase). A time the table does not report stays 0: no limit.
 */
static void spi_nor_process_bfp_wip_max(struct device const* dev,
                                        const struct jesd216_param_header* php,
                                        const struct jesd216_bfp* bfp) {
    struct flash_stm32_qspi_data* data = dev->data;
    struct jesd216_bfp_dw11 dw11;
    int rc;

    memset(data->wip_max_ms_ers, 0, sizeof(data->wip_max_ms_ers));
    data->wip_max_ms_pp = 0U;
    data->wip_max_ms_ce = 0U;

    for (uint8_t ti = 1; ti <= ARRAY_SIZE(data->wip_max_ms_ers); ++ti) {
        uint32_t typ_ms;

        if (data->erase_types[ti - 1].exp != 0) {
            rc = jesd216_bfp_erase_type_times(php, bfp, ti, &typ_ms);
            if (rc > 0) {
                data->wip_max_ms_ers[ti - 1] = STM32_QSPI_WIP_MAX_MARGIN * typ_ms * (uint32_t)rc;
            }
        }
    }

    rc = jesd216_bfp_decode_dw11(php, bfp, &dw11);
    if (rc == 0) {
        data->wip_max_ms_pp = STM32_QSPI_WIP_MAX_MARGIN *
                              DIV_ROUND_UP((uint32_t)dw11.page_prog_us * dw11.typ_max_factor, USEC_PER_MSEC);
        data->wip_max_ms_ce = STM32_QSPI_WIP_MAX_MARGIN * (uint32_t)dw11.chip_erase_ms * dw11.typ_max_factor;
    }
    else {
        LOG_WRN("No SFDP program/erase times: busy waits are not limited");
    }

    LOG_INF("Busy limits: page %u ms, erase %u/%u/%u/%u ms, chip %u ms", data->wip_max_ms_pp,
            data->wip_max_ms_ers[0], data->wip_max_ms_ers[1], data->wip_max_ms_ers[2],
            data->wip_max_ms_ers[3], data->wip_max_ms_ce);
}

static int spi_nor_process_bfp(struct device const* dev,
                               const struct jesd216_param_header* php,
                               const struct jesd216_bfp* bfp) {
    const struct flash_stm32_qspi_config* dev_cfg = dev->config;
    struct flash_stm32_qspi_data* data = dev->data;
    struct jesd216_erase_type* etp = data->erase_types;
    uint8_t addr_mode;
    const size_t flash_size = (size_t)(jesd216_bfp_density(bfp) / 8U) << STM32_QSPI_DOUBLE_FLASH;
    int rc;

    if (flash_size != dev_cfg->flash_size) {
        LOG_ERR("Unexpected flash size: %u", flash_size);
    }

    LOG_INF("%s: %u MiB flash", dev->name, (uint32_t)(flash_size >> 20));

    /* Copy over the erase types, preserving their order.  (The
     * Sector Map Parameter table references them by index.)
     */
    memset(data->erase_types, 0, sizeof(data->erase_types));
    for (uint8_t ti = 1; ti <= ARRAY_SIZE(data->erase_types); ++ti) {
        if (jesd216_bfp_erase(bfp, ti, etp) == 0) {
            /* In dual-flash mode, the erase size is doubled since each erase operation
             * is executed on both flash memories.
             */
            if (IS_ENABLED(STM32_QSPI_DOUBLE_FLASH)) {
                etp->exp++;
            }

            LOG_DBG("Erase %u with %02x",
                    (uint32_t)BIT(etp->exp), etp->cmd);
        }
        ++etp;
    }

    spi_nor_process_bfp_wip_max(dev, php, bfp);

    /* DW14 bit 3: busy can be polled in the flag status register, so the device has one */
    struct jesd216_bfp_dw14 dw14;

    data->has_flsr = false;
    if (jesd216_bfp_decode_dw14(php, bfp, &dw14) == 0) {
        data->has_flsr = ((dw14.poll_options & BIT(1)) != 0U);
    }

    /* An error left from before the reset is not one of the next operation */
    (void)qspi_check_flsr(dev);

    data->page_size = (uint16_t)jesd216_bfp_page_size(php, bfp) << STM32_QSPI_DOUBLE_FLASH;

    LOG_DBG("Page size %u bytes", data->page_size);
    LOG_DBG("Flash size %u bytes", flash_size);

    addr_mode = jesd216_bfp_addrbytes(bfp);
    if (addr_mode == JESD216_SFDP_BFP_DW1_ADDRBYTES_VAL_3B4B) {
        struct jesd216_bfp_dw16 dw16;

        if (jesd216_bfp_decode_dw16(php, bfp, &dw16) == 0) {
            /*
             * According to JESD216, the bit0 of dw16.enter_4ba
             * portion of flash description register 16 indicates
             * if it is enough to use 0xB7 instruction without
             * write enable to switch to 4 bytes addressing mode.
             * If bit 1 is set, a write enable is needed.
             */
            if (dw16.enter_4ba & 0x03) {
                rc = qspi_program_addr_4b(dev, dw16.enter_4ba & 2);
                if (rc == 0) {
                    data->flag_access_32bit = true;
                    LOG_INF("Flash - address mode: 4B");
                }
                else {
                    LOG_ERR("Unable to enter 4B mode: %d\n", rc);
                    return rc;
                }
            }
        }
    }

    if (addr_mode == JESD216_SFDP_BFP_DW1_ADDRBYTES_VAL_4B) {
        data->flag_access_32bit = true;
        LOG_INF("Flash - address mode: 4B");
    }

    /*
     * Only check if the 1-4-4 (i.e. 4READ) or 1-1-4 (QREAD)
     * is supported - other modes are not.
     */
    if (IS_ENABLED(STM32_QSPI_USE_QUAD_IO)) {
        enum jesd216_mode_type const supported_modes[] = {JESD216_MODE_114,
                                                          JESD216_MODE_144};
        struct jesd216_bfp_dw15 dw15;
        struct jesd216_instr res;

        /* reset active mode */
        data->mode = STM32_QSPI_UNKNOWN_MODE;

        /* query supported read modes, begin from the slowest */
        for (size_t i = 0; i < ARRAY_SIZE(supported_modes); ++i) {
            rc = jesd216_bfp_read_support(php, bfp, supported_modes[i], &res);
            if (rc >= 0) {
                LOG_INF("Quad read mode %d instr [0x%x] supported",
                        supported_modes[i], res.instr);

                data->mode = supported_modes[i];
                data->qspi_read_cmd = res.instr;
                data->qspi_read_cmd_latency = res.wait_states;

                if (res.mode_clocks) {
                    data->qspi_read_cmd_latency += res.mode_clocks;
                }
            }
        }

        /* don't continue when there is no supported mode */
        if (data->mode == STM32_QSPI_UNKNOWN_MODE) {
            LOG_ERR("No supported flash read mode found");
            return (-ENOTSUP);
        }

        LOG_INF("Quad read mode %d instr [0x%x] will be used", data->mode, res.instr);

        /* try to decode QE requirement type */
        rc = jesd216_bfp_decode_dw15(php, bfp, &dw15);
        if (rc < 0) {
            /* will use QER from DTS or default (refer to device data) */
            LOG_WRN("Unable to decode QE requirement [DW15]: %d", rc);
        }
        else {
            /* bypass DTS QER value */
            data->qer_type = dw15.qer;
        }

        LOG_INF("QE requirement mode: %x", data->qer_type);

        /* enable QE */
        rc = qspi_program_quad_io(dev);
        if (rc < 0) {
            LOG_ERR("Failed to enable Quad mode: %d", rc);
            return rc;
        }

        LOG_INF("Quad mode enabled");
    }

    return (0);
}

#if STM32_QSPI_RESET_GPIO
static void flash_stm32_qspi_gpio_reset(struct device const* dev) {
    const struct flash_stm32_qspi_config* dev_cfg = dev->config;

    /* Generate RESETn pulse for the flash memory */
    gpio_pin_configure_dt(&dev_cfg->reset, GPIO_OUTPUT_ACTIVE);
    k_msleep(DT_INST_PROP_OR(0, reset_gpios_duration, 1));
    gpio_pin_set_dt(&dev_cfg->reset, 0);
}
#endif

#if STM32_QSPI_RESET_CMD
static int flash_stm32_qspi_send_reset(struct device const* dev) {
    QSPI_CommandTypeDef cmd = {
        .Instruction     = SPI_NOR_CMD_RESET_EN,
        .InstructionMode = QSPI_INSTRUCTION_4_LINES
    };
    int ret;

    /*
     * The device might be in SPI or QPI mode, so to ensure the device is properly reset send
     * the reset commands in both QPI and SPI modes.
     */
    ret = qspi_send_cmd(dev, &cmd);
    if (ret != 0) {
        LOG_ERR("%d: Failed to send RESET_EN", ret);
        return (ret);
    }

    cmd.Instruction = SPI_NOR_CMD_RESET_MEM;
    ret = qspi_send_cmd(dev, &cmd);
    if (ret != 0) {
        LOG_ERR("%d: Failed to send RESET_MEM", ret);
        return (ret);
    }

    cmd.Instruction = SPI_NOR_CMD_RESET_EN;
    cmd.InstructionMode = QSPI_INSTRUCTION_1_LINE;
    ret = qspi_send_cmd(dev, &cmd);
    if (ret != 0) {
        LOG_ERR("%d: Failed to send RESET_EN", ret);
        return ret;
    }

    cmd.Instruction = SPI_NOR_CMD_RESET_MEM;
    ret = qspi_send_cmd(dev, &cmd);
    if (ret != 0) {
        LOG_ERR("%d: Failed to send RESET_MEM", ret);
        return ret;
    }

    LOG_DBG("Send Reset command");

    return (0);
}
#endif

static int flash_stm32_qspi_init(struct device const* dev) {
    const struct flash_stm32_qspi_config* dev_cfg = dev->config;
    struct flash_stm32_qspi_data* dev_data = dev->data;
    uint32_t ahb_clock_freq;
    uint32_t prescaler = 0;
    int ret;

    /* Signals configuration */
    ret = pinctrl_apply_state(dev_cfg->pcfg, PINCTRL_STATE_DEFAULT);
    if (ret < 0) {
        LOG_ERR("QSPI pinctrl setup failed (%d)", ret);
        return (ret);
    }

    #if STM32_QSPI_RESET_GPIO
    flash_stm32_qspi_gpio_reset(dev);
    #endif

    if (IS_ENABLED(STM32_QSPI_USE_DMA)) {
        if (IS_ENABLED(CONFIG_SOC_SERIES_STM32H7X)) {
            ret = flash_stm32_qspi_mdma_init(dev_data);
        }
        else {
            ret = flash_stm32_qspi_dma_init(dev_data);
        }

        if (ret < 0) {
            return (ret);
        }
    }

    /* Clock configuration */
    ret = clock_control_on(DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE),
                           (clock_control_subsys_t)&dev_cfg->pclken);
    if (ret != 0) {
        LOG_DBG("Could not enable QSPI clock");
        return (-EIO);
    }

    ret = clock_control_get_rate(DEVICE_DT_GET(STM32_CLOCK_CONTROL_NODE),
                                 (clock_control_subsys_t)&dev_cfg->pclken,
                                 &ahb_clock_freq);
    if (ret < 0) {
        LOG_DBG("Failed to get AHB clock frequency");
        return (-EIO);
    }

    for (; prescaler <= STM32_QSPI_CLOCK_PRESCALER_MAX; prescaler++) {
        uint32_t clk = ahb_clock_freq / (prescaler + 1);

        if (clk <= dev_cfg->max_frequency) {
            break;
        }
    }

    __ASSERT_NO_MSG(prescaler <= STM32_QSPI_CLOCK_PRESCALER_MAX);
    /* Initialize QSPI HAL */
    dev_data->hqspi.Init.ClockPrescaler = prescaler;
    /* Give a bit position from 0 to 31 to the HAL init minus 1 for the DCR1 reg */
    dev_data->hqspi.Init.FlashSize = find_lsb_set(dev_cfg->flash_size) - 2;
    dev_data->hqspi.Init.ChipSelectHighTime = dev_cfg->cs_high_time - 1;
    #if STM32_QSPI_DOUBLE_FLASH
    dev_data->hqspi.Init.DualFlash = QSPI_DUALFLASH_ENABLE;

    /*
     * When the DTS has <dual-flash>, it means Dual Flash Mode
     * Even in DUAL flash config, the SDFP is read from one single quad-NOR
     * else the magic nb is wrong (0x46465353)
     * So configure the driver to read from the first flash when dual flash
     * mode is temporarily disabled. Note that if BK2_NCS is not connected,
     * it is not possible to read from the second flash when dual flash mode
     * is disabled.
     */
    dev_data->hqspi.Init.FlashID = QSPI_FLASH_ID_1;
    #endif /* STM32_QSPI_DOUBLE_FLASH */

    if (HAL_QSPI_Init(&dev_data->hqspi) != HAL_OK) {
        return (-EIO);
    }

    #if DT_NODE_HAS_PROP(DT_NODELABEL(quadspi), flash_id) && \
        defined(QUADSPI_CR_FSEL)
    /*
     * Some stm32 mcu with quadspi (like stm32l47x or stm32l48x)
     * does not support Dual-Flash Mode
     */
    uint8_t qspi_flash_id = DT_PROP(DT_NODELABEL(quadspi), flash_id);

    if (HAL_QSPI_SetFlashID(&dev_data->hqspi,
                            (qspi_flash_id - 1) << QUADSPI_CR_FSEL_Pos) != HAL_OK) {
        return (-EIO);
    }
    #endif

    /* Initialize semaphores */
    k_sem_init(&dev_data->sem, 1, 1);
    k_sem_init(&dev_data->sync, 0, 1);

    /* Run IRQ init */
    dev_cfg->irq_config(dev);

    /*
     * Only the MCU may have been reset: an erase or program started before goes on in the
     * device, which then answers nothing but status reads. The limits of the SFDP are not
     * known yet. When it stays busy go on: the SFDP check below reports the failure.
     */
    ret = qspi_wait_until_ready(dev, STM32_QSPI_INIT_BUSY_MAX_MS);
    if (ret != 0) {
        LOG_WRN("Device not ready at init: %d", ret);
    }

    #if STM32_QSPI_RESET_CMD
    flash_stm32_qspi_send_reset(dev);
    k_busy_wait(DT_INST_PROP(0, reset_cmd_wait));
    #endif

    /* Run NOR init */
    const uint8_t decl_nph = 2;

    union {
        /* We only process BFP so use one parameter block */
        uint8_t raw[JESD216_SFDP_SIZE(2U)];                     /* @see Use value from decl_nph */
        struct jesd216_sfdp_header sfdp;
    } u_header;
    const struct jesd216_sfdp_header* hp = &u_header.sfdp;

    ret = qspi_read_sfdp(dev, 0, u_header.raw, sizeof(u_header.raw));
    if (ret != 0) {
        LOG_ERR("SFDP read failed: %d", ret);
        return (ret);
    }

    uint32_t magic = jesd216_sfdp_magic(hp);

    if (magic != JESD216_SFDP_MAGIC) {
        LOG_ERR("SFDP magic %08x invalid", magic);
        return (-EINVAL);
    }

    LOG_INF("%s: SFDP v %u.%u AP %x with %u PH", dev->name,
            hp->rev_major, hp->rev_minor, hp->access, 1 + hp->nph);

    const struct jesd216_param_header* php  = hp->phdr;
    const struct jesd216_param_header* phpe = php + MIN(decl_nph, 1 + hp->nph);

    while (php != phpe) {
        uint16_t id = jesd216_param_id(php);

        LOG_INF("PH%u: %04x rev %u.%u: %u DW @ %x",
                (php - hp->phdr), id, php->rev_major, php->rev_minor,
                php->len_dw, jesd216_param_addr(php));

        if (id == JESD216_SFDP_PARAM_ID_BFP) {
            union {
                uint32_t dw[20];
                struct jesd216_bfp bfp;
            } u2_header;
            const struct jesd216_bfp* bfp = &u2_header.bfp;

            ret = qspi_read_sfdp(dev, jesd216_param_addr(php),
                                 (uint8_t*)u2_header.dw,
                                 MIN(sizeof(uint32_t) * php->len_dw, sizeof(u2_header.dw)));
            if (ret == 0) {
                ret = spi_nor_process_bfp(dev, php, bfp);
            }

            if (ret != 0) {
                LOG_ERR("SFDP BFP failed: %d", ret);
                return (ret);
            }
        }
        ++php;
    }

    #if defined(CONFIG_FLASH_PAGE_LAYOUT)
    ret = setup_pages_layout(dev);
    if (ret != 0) {
        LOG_ERR("layout setup failed: %d", ret);
        return (-ENODEV);
    }
    #endif /* CONFIG_FLASH_PAGE_LAYOUT */

    if (IS_ENABLED(DT_INST_PROP(0, requires_ulbpr))) {
        ret = qspi_write_unprotect(dev);
        if (ret != 0) {
            LOG_ERR("write unprotect failed: %d", ret);
        return (-ENODEV);
        }
        LOG_DBG("Write Un-protected");
    }

    #ifdef CONFIG_FLASH_STM32_NOR_MEMMAP
    ret = stm32_qspi_set_memory_mapped(dev);
    if (ret != 0) {
        LOG_ERR("Failed to enable memory-mapped mode: %d", ret);
        return (ret);
    }
    LOG_INF("Memory-mapped NOR quad-flash at 0x%lx (0x%x bytes)",
            (long)(STM32_QSPI_BASE_ADDRESS),
            dev_cfg->flash_size);
    #else
    LOG_INF("NOR quad-flash at 0x%lx (0x%x bytes)",
            (long)(STM32_QSPI_BASE_ADDRESS),
            dev_cfg->flash_size);
    #endif

    return (0);
}

#if STM32_QSPI_USE_DMA
#if defined(CONFIG_SOC_SERIES_STM32H7X)
static int flash_stm32_qspi_mdma_init(struct flash_stm32_qspi_data* dev_data) {
    /*
     * DMA configuration
     * Due to use of QSPI HAL API in current driver,
     * both HAL and Zephyr DMA drivers should be configured.
     * The required configuration for Zephyr DMA driver should only provide
     * the minimum information to inform the DMA slot will be in used and
     * how to route callbacks.
     */
    struct stm32_dma_stream* dma = &dev_data->dma;
    struct dma_config* dma_cfg = &dma->cfg;
    static MDMA_HandleTypeDef hmdma;
    bool is_ready;
    int ret;

    is_ready = device_is_ready(dma->dev);
    if (is_ready == false) {
        LOG_ERR("%s device not ready", dma->dev->name);
        return (-ENODEV);
    }

    /* Proceed to the minimum Zephyr DMA driver init */
    dma_cfg->user_data = &hmdma;
    /* HACK: This field is used to inform driver that it is overridden */
    dma_cfg->linked_channel = STM32_DMA_HAL_OVERRIDE;
    ret = dma_config(dma->dev, dma->channel, dma_cfg);
    if (ret != 0) {
        return (ret);
    }

    /* Proceed to the HAL DMA driver init */
    if (dma_cfg->source_data_size != dma_cfg->dest_data_size) {
        LOG_ERR("Source and destination data sizes not aligned");
        return (-EINVAL);
    }

    int index = find_lsb_set(dma_cfg->source_data_size) - 1;
    if (index < ARRAY_SIZE(table_src_size) &&
        index < ARRAY_SIZE(table_dst_size)) {
        hmdma.Init.SourceDataSize = table_src_size[index];
        hmdma.Init.DestDataSize   = table_dst_size[index];
    }
    else {
        LOG_ERR("Invalid data size");
        return (-EINVAL);
    }

    hmdma.Init.Request             = MDMA_REQUEST_SW;
    hmdma.Init.TransferTriggerMode = MDMA_BLOCK_TRANSFER;
    hmdma.Init.Priority            = table_priority[dma_cfg->channel_priority];
    hmdma.Init.Endianness          = MDMA_LITTLE_ENDIANNESS_PRESERVE;
    hmdma.Init.SourceInc           = MDMA_SRC_INC_DISABLE;
    hmdma.Init.DestinationInc      = MDMA_DEST_INC_DISABLE;
    hmdma.Init.DataAlignment       = MDMA_DATAALIGN_RIGHT;
    hmdma.Init.SourceBurst         = MDMA_SOURCE_BURST_SINGLE;
    hmdma.Init.DestBurst           = MDMA_DEST_BURST_SINGLE;
    hmdma.Init.BufferTransferLength = 0;
    hmdma.Init.SourceBlockAddressOffset = 0;
    hmdma.Init.DestBlockAddressOffset = 0;

    hmdma.Instance = LL_MDMA_GET_CHANNEL_INSTANCE(dma->reg, dma->channel);

    /* Initialize DMA HAL */
    __HAL_LINKDMA(&dev_data->hqspi, hmdma, hmdma);
    if (HAL_MDMA_Init(&hmdma) != HAL_OK) {
        return (-EIO);
    }

    return (ret);
}

static int flash_stm32_qspi_dma_init(struct flash_stm32_qspi_data* dev_data) {
    ARG_UNUSED(dev_data);

    return (-ENOTSUP);
}

#else
static int flash_stm32_qspi_mdma_init(struct flash_stm32_qspi_data* dev_data) {
    ARG_UNUSED(dev_data);

    return (-ENOTSUP);
}

static int flash_stm32_qspi_dma_init(struct flash_stm32_qspi_data* dev_data) {
    /*
     * DMA configuration
     * Due to use of QSPI HAL API in current driver,
     * both HAL and Zephyr DMA drivers should be configured.
     * The required configuration for Zephyr DMA driver should only provide
     * the minimum information to inform the DMA slot will be in used and
     * how to route callbacks.
     */
    struct stm32_dma_stream* dma = &dev_data->dma;
    struct dma_config* dma_cfg = &dma->cfg;
    static DMA_HandleTypeDef hdma;
    int ret;

    if (!device_is_ready(dma->dev)) {
        LOG_ERR("%s device not ready", dma->dev->name);
        return (-ENODEV);
    }

    /* Proceed to the minimum Zephyr DMA driver init */
    dma_cfg->user_data = &hdma;
    dma_cfg->channel_direction = PERIPHERAL_TO_MEMORY;
    /* HACK: This field is used to inform driver that it is overridden */
    dma_cfg->linked_channel = STM32_DMA_HAL_OVERRIDE;
    ret = dma_config(dma->dev, dma->channel, dma_cfg);
    if (ret != 0) {
        return (ret);
    }

    ret = dma_stm32_zcfg_to_halcfg(dev_data->dma.dev, dma_cfg, &hdma.Init,
                                   DMA_ADDR_ADJ_NO_CHANGE, DMA_ADDR_ADJ_INCREMENT);
    if (ret < 0) {
        return (ret);
    }

    hdma.Instance = STM32_DMA_GET_INSTANCE(dev_data->dma.reg, dev_data->dma.channel);


    /* Initialize DMA HAL */
    __HAL_LINKDMA(&dev_data->hqspi, hdma, hdma);
    if (HAL_DMA_Init(&hdma) != HAL_OK) {
        return (-EIO);
    }

    return (ret);
}
#endif /* CONFIG_SOC_SERIES_STM32H7X */
#else
static int flash_stm32_qspi_mdma_init(struct flash_stm32_qspi_data* dev_data) {
    ARG_UNUSED(dev_data);

    return (-ENOTSUP);
}

static int flash_stm32_qspi_dma_init(struct flash_stm32_qspi_data* dev_data) {
    ARG_UNUSED(dev_data);

    return (-ENOTSUP);
}
#endif /* STM32_QSPI_USE_DMA */

#define DMA_CHANNEL_CONFIG(node, dir)                                   \
    DT_DMAS_CELL_BY_NAME(node, dir, channel_config)

#define QSPI_DMA_CHANNEL_INIT(node, dir)                                \
    .dev = DEVICE_DT_GET(DT_DMAS_CTLR(node)),                           \
    .channel = DT_DMAS_CELL_BY_NAME(node, dir, channel),                \
    .reg = (void*)DT_REG_ADDR(                                          \
                            DT_PHANDLE_BY_NAME(node, dmas, dir)),       \
    .cfg = {                                                            \
        .dma_slot         = DT_DMAS_CELL_BY_NAME(node, dir, slot),      \
        .source_data_size = STM32_DMA_CONFIG_PERIPHERAL_DATA_SIZE(      \
                                DMA_CHANNEL_CONFIG(node, dir)),         \
        .dest_data_size   = STM32_DMA_CONFIG_MEMORY_DATA_SIZE(          \
                                DMA_CHANNEL_CONFIG(node, dir)),         \
        .channel_priority = STM32_DMA_CONFIG_PRIORITY(                  \
                                DMA_CHANNEL_CONFIG(node, dir)),         \
        .dma_callback     = qspi_dma_callback,                          \
    },

#define QSPI_DMA_CHANNEL(node, dir)                                     \
    .dma = {                                                            \
        COND_CODE_1(DT_DMAS_HAS_NAME(node, dir),                        \
                (QSPI_DMA_CHANNEL_INIT(node, dir)),                     \
                (NULL))                                                 \
        },

static void flash_stm32_qspi_irq_config_func(struct device const* dev);

#define DT_WRITEOC_PROP_OR(inst, default_value)                                         \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, writeoc),                                   \
                (_CONCAT(SPI_NOR_CMD_, DT_STRING_TOKEN(DT_DRV_INST(inst), writeoc))),   \
                ((default_value)))

#define DT_QER_PROP_OR(inst, default_value)                                             \
    COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, quad_enable_requirements),                  \
                (_CONCAT(JESD216_DW15_QER_VAL_,                                         \
                         DT_STRING_TOKEN(DT_DRV_INST(inst), quad_enable_requirements))),\
                ((default_value)))

#define STM32_QSPI_NODE DT_INST_PARENT(0)

PINCTRL_DT_DEFINE(STM32_QSPI_NODE);

static struct flash_stm32_qspi_config DT_CONST flash_stm32_qspi_cfg = {
    .pclken = STM32_CLOCK_INFO(0, STM32_QSPI_NODE),
    .irq_config    = flash_stm32_qspi_irq_config_func,
    .flash_size    = (DT_INST_PROP(0, size) / 8) << STM32_QSPI_DOUBLE_FLASH,
    .max_frequency = DT_INST_PROP(0, qspi_max_frequency),
    .cs_high_time  = DT_INST_PROP(0, cs_high_time),
    .pcfg          = PINCTRL_DT_DEV_CONFIG_GET(STM32_QSPI_NODE),
    #if STM32_QSPI_RESET_GPIO
    .reset = GPIO_DT_SPEC_INST_GET(0, reset_gpios),
    #endif
    #if DT_NODE_HAS_PROP(DT_INST(0, st_stm32_qspi_nor), jedec_id)
    .jedec_id = DT_INST_PROP(0, jedec_id),
    #endif  /* jedec_id */
};

static struct flash_stm32_qspi_data flash_stm32_qspi_dev_data = {
    .hqspi = {
        .Instance = (QUADSPI_TypeDef*)DT_REG_ADDR(STM32_QSPI_NODE),
        .Init = {
            .FifoThreshold  = STM32_QSPI_FIFO_THRESHOLD,
            .SampleShifting = DT_PROP(STM32_QSPI_NODE, ssht_enable)
                ? QSPI_SAMPLE_SHIFTING_HALFCYCLE
                : QSPI_SAMPLE_SHIFTING_NONE,
            .ChipSelectHighTime = QSPI_CS_HIGH_TIME_1_CYCLE,
            .ClockMode = QSPI_CLOCK_MODE_0,
        },
    },
    .qer_type       = DT_QER_PROP_OR(0, JESD216_DW15_QER_VAL_S1B6),
    .qspi_write_cmd = DT_WRITEOC_PROP_OR(0, SPI_NOR_CMD_PP_1_4_4),
    QSPI_DMA_CHANNEL(STM32_QSPI_NODE, tx_rx)
};

DEVICE_DT_INST_DEFINE(0, flash_stm32_qspi_init, NULL,
                      &flash_stm32_qspi_dev_data, &flash_stm32_qspi_cfg,
                      POST_KERNEL, CONFIG_FLASH_INIT_PRIORITY,
                      &flash_stm32_qspi_driver_api);

static void flash_stm32_qspi_irq_config_func(struct device const* dev) {
    IRQ_CONNECT(DT_IRQN(STM32_QSPI_NODE), DT_IRQ(STM32_QSPI_NODE, priority),
                flash_stm32_qspi_isr, DEVICE_DT_INST_GET(0), 0);
    irq_enable(DT_IRQN(STM32_QSPI_NODE));
}

#endif
