/*
 * Copyright (c) 2017 Google LLC.
 * Copyright (c) 2024 Gerson Fernando Budke <nandojve@gmail.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT atmel_sam0_uart

#include <zephyr/device.h>
#include <errno.h>
#include <zephyr/init.h>
#include <zephyr/sys/__assert.h>
#include <soc.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/pinctrl.h>
#include <string.h>
#include <zephyr/irq.h>

#ifndef SERCOM_USART_CTRLA_MODE_USART_INT_CLK
#define SERCOM_USART_CTRLA_MODE_USART_INT_CLK SERCOM_USART_CTRLA_MODE(0x1)
#endif

/* #CUSTOM@NDRS : Use GCLK1 as clock source instead of GCLK0 */

/*
 * Interrupt error flag is not supported in devices with
 * SERCOM revision 0x102
 */
#if (REV_SERCOM == 0x102)
#define SAM0_SERCOM_HAS_ERROR_FLAGS 0
#else
#define SAM0_SERCOM_HAS_ERROR_FLAGS 1
#endif

/* Device constant configuration parameters */
struct uart_sam0_dev_cfg {
    SercomUsart* regs;
    uint32_t baudrate;
    uint32_t pads;
    bool     collision_detect;

    volatile uint32_t* mclk;
    uint32_t mclk_mask;
    uint32_t gclk_gen;
    uint16_t gclk_id;

    #if (CONFIG_UART_INTERRUPT_DRIVEN || CONFIG_UART_SAM0_ASYNC)
    void (*irq_config_func)(const struct device* dev);
    #endif

    #if CONFIG_UART_SAM0_ASYNC
    const struct device* dma_dev;
    uint8_t tx_dma_request;
    uint8_t tx_dma_channel;
    uint8_t rx_dma_request;
    uint8_t rx_dma_channel;
    #endif

    const struct pinctrl_dev_config* pcfg;
};

/* Device run time data */
struct uart_sam0_dev_data {
    struct uart_config config_cache;

    #ifdef CONFIG_UART_INTERRUPT_DRIVEN
    uart_irq_callback_user_data_t cb;
    void* cb_data;
    uint8_t txc_cache;
    #endif

    #if CONFIG_UART_SAM0_ASYNC
    const struct device* dev;
    const struct uart_sam0_dev_cfg* cfg;

    uart_callback_t async_cb;
    void* async_cb_data;

    struct k_work_delayable tx_timeout_work;
    uint8_t const* tx_buf;
    size_t tx_len;

    struct k_work_delayable rx_timeout_work;
    size_t   rx_timeout_time;
    size_t   rx_timeout_chunk;
    uint32_t rx_timeout_start;
    uint8_t* rx_buf;
    size_t   rx_len;
    size_t   rx_processed_len;
    uint8_t* rx_next_buf;
    size_t   rx_next_len;
    bool     rx_waiting_for_irq;
    bool     rx_timeout_from_isr;
    #endif
};

static void wait_synchronization(SercomUsart* const usart) {
    #if defined(SERCOM_USART_SYNCBUSY_MASK)
    /* SYNCBUSY is a register */
    while ((usart->SYNCBUSY.reg & SERCOM_USART_SYNCBUSY_MASK) != 0) {
        /* pass */
    }
    #elif defined(SERCOM_USART_STATUS_SYNCBUSY)
    /* SYNCBUSY is a bit */
    while ((usart->STATUS.reg & SERCOM_USART_STATUS_SYNCBUSY) != 0) {
        /* pass */
    }
    #else
    #error Unsupported device
    #endif
}

static int uart_sam0_set_baudrate(SercomUsart* const usart, uint32_t baudrate,
                                  uint32_t clk_freq_hz) {
    uint64_t tmp;
    uint16_t baud;
    int ret;

    tmp = (uint64_t)baudrate << 20;
    tmp = (tmp + (clk_freq_hz >> 1)) / clk_freq_hz;

    /* Verify that the calculated result is within range */
    if ((tmp < 1) || (tmp > UINT16_MAX)) {
        ret = (-ERANGE);
    }
    else {
        baud = (65536 - (uint16_t)tmp);
        usart->BAUD.reg = baud;
        wait_synchronization(usart);
        ret = 0;
    }

    return (ret);
}

#if CONFIG_UART_SAM0_ASYNC

static void uart_sam0_dma_tx_done(const struct device* dma_dev, void* arg,
                                  uint32_t id, int error_code) {
    ARG_UNUSED(dma_dev);
    ARG_UNUSED(id);
    ARG_UNUSED(error_code);

    struct uart_sam0_dev_data* const dev_data = (struct uart_sam0_dev_data* const)arg;
    const struct uart_sam0_dev_cfg* const cfg = dev_data->cfg;
    SercomUsart* const regs = cfg->regs;

    regs->INTENSET.reg = SERCOM_USART_INTENSET_TXC;
}

static int uart_sam0_tx_halt(struct uart_sam0_dev_data* dev_data) {
    const struct uart_sam0_dev_cfg* const cfg = dev_data->cfg;
    unsigned int key = irq_lock();
    size_t tx_active = dev_data->tx_len;
    struct dma_status st;
    int ret;

    struct uart_event evt = {
        .type = UART_TX_ABORTED,
        .data.tx = {
            .buf = dev_data->tx_buf,
            .len = 0U,
        },
    };

    dev_data->tx_buf = NULL;
    dev_data->tx_len = 0U;

    dma_stop(cfg->dma_dev, cfg->tx_dma_channel);

    irq_unlock(key);

    if (dma_get_status(cfg->dma_dev, cfg->tx_dma_channel, &st) == 0) {
        evt.data.tx.len = (tx_active - st.pending_length);
    }

    if (tx_active) {
        if (dev_data->async_cb != NULL) {
            dev_data->async_cb(dev_data->dev,
                               &evt, dev_data->async_cb_data);
        }

        ret = 0;
    }
    else {
        ret = -EINVAL;
    }

    return (ret);
}

static void uart_sam0_tx_timeout(struct k_work* work) {
    struct k_work_delayable* dwork = k_work_delayable_from_work(work);
    struct uart_sam0_dev_data* dev_data = CONTAINER_OF(dwork,
                                                       struct uart_sam0_dev_data, tx_timeout_work);

    uart_sam0_tx_halt(dev_data);
}

static void uart_sam0_notify_rx_processed(struct uart_sam0_dev_data* dev_data,
                                          size_t processed) {
    if (dev_data->async_cb != NULL) {
        if (dev_data->rx_processed_len != processed) {
            struct uart_event evt = {
                .type = UART_RX_RDY,
                .data.rx = {
                    .buf    = dev_data->rx_buf,
                    .offset = dev_data->rx_processed_len,
                    .len    = (processed - dev_data->rx_processed_len),
                },
            };

            dev_data->rx_processed_len = processed;

            dev_data->async_cb(dev_data->dev,
                               &evt, dev_data->async_cb_data);
        }
    }
}

static void uart_sam0_dma_rx_done(const struct device* dma_dev, void* arg,
                                  uint32_t id, int error_code) {
    ARG_UNUSED(dma_dev);
    ARG_UNUSED(id);
    ARG_UNUSED(error_code);

    struct uart_sam0_dev_data* const dev_data = arg;
    const struct device* dev = dev_data->dev;
    const struct uart_sam0_dev_cfg* const cfg = dev_data->cfg;
    SercomUsart* const regs = cfg->regs;
    unsigned int key;

    key = irq_lock();
    if (dev_data->rx_len != 0U) {
        uart_sam0_notify_rx_processed(dev_data, dev_data->rx_len);

        if (dev_data->async_cb != NULL) {
            struct uart_event evt = {
                .type = UART_RX_BUF_RELEASED,
                .data.rx_buf = {
                    .buf = dev_data->rx_buf,
                },
            };

            dev_data->async_cb(dev, &evt, dev_data->async_cb_data);
        }

        /* No next buffer, so end the transfer */
        if (dev_data->rx_next_len == 0U) {
            dev_data->rx_buf = NULL;
            dev_data->rx_len = 0U;

            if (dev_data->async_cb != NULL) {
                struct uart_event evt = {
                    .type = UART_RX_DISABLED,
                };

                dev_data->async_cb(dev, &evt, dev_data->async_cb_data);
            }
        }
        else {
            dev_data->rx_buf           = dev_data->rx_next_buf;
            dev_data->rx_len           = dev_data->rx_next_len;
            dev_data->rx_next_buf      = NULL;
            dev_data->rx_next_len      = 0U;
            dev_data->rx_processed_len = 0U;

            dma_reload(cfg->dma_dev, cfg->rx_dma_channel,
                       (uint32_t)(&(regs->DATA.reg)),
                       (uint32_t)dev_data->rx_buf, dev_data->rx_len);

            /*
             * If there should be a timeout, handle starting the DMA in the
             * ISR, since reception resets it and DMA completion implies
             * reception.  This also catches the case of DMA completion during
             * timeout handling.
             */
            if (dev_data->rx_timeout_time != SYS_FOREVER_US) {
                dev_data->rx_waiting_for_irq = true;
                regs->INTENSET.reg = SERCOM_USART_INTENSET_RXC;
            }
            else {
                /* Otherwise, start the transfer immediately. */
                dma_start(cfg->dma_dev, cfg->rx_dma_channel);

                struct uart_event evt = {
                    .type = UART_RX_BUF_REQUEST,
                };

                dev_data->async_cb(dev, &evt, dev_data->async_cb_data);
            }
        }
    }

    irq_unlock(key);
}

static void uart_sam0_rx_timeout(struct k_work* work) {
    struct k_work_delayable* dwork = k_work_delayable_from_work(work);
    struct uart_sam0_dev_data* dev_data = CONTAINER_OF(dwork,
                                                       struct uart_sam0_dev_data, rx_timeout_work);
    const struct uart_sam0_dev_cfg* const cfg = dev_data->cfg;
    SercomUsart* const regs = cfg->regs;
    struct dma_status st;
    unsigned int key;

    key = irq_lock();
    if (dev_data->rx_len != 0U) {
        /*
         * Stop the DMA transfer and restart the interrupt read
         * component (so the timeout restarts if there's still data).
         * However, just ignore it if the transfer has completed (nothing
         * pending) that means the DMA ISR is already pending, so just let
         * it handle things instead when we re-enable IRQs.
         */
        dma_stop(cfg->dma_dev, cfg->rx_dma_channel);
        if ((dma_get_status(cfg->dma_dev, cfg->rx_dma_channel, &st) == 0) &&
            (st.pending_length == 0U)) {
            /* pass */
        }
        else {
            uint8_t* rx_dma_start = ((dev_data->rx_buf + dev_data->rx_len) - st.pending_length);
            size_t   rx_processed = (rx_dma_start - dev_data->rx_buf);

            /*
             * We know we still have space, since the above will catch the
             * empty buffer, so always restart the transfer.
             */
            dma_reload(cfg->dma_dev, cfg->rx_dma_channel,
                       (uint32_t)(&(regs->DATA.reg)),
                       (uint32_t)rx_dma_start,
                       (dev_data->rx_len - rx_processed));

            dev_data->rx_waiting_for_irq = true;
            regs->INTENSET.reg = SERCOM_USART_INTENSET_RXC;

            /*
             * Never do a notify on a timeout started from the ISR: timing
             * granularity means the first timeout can be in the middle
             * of reception but still have the total elapsed time exhausted.
             * So we require a timeout chunk with no data seen at all
             * (i.e. no ISR entry).
             */
            if (dev_data->rx_timeout_from_isr == true) {
                dev_data->rx_timeout_from_isr = false;
                k_work_reschedule(&dev_data->rx_timeout_work,
                                  K_USEC(dev_data->rx_timeout_chunk));
            }
            else {
                uint32_t now     = (USEC_PER_MSEC * k_uptime_get_32());
                uint32_t elapsed = (now - dev_data->rx_timeout_start);

                if (elapsed >= dev_data->rx_timeout_time) {
                    /*
                     * No time left, so call the handler, and let the ISR
                     * restart the timeout when it sees data.
                     */
                    uart_sam0_notify_rx_processed(dev_data, rx_processed);
                }
                else {
                    /*
                     * Still have time left, so start another timeout.
                     */
                    uint32_t remaining = MIN((dev_data->rx_timeout_time - elapsed),
                                             dev_data->rx_timeout_chunk);

                    k_work_reschedule(&dev_data->rx_timeout_work,
                                      K_USEC(remaining));
                }
            }
        }
    }

    irq_unlock(key);
}

#endif

#ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
static int uart_sam0_configure(const struct device* dev,
                               const struct uart_config* new_cfg) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    struct uart_sam0_dev_data* const dev_data = dev->data;
    SercomUsart* const usart = cfg->regs;
    int ret;

    wait_synchronization(usart);

    usart->CTRLA.bit.ENABLE = 0;
    wait_synchronization(usart);

    if (new_cfg->flow_ctrl != UART_CFG_FLOW_CTRL_NONE) {
        /* Flow control not yet supported though in principle possible
         * on this soc family.
         */
        return (-ENOTSUP);
    }

    dev_data->config_cache.flow_ctrl = new_cfg->flow_ctrl;

    SERCOM_USART_CTRLA_Type CTRLA_temp = usart->CTRLA;
    SERCOM_USART_CTRLB_Type CTRLB_temp = usart->CTRLB;

    switch (new_cfg->parity) {
        case UART_CFG_PARITY_NONE :
            CTRLA_temp.bit.FORM = 0x00;
            break;

        case UART_CFG_PARITY_ODD :
            CTRLA_temp.bit.FORM  = 0x01;
            CTRLB_temp.bit.PMODE = 1;
            break;

        case UART_CFG_PARITY_EVEN :
            CTRLA_temp.bit.FORM  = 0x01;
            CTRLB_temp.bit.PMODE = 0;
            break;

        default :
            return (-ENOTSUP);
    }

    dev_data->config_cache.parity = new_cfg->parity;

    switch (new_cfg->stop_bits) {
        case UART_CFG_STOP_BITS_1 :
            CTRLB_temp.bit.SBMODE = 0;
            break;

        case UART_CFG_STOP_BITS_2 :
            CTRLB_temp.bit.SBMODE = 1;
            break;

        default :
            return (-ENOTSUP);
    }

    dev_data->config_cache.stop_bits = new_cfg->stop_bits;

    switch (new_cfg->data_bits) {
        case UART_CFG_DATA_BITS_5 :
            CTRLB_temp.bit.CHSIZE = 0x05;
            break;

        case UART_CFG_DATA_BITS_6 :
            CTRLB_temp.bit.CHSIZE = 0x06;
            break;

        case UART_CFG_DATA_BITS_7 :
            CTRLB_temp.bit.CHSIZE = 0x07;
            break;

        case UART_CFG_DATA_BITS_8 :
            CTRLB_temp.bit.CHSIZE = 0x00;
            break;

        case UART_CFG_DATA_BITS_9 :
            CTRLB_temp.bit.CHSIZE = 0x01;
            break;

        default :
            return (-ENOTSUP);
    }

    dev_data->config_cache.data_bits = new_cfg->data_bits;

    #if (SAM0_SERCOM_HAS_ERROR_FLAGS)
    CTRLB_temp.bit.COLDEN = cfg->pads;
    #endif

    usart->CTRLA = CTRLA_temp;
    wait_synchronization(usart);

    usart->CTRLB = CTRLB_temp;
    wait_synchronization(usart);

    ret = uart_sam0_set_baudrate(usart, new_cfg->baudrate,
                                 SOC_ATMEL_SAM0_GCLK1_FREQ_HZ);
    if (ret == 0) {
        dev_data->config_cache.baudrate = new_cfg->baudrate;

        usart->CTRLA.bit.ENABLE = 1;
        wait_synchronization(usart);
    }

    return (ret);
}

static int uart_sam0_config_get(const struct device* dev,
                                struct uart_config* out_cfg) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;

    memcpy(out_cfg, &(dev_data->config_cache),
           sizeof(dev_data->config_cache));

    return (0);
}
#endif /* CONFIG_UART_USE_RUNTIME_CONFIGURE */

static int uart_sam0_init(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    struct uart_sam0_dev_data* const dev_data = dev->data;
    SercomUsart* const usart = cfg->regs;
    int ret;

    *cfg->mclk |= cfg->mclk_mask;

    #if defined(MCLK)
    GCLK->PCHCTRL[cfg->gclk_id].reg = GCLK_PCHCTRL_CHEN |
                                      GCLK_PCHCTRL_GEN(cfg->gclk_gen);
    #else
    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_CLKEN |
                        GCLK_CLKCTRL_GEN(cfg->gclk_gen) |
                        GCLK_CLKCTRL_ID(cfg->gclk_id);
    #endif

    /* Disable all USART interrupts */
    usart->INTENCLR.reg = SERCOM_USART_INTENCLR_MASK;
    wait_synchronization(usart);

    /* 8 bits of data, no parity, 1 stop bit in normal mode */
    usart->CTRLA.reg = cfg->pads
        /* Internal clock */
        | SERCOM_USART_CTRLA_MODE_USART_INT_CLK
        #if defined(SERCOM_USART_CTRLA_SAMPR)
        /* 16x oversampling with arithmetic baud rate generation */
        | SERCOM_USART_CTRLA_SAMPR(0)
        #endif
        | SERCOM_USART_CTRLA_FORM(0) | SERCOM_USART_CTRLA_CPOL | SERCOM_USART_CTRLA_DORD;
    wait_synchronization(usart);

    /* Enable PINMUX based on PINCTRL */
    ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
    if (ret < 0) {
        return (ret);
    }

    dev_data->config_cache.flow_ctrl = UART_CFG_FLOW_CTRL_NONE;
    dev_data->config_cache.parity    = UART_CFG_PARITY_NONE;
    dev_data->config_cache.stop_bits = UART_CFG_STOP_BITS_1;
    dev_data->config_cache.data_bits = UART_CFG_DATA_BITS_8;

    /* Enable receiver and transmitter */
    usart->CTRLB.reg = (SERCOM_USART_CTRLB_CHSIZE(0) | SERCOM_USART_CTRLB_RXEN | SERCOM_USART_CTRLB_TXEN);
    wait_synchronization(usart);

    ret = uart_sam0_set_baudrate(usart, cfg->baudrate,
                                 SOC_ATMEL_SAM0_GCLK1_FREQ_HZ);
    if (ret != 0) {
        return (ret);
    }
    dev_data->config_cache.baudrate = cfg->baudrate;

    #if (CONFIG_UART_INTERRUPT_DRIVEN || CONFIG_UART_SAM0_ASYNC)
    cfg->irq_config_func(dev);
    #endif

    #ifdef CONFIG_UART_SAM0_ASYNC
    dev_data->dev = dev;
    dev_data->cfg = cfg;
    if (device_is_ready(cfg->dma_dev) == false) {
        return (-ENODEV);
    }

    k_work_init_delayable(&dev_data->tx_timeout_work, uart_sam0_tx_timeout);
    k_work_init_delayable(&dev_data->rx_timeout_work, uart_sam0_rx_timeout);

    struct dma_config dma_cfg = {0};
    struct dma_block_config dma_blk = {0};

    dma_cfg.source_data_size = 1;
    dma_cfg.dest_data_size   = 1;
    dma_cfg.user_data        = dev_data;
    dma_cfg.block_count      = 1;
    dma_cfg.head_block       = &dma_blk;

    dma_blk.block_size = 1;
    if (cfg->tx_dma_channel != 0xFFU) {
        dma_cfg.channel_direction = MEMORY_TO_PERIPHERAL;
        dma_cfg.dma_callback      = uart_sam0_dma_tx_done;
        dma_cfg.dma_slot          = cfg->tx_dma_request;

        dma_blk.dest_address  = (uint32_t)(&(usart->DATA.reg));
        dma_blk.dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;

        ret = dma_config(cfg->dma_dev, cfg->tx_dma_channel, &dma_cfg);
        if (ret != 0) {
            return (ret);
        }
    }

    if (cfg->rx_dma_channel != 0xFFU) {
        dma_cfg.channel_direction = PERIPHERAL_TO_MEMORY;
        dma_cfg.dma_callback      = uart_sam0_dma_rx_done;
        dma_cfg.dma_slot          = cfg->rx_dma_request;

        dma_blk.source_address  = (uint32_t)(&(usart->DATA.reg));
        dma_blk.source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
        dma_blk.dest_addr_adj   = DMA_ADDR_ADJ_INCREMENT;

        ret = dma_config(cfg->dma_dev, cfg->rx_dma_channel, &dma_cfg);
        if (ret != 0) {
            return (ret);
        }
    }

    #endif

    usart->CTRLA.bit.ENABLE = 1;
    wait_synchronization(usart);

    return (0);
}

static int uart_sam0_poll_in(const struct device* dev, unsigned char* c) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const usart = config->regs;
    int ret;

    if (usart->INTFLAG.bit.RXC == 1U) {
        *c  = (unsigned char)usart->DATA.reg;
        ret = 0;
    }
    else {
        ret = -EBUSY;
    }

    return (ret);
}

static void uart_sam0_poll_out(const struct device* dev, unsigned char c) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const usart = config->regs;

    while (usart->INTFLAG.bit.DRE == 0U) {
        /* pass */
    }

    /* send a character */
    usart->DATA.reg = c;
}

static int uart_sam0_err_check(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;
    uint32_t err;

    err = 0U;
    if ((regs->STATUS.reg & SERCOM_USART_STATUS_BUFOVF) != 0U) {
        err |= UART_ERROR_OVERRUN;
    }

    if ((regs->STATUS.reg & SERCOM_USART_STATUS_FERR) != 0U) {
        err |= UART_ERROR_FRAMING;
    }

    if ((regs->STATUS.reg & SERCOM_USART_STATUS_PERR) != 0U) {
        err |= UART_ERROR_PARITY;
    }

    #if (SAM0_SERCOM_HAS_ERROR_FLAGS)
    if ((regs->STATUS.reg & SERCOM_USART_STATUS_ISF) != 0U) {
        err |= UART_BREAK;
    }

    if ((regs->STATUS.reg & SERCOM_USART_STATUS_COLL) != 0U) {
        err |= UART_ERROR_COLLISION;
    }

    regs->STATUS.reg |= (SERCOM_USART_STATUS_BUFOVF | SERCOM_USART_STATUS_FERR |
                         SERCOM_USART_STATUS_PERR   | SERCOM_USART_STATUS_COLL | SERCOM_USART_STATUS_ISF);
    #else
    regs->STATUS.reg |= (SERCOM_USART_STATUS_BUFOVF | SERCOM_USART_STATUS_FERR | SERCOM_USART_STATUS_PERR);
    #endif

    wait_synchronization(regs);

    return (err);
}

#if (CONFIG_UART_INTERRUPT_DRIVEN || CONFIG_UART_SAM0_ASYNC)

static void uart_sam0_isr(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;

    #if CONFIG_UART_INTERRUPT_DRIVEN
    if (dev_data->cb != NULL) {
        dev_data->cb(dev, dev_data->cb_data);
    }
    #endif

    #if CONFIG_UART_SAM0_ASYNC
    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    SercomUsart* const regs = cfg->regs;

    if ((dev_data->tx_len != 0U) && (regs->INTFLAG.bit.TXC == 1U)) {
        regs->INTENCLR.reg = SERCOM_USART_INTENCLR_TXC;

        k_work_cancel_delayable(&dev_data->tx_timeout_work);

        unsigned int key = irq_lock();

        struct uart_event evt = {
            .type = UART_TX_DONE,
            .data.tx = {
                .buf = dev_data->tx_buf,
                .len = dev_data->tx_len,
            },
        };

        dev_data->tx_buf = NULL;
        dev_data->tx_len = 0U;

        if ((evt.data.tx.len != 0U) && (dev_data->async_cb != NULL)) {
            dev_data->async_cb(dev, &evt, dev_data->async_cb_data);
        }

        irq_unlock(key);
    }

    if ((dev_data->rx_len != 0U)      &&
        (regs->INTFLAG.bit.RXC == 1U) &&
        (dev_data->rx_waiting_for_irq == true)) {
        dev_data->rx_waiting_for_irq = false;
        regs->INTENCLR.reg = SERCOM_USART_INTENCLR_RXC;

        /* Receive started, so request the next buffer */
        if ((dev_data->rx_next_len == 0U) &&
            (dev_data->async_cb != NULL)) {
            struct uart_event evt = {
                .type = UART_RX_BUF_REQUEST,
            };

            dev_data->async_cb(dev, &evt, dev_data->async_cb_data);
        }

        /*
         * If we have a timeout, restart the time remaining whenever
         * we see data.
         */
        if (dev_data->rx_timeout_time != SYS_FOREVER_US) {
            dev_data->rx_timeout_from_isr = true;
            dev_data->rx_timeout_start = (USEC_PER_MSEC * k_uptime_get_32());
            k_work_reschedule(&dev_data->rx_timeout_work,
                              K_USEC(dev_data->rx_timeout_chunk));
        }

        /* DMA will read the currently ready byte out */
        dma_start(cfg->dma_dev, cfg->rx_dma_channel);
    }
    #endif
}

#endif

#if CONFIG_UART_INTERRUPT_DRIVEN

static int uart_sam0_fifo_fill(const struct device* dev,
                               const uint8_t* tx_data, int len) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* regs = config->regs;

    if ((regs->INTFLAG.bit.DRE == 1U) && (len >= 1)) {
        regs->DATA.reg = tx_data[0];
        return (1);
    }
    else {
        return (0);
    }
}

static void uart_sam0_irq_tx_enable(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    regs->INTENSET.reg = (SERCOM_USART_INTENSET_DRE | SERCOM_USART_INTENSET_TXC);
}

static void uart_sam0_irq_tx_disable(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    regs->INTENCLR.reg = (SERCOM_USART_INTENCLR_DRE | SERCOM_USART_INTENCLR_TXC);
}

static int uart_sam0_irq_tx_ready(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    return ((regs->INTFLAG.bit.DRE != 0) && (regs->INTENSET.bit.DRE != 0));
}

static int uart_sam0_irq_tx_complete(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg*  config   = dev->config;
    struct uart_sam0_dev_data* const dev_data = dev->data;
    SercomUsart* const regs = config->regs;

    return (dev_data->txc_cache != 0) && (regs->INTENSET.bit.TXC != 0);
}

static void uart_sam0_irq_rx_enable(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    regs->INTENSET.reg = SERCOM_USART_INTENSET_RXC;
}

static void uart_sam0_irq_rx_disable(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    regs->INTENCLR.reg = SERCOM_USART_INTENCLR_RXC;
}

static int uart_sam0_irq_rx_ready(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    return ((regs->INTFLAG.bit.RXC != 0) && (regs->INTENSET.bit.RXC != 0));
}

static int uart_sam0_fifo_read(const struct device* dev, uint8_t* rx_data,
                               int const size) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;
    uint8_t ch;
    int ret;

    if (regs->INTFLAG.bit.RXC == 1U) {
        ch = (uint8_t)regs->DATA.reg;

        if (size >= 1) {
            *rx_data = ch;
            ret = 1;
        }
        else {
            ret = -EINVAL;
        }
    }
    else {
        ret = 0;
    }

    return (ret);
}

static int uart_sam0_irq_is_pending(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    return ((regs->INTENSET.reg & regs->INTFLAG.reg) != 0);
}

#if (SAM0_SERCOM_HAS_ERROR_FLAGS)
static void uart_sam0_irq_err_enable(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    regs->INTENSET.reg |= SERCOM_USART_INTENCLR_ERROR;
    wait_synchronization(regs);
}

static void uart_sam0_irq_err_disable(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    regs->INTENCLR.reg |= SERCOM_USART_INTENSET_ERROR;
    wait_synchronization(regs);
}
#endif

static void uart_sam0_irq_update(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    /* Clear sticky interrupts */
    const struct uart_sam0_dev_cfg* config = dev->config;
    SercomUsart* const regs = config->regs;

    /*
     * Cache the TXC flag, and use this cached value to clear the interrupt
     * if we do not used the cached value, there is a chance TXC will set
     * after caching...this will cause TXC to never cached.
     */
    struct uart_sam0_dev_data* const dev_data = dev->data;

    dev_data->txc_cache = regs->INTFLAG.bit.TXC;
    #if (SAM0_SERCOM_HAS_ERROR_FLAGS)
    regs->INTFLAG.reg = (SERCOM_USART_INTENCLR_ERROR | SERCOM_USART_INTENCLR_RXBRK | SERCOM_USART_INTENCLR_CTSIC |
                         SERCOM_USART_INTENCLR_RXS   | (dev_data->txc_cache << SERCOM_USART_INTENCLR_TXC_Pos));
    #else
    regs->INTFLAG.reg = SERCOM_USART_INTENCLR_RXS;
    #endif
}

static void uart_sam0_irq_callback_set(const struct device* dev,
                                       uart_irq_callback_user_data_t cb,
                                       void* cb_data) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;

    dev_data->cb      = cb;
    dev_data->cb_data = cb_data;

    #if (defined(CONFIG_UART_SAM0_ASYNC) && defined(CONFIG_UART_EXCLUSIVE_API_CALLBACKS))
    dev_data->async_cb      = NULL;
    dev_data->async_cb_data = NULL;
    #endif
}
#endif

#ifdef CONFIG_UART_SAM0_ASYNC

static int uart_sam0_callback_set(const struct device* dev,
                                  uart_callback_t callback,
                                  void* user_data) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;

    dev_data->async_cb      = callback;
    dev_data->async_cb_data = user_data;

    #if defined(CONFIG_UART_EXCLUSIVE_API_CALLBACKS)
    dev_data->cb      = NULL;
    dev_data->cb_data = NULL;
    #endif

    return (0);
}

static int uart_sam0_tx(const struct device* dev, uint8_t const* buf, size_t len, int32_t timeout) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;
    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    SercomUsart* regs = cfg->regs;
    unsigned int key;
    int ret;

    if (cfg->tx_dma_channel != 0xFFU) {
        if (len <= 0xFFFFU) {
            key = irq_lock();
            if (dev_data->tx_len == 0U) {
                dev_data->tx_buf = buf;
                dev_data->tx_len = len;

                irq_unlock(key);

                ret = dma_reload(cfg->dma_dev, cfg->tx_dma_channel,
                                 (uint32_t)buf, (uint32_t)(&(regs->DATA.reg)), len);
                if (ret == 0U) {
                    if (timeout != SYS_FOREVER_US) {
                        k_work_reschedule(&dev_data->tx_timeout_work, K_USEC(timeout));
                    }

                    ret = dma_start(cfg->dma_dev, cfg->tx_dma_channel);
                }
            }
            else {
                irq_unlock(key);
                ret = -EBUSY;
            }
        }
        else {
            ret = -EINVAL;
        }
    }
    else {
        ret = -ENOTSUP;
    }

    return (ret);
}

static int uart_sam0_tx_abort(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;
    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    int ret;

    if (cfg->tx_dma_channel != 0xFFU) {
        k_work_cancel_delayable(&dev_data->tx_timeout_work);

        ret = uart_sam0_tx_halt(dev_data);
    }
    else {
        ret = -ENOTSUP;
    }

    return (ret);
}

static int uart_sam0_rx_enable(const struct device* dev, uint8_t* buf,
                               size_t len, int32_t timeout) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;
    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    SercomUsart* regs = cfg->regs;
    int ret;

    if (cfg->rx_dma_channel != 0xFFU) {
        if (len <= 0xFFFFU) {
            unsigned int key;

            key = irq_lock();
            if (dev_data->rx_len == 0U) {
                /* Read off anything that was already there */
                while (regs->INTFLAG.bit.RXC == 1U) {
                    uint8_t discard = (uint8_t)regs->DATA.reg;

                    (void) discard;
                }

                ret = dma_reload(cfg->dma_dev, cfg->rx_dma_channel,
                                 (uint32_t)(&(regs->DATA.reg)), (uint32_t)buf, len);
                if (ret == 0) {
                    dev_data->rx_buf = buf;
                    dev_data->rx_len = len;
                    dev_data->rx_processed_len    = 0U;
                    dev_data->rx_waiting_for_irq  = true;
                    dev_data->rx_timeout_from_isr = true;
                    dev_data->rx_timeout_time     = timeout;
                    dev_data->rx_timeout_chunk    = MAX(timeout / 4U, 1);

                    regs->INTENSET.reg = SERCOM_USART_INTENSET_RXC;
                }
            }
            else {
                ret = -EBUSY;
            }

            irq_unlock(key);
        }
        else {
            ret = -EINVAL;
        }
    }
    else {
        ret = -ENOTSUP;
    }

    return (ret);
}

static int uart_sam0_rx_buf_rsp(const struct device* dev, uint8_t* buf, size_t len) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;
    unsigned int key;
    int ret;

    if (len <= 0xFFFFU) {
        key = irq_lock();
        if (dev_data->rx_len != 0U) {
            if (dev_data->rx_next_len == 0U) {
                dev_data->rx_next_buf = buf;
                dev_data->rx_next_len = len;

                ret = 0;
            }
            else {
                ret = -EBUSY;
            }
        }
        else {
            ret = -EACCES;
        }

        irq_unlock(key);
    }
    else {
        ret = -EINVAL;
    }

    return (ret);
}

static int uart_sam0_rx_disable(const struct device* dev) {
    DEVICE_DT_INST_ASSUME_ANY(dev);

    struct uart_sam0_dev_data* const dev_data = dev->data;
    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    SercomUsart* const regs = cfg->regs;
    struct dma_status st;
    unsigned int key;
    int ret;

    k_work_cancel_delayable(&dev_data->rx_timeout_work);

    key = irq_lock();
    if (dev_data->rx_len != 0U) {
        regs->INTENCLR.reg = SERCOM_USART_INTENCLR_RXC;
        dma_stop(cfg->dma_dev, cfg->rx_dma_channel);

        if ((dma_get_status(cfg->dma_dev, cfg->rx_dma_channel, &st) == 0) &&
            (st.pending_length != 0U)) {
            size_t rx_processed = dev_data->rx_len - st.pending_length;

            uart_sam0_notify_rx_processed(dev_data, rx_processed);
        }

        struct uart_event evt = {
            .type = UART_RX_BUF_RELEASED,
            .data.rx_buf = {
                .buf = dev_data->rx_buf,
            },
        };

        dev_data->rx_buf = NULL;
        dev_data->rx_len = 0U;

        if (dev_data->async_cb != NULL) {
            dev_data->async_cb(dev, &evt, dev_data->async_cb_data);
        }

        if (dev_data->rx_next_len != 0U) {
            struct uart_event next_evt = {
                .type = UART_RX_BUF_RELEASED,
                .data.rx_buf = {
                    .buf = dev_data->rx_next_buf,
                },
            };

            dev_data->rx_next_buf = NULL;
            dev_data->rx_next_len = 0U;

            if (dev_data->async_cb != NULL) {
                dev_data->async_cb(dev, &next_evt, dev_data->async_cb_data);
            }
        }

        evt.type = UART_RX_DISABLED;
        if (dev_data->async_cb != NULL) {
            dev_data->async_cb(dev, &evt, dev_data->async_cb_data);
        }

        ret = 0;
    }
    else {
        ret = -EINVAL;
    }

    irq_unlock(key);

    return (ret);
}

#endif

static DEVICE_API(uart, uart_sam0_driver_api) = {
    .poll_in  = uart_sam0_poll_in,
    .poll_out = uart_sam0_poll_out,

    #ifdef CONFIG_UART_USE_RUNTIME_CONFIGURE
    .configure  = uart_sam0_configure,
    .config_get = uart_sam0_config_get,
    #endif

    .err_check = uart_sam0_err_check,

    #if CONFIG_UART_INTERRUPT_DRIVEN
    .fifo_fill       = uart_sam0_fifo_fill,
    .fifo_read       = uart_sam0_fifo_read,
    .irq_tx_enable   = uart_sam0_irq_tx_enable,
    .irq_tx_disable  = uart_sam0_irq_tx_disable,
    .irq_tx_ready    = uart_sam0_irq_tx_ready,
    .irq_tx_complete = uart_sam0_irq_tx_complete,
    .irq_rx_enable   = uart_sam0_irq_rx_enable,
    .irq_rx_disable  = uart_sam0_irq_rx_disable,
    .irq_rx_ready    = uart_sam0_irq_rx_ready,
    .irq_is_pending  = uart_sam0_irq_is_pending,

    #if (SAM0_SERCOM_HAS_ERROR_FLAGS)
    .irq_err_enable  = uart_sam0_irq_err_enable,
    .irq_err_disable = uart_sam0_irq_err_disable,
    #endif
    .irq_update       = uart_sam0_irq_update,
    .irq_callback_set = uart_sam0_irq_callback_set,
    #endif

    #if CONFIG_UART_SAM0_ASYNC
    .callback_set = uart_sam0_callback_set,
    .tx           = uart_sam0_tx,
    .tx_abort     = uart_sam0_tx_abort,
    .rx_enable    = uart_sam0_rx_enable,
    .rx_buf_rsp   = uart_sam0_rx_buf_rsp,
    .rx_disable   = uart_sam0_rx_disable,
    #endif
};

#if (CONFIG_UART_INTERRUPT_DRIVEN || CONFIG_UART_SAM0_ASYNC)

#define SAM0_UART_IRQ_CONNECT(n, m)                     \
    do {                                                \
        IRQ_CONNECT(DT_INST_IRQ_BY_IDX(n, m, irq),      \
                    DT_INST_IRQ_BY_IDX(n, m, priority), \
                    uart_sam0_isr,                      \
                    DEVICE_DT_INST_GET(n), 0);          \
        irq_enable(DT_INST_IRQ_BY_IDX(n, m, irq));      \
    } while (false)

#define UART_SAM0_IRQ_HANDLER_DECL(n)                   \
    static void uart_sam0_irq_config_##n(const struct device* dev)
#define UART_SAM0_IRQ_HANDLER_FUNC(n)                   \
    .irq_config_func = uart_sam0_irq_config_##n,

#if DT_INST_IRQ_HAS_IDX(0, 3)
#define UART_SAM0_IRQ_HANDLER(n)                    \
static void uart_sam0_irq_config_##n(const struct device* dev) { \
    SAM0_UART_IRQ_CONNECT(n, 0);                    \
    SAM0_UART_IRQ_CONNECT(n, 1);                    \
    SAM0_UART_IRQ_CONNECT(n, 2);                    \
    SAM0_UART_IRQ_CONNECT(n, 3);                    \
}
#else
#define UART_SAM0_IRQ_HANDLER(n)                    \
static void uart_sam0_irq_config_##n(const struct device* dev) { \
    SAM0_UART_IRQ_CONNECT(n, 0);                    \
}
#endif
#else
#define UART_SAM0_IRQ_HANDLER_DECL(n)
#define UART_SAM0_IRQ_HANDLER_FUNC(n)
#define UART_SAM0_IRQ_HANDLER(n)
#endif

#if CONFIG_UART_SAM0_ASYNC
#define UART_SAM0_DMA_CHANNELS(n)                   \
    .dma_dev = DEVICE_DT_GET(ATMEL_SAM0_DT_INST_DMA_CTLR(n, tx)),   \
    .tx_dma_request = ATMEL_SAM0_DT_INST_DMA_TRIGSRC(n, tx),    \
    .tx_dma_channel = ATMEL_SAM0_DT_INST_DMA_CHANNEL(n, tx),    \
    .rx_dma_request = ATMEL_SAM0_DT_INST_DMA_TRIGSRC(n, rx),    \
    .rx_dma_channel = ATMEL_SAM0_DT_INST_DMA_CHANNEL(n, rx),
#else
#define UART_SAM0_DMA_CHANNELS(n)
#endif

#define UART_SAM0_SERCOM_PADS(n) \
    (DT_INST_PROP(n, rxpo) << SERCOM_USART_CTRLA_RXPO_Pos) |    \
    (DT_INST_PROP(n, txpo) << SERCOM_USART_CTRLA_TXPO_Pos)

#define UART_SAM0_SERCOM_COLLISION_DETECT(n) \
    (DT_INST_PROP(n, collision_detection))

#define ASSIGNED_CLOCKS_CELL_BY_NAME        \
    ATMEL_SAM0_DT_INST_ASSIGNED_CLOCKS_CELL_BY_NAME

#define UART_SAM0_CONFIG_DEFN(n)                                \
static struct uart_sam0_dev_cfg DT_CONST  uart_sam0_config_##n = { \
    .regs = (SercomUsart*)DT_INST_REG_ADDR(n),                  \
    .baudrate = DT_INST_PROP(n, current_speed),                 \
    .gclk_gen = ASSIGNED_CLOCKS_CELL_BY_NAME(n, gclk, gen),     \
    .gclk_id = DT_INST_CLOCKS_CELL_BY_NAME(n, gclk, id),        \
    .mclk = ATMEL_SAM0_DT_INST_MCLK_PM_REG_ADDR_OFFSET(n),      \
    .mclk_mask = ATMEL_SAM0_DT_INST_MCLK_PM_PERIPH_MASK(n, bit),\
    .pads = UART_SAM0_SERCOM_PADS(n),                           \
    .collision_detect = UART_SAM0_SERCOM_COLLISION_DETECT(n),   \
    .pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                  \
    UART_SAM0_IRQ_HANDLER_FUNC(n)                               \
    UART_SAM0_DMA_CHANNELS(n)                                   \
}

#define UART_SAM0_DEVICE_INIT(n)                    \
PINCTRL_DT_INST_DEFINE(n);                          \
static struct uart_sam0_dev_data uart_sam0_data_##n;\
UART_SAM0_IRQ_HANDLER_DECL(n);                      \
UART_SAM0_CONFIG_DEFN(n);                           \
DEVICE_DT_INST_DEFINE(n, uart_sam0_init, NULL,      \
                      &uart_sam0_data_##n,          \
                      &uart_sam0_config_##n, PRE_KERNEL_1,  \
                      CONFIG_SERIAL_INIT_PRIORITY,          \
                      &uart_sam0_driver_api);               \
UART_SAM0_IRQ_HANDLER(n)

DT_INST_FOREACH_STATUS_OKAY(UART_SAM0_DEVICE_INIT)

#if (__GTEST == 1) /* #CUSTOM@NDRS */
#include "mcu_reg_stub.h"

void zephyr_uart_sam0_init(const struct device* dev) {
    uart_sam0_init(dev);
}

void zephyr_uart_sam0_isr(const struct device* dev) {
    uart_sam0_isr(dev);
}

SercomUsart* zephyr_uart_sam0_get_reg(const struct device* dev) {
    const struct uart_sam0_dev_cfg* const cfg = dev->config;
    SercomUsart* regs = cfg->regs;

    return (regs);
}

void zephyr_gtest_uart_sam0(void) {
    // ---------- CONFIG_0 ---------- //
    uart_sam0_config_0.mclk = ut_mcu_mclk_ptr;

    if (uart_sam0_config_0.regs == (SercomUsart*)0x42000800) {
        /* SERCOM1 */
        uart_sam0_config_0.regs = (SercomUsart*)ut_mcu_sercom_ptr[1];
    }

    if (uart_sam0_config_0.regs == (SercomUsart*)0x42001000) {
        /* SERCOM3 */
        uart_sam0_config_0.regs = (SercomUsart*)ut_mcu_sercom_ptr[3];
    }

    // ---------- CONFIG_1 ---------- //
    uart_sam0_config_1.mclk = ut_mcu_mclk_ptr;

    if (uart_sam0_config_1.regs == (SercomUsart*)0x42001000) {
        /* SERCOM3 */
        uart_sam0_config_1.regs = (SercomUsart*)ut_mcu_sercom_ptr[3];
    }

    if (uart_sam0_config_1.regs == (SercomUsart*)0x42001400) {
        /* SERCOM4 */
        uart_sam0_config_1.regs = (SercomUsart*)ut_mcu_sercom_ptr[4];
    }

    // ---------- CONFIG_2 ---------- //
    uart_sam0_config_2.mclk = ut_mcu_mclk_ptr;

    if (uart_sam0_config_2.regs == (SercomUsart*)0x42001400) {
        /* SERCOM4 */
        uart_sam0_config_2.regs = (SercomUsart*)ut_mcu_sercom_ptr[4];
    }

    if (uart_sam0_config_2.regs == (SercomUsart*)0x42001800) {
        /* SERCOM5 */
        uart_sam0_config_2.regs = (SercomUsart*)ut_mcu_sercom_ptr[5];
    }
}
#endif
