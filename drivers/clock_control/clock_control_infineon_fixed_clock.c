/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @brief Clock control driver for Infineon CAT1 MCU family.
 */

#include <infineon_kconfig.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/kernel.h>
#include <stdlib.h>

#include <zephyr/sys/__assert.h>
#include <zephyr/drivers/clock_control/clock_control_ifx_cat1.h>
#include <zephyr/dt-bindings/clock/ifx_clock_source_common.h>
#include <zephyr/dt-bindings/clock/ifx_clock_source_boards.h>

#include <cy_sysclk.h>
#include <cy_gpio.h>

#define DT_DRV_COMPAT infineon_fixed_clock

struct fixed_rate_clock_config {
    uint32_t rate;
    uint32_t system_clock; /* ifx_cat1_clock_block */

    #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_hp))
    cy_stc_dpll_hp_config_t dpll_hp_config;
    #endif

    #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp0)) || \
        DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp1))
    cy_stc_dpll_lp_config_t dpll_lp_config;
    #endif
};

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_hp))  || \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp0)) || \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp1)) || \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_eco))  || \
    (DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_wco)) && \
     !IS_ENABLED(CONFIG_SOC_FAMILY_INFINEON_PSOC4))
static void clock_startup_error(uint32_t error) {
    (void) error; /* Suppress the compiler warning */

    while (true) {
        /* pass */
    }
}
#endif

#define CY_CFG_SYSCLK_PLL_ERROR 3
#define CY_CFG_SYSCLK_WCO_ERROR 5

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp0)) || \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp1))
#if defined(CONFIG_SOC_SERIES_PSC3)
#define DPLL_LP0    SRSS_PLL_250M_0_PATH_NUM
#define DPLL_LP1    SRSS_PLL_250M_1_PATH_NUM
#elif defined(CONFIG_SOC_SERIES_PSE84)
#define DPLL_LP0    SRSS_DPLL_LP_0_PATH_NUM
#define DPLL_LP1    SRSS_DPLL_LP_1_PATH_NUM
#endif
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp0)) || \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp1))
static void clk_dpll_lp_init(uint32_t dpll_lp, cy_stc_dpll_lp_config_t dpll_lp_config) {
    cy_stc_pll_manual_config_t dpll_config = {
        .lpPllCfg = &dpll_lp_config,
    };

    #if !defined(CY_PDL_TZ_ENABLED)
    if (Cy_SysClk_PllIsEnabled(dpll_lp)) {
        return;
    }
    #endif

    Cy_SysClk_PllDisable(dpll_lp);
    if (CY_SYSCLK_SUCCESS != Cy_SysClk_PllManualConfigure(dpll_lp, &dpll_config)) {
        clock_startup_error(CY_CFG_SYSCLK_PLL_ERROR);
    }

    #if (defined(CY_IP_MXS22SRSS_VERSION) && defined(CY_IP_MXS22SRSS_VERSION)) && \
        ((CY_IP_MXS22SRSS_VERSION == 1) && (CY_IP_MXS22SRSS_VERSION_MINOR == 0))
    /* The workaround for devices with MXS22SRSS block 1.0 */
    uint32_t clk_hf_mask = Cy_SysClk_ClkHfGetMaskOnPath((cy_en_clkhf_in_sources_t)dpll_lp);

    if (clk_hf_mask) {
        Cy_SysClk_ClkHfEnableDirectMuxWithMask(clk_hf_mask, true);
    }
    #endif /* ((CY_IP_MXS22SRSS_VERSION == 1) && (CY_IP_MXS22SRSS_VERSION_MINOR == 0)) */

    if (CY_SYSCLK_SUCCESS != Cy_SysClk_PllEnable(dpll_lp, 10000u)) {
        clock_startup_error(CY_CFG_SYSCLK_PLL_ERROR);
    }
    else {
        /* The workaround for devices with MXS22SRSS block 1.0 */
        #if (defined(CY_IP_MXS22SRSS_VERSION) && defined(CY_IP_MXS22SRSS_VERSION)) && \
            ((CY_IP_MXS22SRSS_VERSION == 1) && (CY_IP_MXS22SRSS_VERSION_MINOR == 0))
        Cy_SysLib_DelayUs(SRSS_DPLL_LP_INIT_DELAY_USEC);
        Cy_SysClk_ClkHfEnableDirectMuxWithMask(clk_hf_mask, false);
        #endif /* ((CY_IP_MXS22SRSS_VERSION == 1) && (CY_IP_MXS22SRSS_VERSION_MINOR == 0)) */
    }
}
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_hp))
static void clk_dpll_hp_init(cy_stc_dpll_hp_config_t dpll_hp_config) {
    cy_stc_pll_manual_config_t dpll_config = {
        .hpPllCfg = &dpll_hp_config,
    };

    #if !defined(CY_PDL_TZ_ENABLED)
    if (Cy_SysClk_PllIsEnabled(SRSS_DPLL_HP_0_PATH_NUM)) {
        return;
    }
    #endif

    Cy_SysClk_PllDisable(SRSS_DPLL_HP_0_PATH_NUM);
    if (CY_SYSCLK_SUCCESS !=
        Cy_SysClk_PllManualConfigure(SRSS_DPLL_HP_0_PATH_NUM, &dpll_config)) {
        clock_startup_error(CY_CFG_SYSCLK_PLL_ERROR);
    }

    if (CY_SYSCLK_SUCCESS != Cy_SysClk_PllEnable(SRSS_DPLL_HP_0_PATH_NUM, 10000u)) {
        clock_startup_error(CY_CFG_SYSCLK_PLL_ERROR);
    }
}
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_wco))
static void clk_wco_init(void) {
    #if defined(CONFIG_SOC_FAMILY_INFINEON_PSOC4)
    Cy_SysClk_WcoEnable(500000UL);
    #else
    (void) Cy_GPIO_Pin_FastInit(GPIO_PRT0, 1U, 0x00U, 0x00U, HSIOM_SEL_GPIO);
    (void) Cy_GPIO_Pin_FastInit(GPIO_PRT0, 0U, 0x00U, 0x00U, HSIOM_SEL_GPIO);
    if (CY_SYSCLK_SUCCESS != Cy_SysClk_WcoEnable(1000000UL)) {
        clock_startup_error(CY_CFG_SYSCLK_WCO_ERROR);
    }
    #endif
}
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_eco))
static const cy_stc_clk_eco_config_t srss_0_clock_0_eco_0_config = {
    .ecoClkfreq = 17203200U,
    .ecoCtrim   = 6U,
    .ecoGtrim   = 2U,
    .ecoIboost  = 1U,
};

#define CY_CFG_SYSCLK_ECO_FREQ 17203200UL
#define CY_CFG_SYSCLK_ECO_ERROR 1

static void clk_eco_init(void) {
    (void) Cy_GPIO_Pin_FastInit(GPIO_PRT19, 0, CY_GPIO_DM_ANALOG, 0UL, HSIOM_SEL_GPIO);
    (void) Cy_GPIO_Pin_FastInit(GPIO_PRT19, 1, CY_GPIO_DM_ANALOG, 0UL, HSIOM_SEL_GPIO);

    if (CY_SYSCLK_BAD_PARAM == Cy_SysClk_EcoManualConfigure(&srss_0_clock_0_eco_0_config)) {
        clock_startup_error(CY_CFG_SYSCLK_ECO_ERROR);
    }

    if (CY_SYSCLK_TIMEOUT == Cy_SysClk_EcoEnable(3000UL)) {
        clock_startup_error(CY_CFG_SYSCLK_ECO_ERROR);
    }
    Cy_SysClk_EcoSetFrequency(CY_CFG_SYSCLK_ECO_FREQ);
}
#endif

static int fixed_rate_clk_init(const struct device* dev) {
    const struct fixed_rate_clock_config* const config = dev->config;

    switch (config->system_clock) {
        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_imo))
        case IFX_IMO :
            Cy_SysClk_ImoEnable();

            #if defined(CONFIG_SOC_FAMILY_INFINEON_PSOC4)
            uint32_t imo_freq = Cy_SysClk_ImoGetFrequency();

            /* Wait state setup is needed prior to reconfiguring IMO
             * to correctly delay between oscillator configuration steps
             * in the following ImoSetFrequency call.
             *
             * If increasing frequency this must be done before the adjustment.
             * Also done when the IMO already runs at the requested rate: the
             * boot ROM may leave HFCLK divided with fewer wait states than
             * the undivided IMO needs.
             */
            if (config->rate >= imo_freq) {
                Cy_SysLib_SetWaitStates(config->rate/1000000UL);
            }

            int err = Cy_SysClk_ImoSetFrequency(config->rate);

            if (config->rate < imo_freq) {
                Cy_SysLib_SetWaitStates(config->rate/1000000UL);
            }

            /* "touch" err to avoid a warning with asserts turned off */
            ARG_UNUSED(err);
            __ASSERT(err == CY_SYSCLK_SUCCESS, "Invalid clock selection");

            #if defined(CONFIG_INFINEON_SYSCLK_LOCK_NONE)
            Cy_SysClk_ImoLock(CY_SYSCLK_IMO_LOCK_NONE);
            #endif

            SystemCoreClockUpdate();
            #endif
            break;
        #endif

        case IFX_FLL :
            break;

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_eco))
        case IFX_ECO :
            clk_eco_init();
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_iho))
        case IFX_IHO :
            Cy_SysClk_IhoEnable();
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_ilo))
        case IFX_ILO :
            #if defined(CONFIG_INFINEON_SYSCLK_WDT_UNLOCK)
            /* The WDT must be unlocked while the ILO is enabled. */
            Cy_WDT_Unlock();
            Cy_SysClk_IloEnable();
            Cy_WDT_Lock();
            #else
            Cy_SysClk_IloEnable();
            #endif
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_wco))
        case IFX_WCO :
            clk_wco_init();
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_ext))
        case IFX_EXT :
            #if defined(CONFIG_SOC_SERIES_PSE84)
            (void) Cy_GPIO_Pin_SecFastInit(GPIO_PRT7, 4, CY_GPIO_DM_HIGHZ, 0UL, P7_4_SRSS_EXT_CLK);
            #endif
            Cy_SysClk_ExtClkSetFrequency(config->rate);
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_pilo))
        case IFX_PILO :
            #if defined(CONFIG_INFINEON_SYSCLK_WDT_UNLOCK)
            /* PILO enable requires the WDT unlocked. */
            Cy_WDT_Unlock();
            Cy_SysClk_PiloEnable();
            Cy_WDT_Lock();
            #else
            Cy_SysClk_PiloEnable();
            #endif
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(clk_hposc))
        case IFX_HPOSC :
            Cy_SysClk_HposcEnable();
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp0))
        case IFX_DPLL250_0 :
            #ifdef UPDATE_DPLL_LP_TRIM_VALUES
            /* Update DPLL_LP trim values */
            CY_SET_REG32(0x52403218, 0x921F190A); /* DPLL_LP0_TEST3 */
            CY_SET_REG32(0x5240321C, 0x08100000); /* DPLL_LP0_TEST4 */
            #endif
            clk_dpll_lp_init(DPLL_LP0, config->dpll_lp_config);
            SystemCoreClockUpdate();
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp1))
        case IFX_DPLL250_1 :
            #ifdef UPDATE_DPLL_LP_TRIM_VALUES
            /* Update DPLL_LP trim values */
            CY_SET_REG32(0x52403238, 0x921F190A); /* DPLL_LP1_TEST3 */
            CY_SET_REG32(0x5240323C, 0x08100000); /* DPLL_LP1_TEST4 */
            #endif
            clk_dpll_lp_init(DPLL_LP1, config->dpll_lp_config);
            SystemCoreClockUpdate();
            break;
        #endif

        #if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_hp))
        case IFX_DPLL500 :
            clk_dpll_hp_init(config->dpll_hp_config);
            SystemCoreClockUpdate();
            break;
        #endif

        default :
            break;
    }

    return 0;
}

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_hp))
#define DPLL_HP_INIT(n)                                         \
    .dpll_hp_config = {                                         \
        .pDiv         = DT_INST_PROP_OR(n, div_p, 0),           \
        .nDiv         = DT_INST_PROP_OR(n, div_n, 0),           \
        .kDiv         = DT_INST_PROP_OR(n, div_k, 0),           \
        .nDivFract    = DT_INST_PROP_OR(n, fraction_div, 0),    \
        .freqModeSel  = ((cy_en_wait_mode_select_t)DT_INST_PROP_OR(n, freq_mode_sel, 0)), \
        .ivrTrim      = 0x08U,                                  \
        .clkrSel      = 0x01U,                                  \
        .alphaCoarse  = 0x0CU,                                  \
        .betaCoarse   = 0x05U,                                  \
        .flockThresh  = DT_INST_PROP_OR(n, flock_enable_threshold, 0), \
        .flockWait    = 0x06U,                                  \
        .flockLkThres = 0x07U,                                  \
        .flockLkWait  = 0x04U,                                  \
        .alphaExt     = 0x14U,                                  \
        .betaExt      = DT_INST_PROP_OR(n, lf_beta_value, 0),   \
        .lfEn         = 0x01U,                                  \
        .dcEn         = 0x01U,                                  \
        .outputMode   = CY_SYSCLK_FLLPLL_OUTPUT_AUTO,           \
    },
#else
#define DPLL_HP_INIT(n)
#endif

#if DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp0)) || \
    DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(dpll_lp1))
#if defined(CONFIG_SOC_SERIES_PSC3)
#define DPLL_LP_INIT(n)                                         \
    .dpll_lp_config = {                                         \
        .feedbackDiv  = DT_INST_PROP_OR(n, feedback_div, 0),    \
        .referenceDiv = DT_INST_PROP_OR(n, reference_div, 0),   \
        .outputDiv    = DT_INST_PROP_OR(n, output_div, 0),      \
        .pllDcoMode   = DT_INST_PROP_OR(n, dco_mode_enable, false), \
        .outputMode   = CY_SYSCLK_FLLPLL_OUTPUT_AUTO,           \
        .fracDiv      = DT_INST_PROP_OR(n, fraction_div, 0),    \
        .fracDitherEn = false,                                  \
        .fracEn       = true,                                   \
        .sscgDepth    = 0x00U,                                  \
        .sscgRate     = 0x00U,                                  \
        .sscgDitherEn = 0x00U,                                  \
        .sscgMode     = 0x00U,                                  \
        .sscgEn       = 0x00U,                                  \
        .dcoCode      = 0x00U,                                  \
        .accMode      = 0x01U,                                  \
        .tdcMode      = 0x01U,                                  \
        .pllTg        = 0x00U,                                  \
        .accCntLock   = 0x00U,                                  \
        .kiInt        = 0x24U,                                  \
        .kpInt        = 0x1CU,                                  \
        .kiAccInt     = 0x23U,                                  \
        .kpAccInt     = 0x1AU,                                  \
        .kiFrac       = 0x24U,                                  \
        .kpFrac       = 0x20U,                                  \
        .kiAccFrac    = 0x23U,                                  \
        .kpAccFrac    = 0x1AU,                                  \
        .kiSscg       = 0x18U,                                  \
        .kpSscg       = 0x18U,                                  \
        .kiAccSscg    = 0x16U,                                  \
        .kpAccSscg    = 0x14U,                                  \
    },
#elif defined(CONFIG_SOC_SERIES_PSE84)
#define DPLL_LP_INIT(n)                                         \
    .dpll_lp_config = {                                         \
        .feedbackDiv  = DT_INST_PROP_OR(n, feedback_div, 0),    \
        .referenceDiv = DT_INST_PROP_OR(n, reference_div, 0),   \
        .outputDiv    = DT_INST_PROP_OR(n, output_div, 0),      \
        .pllDcoMode   = DT_INST_PROP_OR(n, dco_mode_enable, false), \
        .outputMode   = CY_SYSCLK_FLLPLL_OUTPUT_AUTO,           \
        .fracDiv      = DT_INST_PROP_OR(n, fraction_div, 0),    \
        .fracDitherEn = false,                                  \
        .fracEn       = true,                                   \
        .dcoCode      = 0x0FU,                                  \
        .kiInt        = 0x0AU,                                  \
        .kiFrac       = 0x0BU,                                  \
        .kiSscg       = 0x07U,                                  \
        .kpInt        = 0x08U,                                  \
        .kpFrac       = 0x09U,                                  \
        .kpSscg       = 0x07U,                                  \
    },
#endif
#else
#define DPLL_LP_INIT(n)
#endif

#define FIXED_CLK_INIT(n)                                       \
    static struct fixed_rate_clock_config DT_CONST fixed_rate_clock_config_##n = { \
        .rate         = DT_INST_PROP(n, clock_frequency),       \
        .system_clock = DT_INST_PROP(n, system_clock),          \
        DPLL_HP_INIT(n)                                         \
        DPLL_LP_INIT(n)                                         \
    };                                                          \
    DEVICE_DT_INST_DEFINE(n, fixed_rate_clk_init, NULL, NULL, &fixed_rate_clock_config_##n, \
                          PRE_KERNEL_1, CONFIG_CLOCK_CONTROL_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(FIXED_CLK_INIT)
