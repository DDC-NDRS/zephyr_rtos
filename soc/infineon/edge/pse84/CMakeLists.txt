# SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
# SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
#
# SPDX-License-Identifier: Apache-2.0

include(${ZEPHYR_BASE}/soc/infineon/edge/pse84/pse84_metadata.cmake)

if(CONFIG_BUILD_WITH_TFM)
  set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
    -DIFX_EPC=epc2
    -DIFX_UART_ENABLED=OFF
    # Use local hal_infineon assets instead of fetching from GitHub
    -DIFX_CORE_LIB_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/core-lib
    -DIFX_DEV_SUPPORT_LIB_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/mtb-dsl-pse8xxgp
    -DIFX_MTB_SRF_LIB_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/mtb-srf
    -DIFX_ABSTRACTION_RTOS_LIB_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/abstraction-rtos
    -DIFX_MTB_IPC_LIB_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/mtb-ipc
    -DIFX_DEVICE_DB_LIB_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/device-db
    -DIFX_BSP_LIB_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/mtb-template-pse8xxgp/files
    -DIFX_SE_RT_SERVICES_UTILS_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/se-rt-services-utils
  )

  if(CONFIG_PSOC_EDGE_M55_SRF_SUPPORT)
    set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
      -DIFX_MTB_MAILBOX=ON
      -DIFX_CM55_NS_PRESENT=ON
    )
  endif()

  # TF-M reads these from its own CMake scope, so they go through
  # TFM_CMAKE_OPTIONS (a plain list(APPEND TFM_CMAKE_ARGS) / set() here is local to this directory).
  if(CONFIG_BOARD_KIT_PSE84_AI)
    set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
      -DIFX_BSP_GENERATED_FILES_OUTPUT_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr-ifx-cycfg/pse84/kit_pse84_ai
      -DIFX_BSP_DESIGN_DIR_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr-ifx-cycfg/pse84/kit_pse84_ai
      -DIFX_SMIF_0_MEMORY_CONFIG=S25HS512T_SMIF0_SlaveSlot_1
    )
  elseif(CONFIG_BOARD_KIT_PSE84_EVAL)
    set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
      -DIFX_BSP_GENERATED_FILES_OUTPUT_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr-ifx-cycfg/pse84/kit_pse84_eval
      -DIFX_BSP_DESIGN_DIR_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr-ifx-cycfg/pse84/kit_pse84_eval
      -DIFX_SMIF_0_MEMORY_CONFIG=S25FS128S_SMIF0_SlaveSlot_1
    )
  elseif(CONFIG_BOARD_BCU_MV25) # CUSTOM@NDRS
    # PLACEHOLDER: put the board's generated BSP sources in this directory (see its README.txt).
    set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
      -DIFX_BSP_GENERATED_FILES_OUTPUT_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr-ifx-cycfg/pse84/bcu_mv25
      -DIFX_BSP_DESIGN_DIR_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr-ifx-cycfg/pse84/bcu_mv25
      -DIFX_CONFIG_BSP_PATH=${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr-ifx-cycfg/pse84/bcu_mv25
      -DIFX_SMIF_0_MEMORY_CONFIG=S25HS512T_SMIF0_SlaveSlot_0
      # TF-M SPM log on SCB1 (the console UART) until Zephyr takes it over; last -D wins over the OFF above.
      # TFM_SPM_LOG_LEVEL ends up LOG_LEVEL_NONE in the cache (tfm_secure_log.cmake sets it before the debug profile),
      # so ask for the level explicitly.
      -DIFX_UART_ENABLED=ON
      -DTFM_SPM_LOG_LEVEL=LOG_LEVEL_VERBOSE
      # Keep on: prints the violating address, protection context and region of a PPC/MPC/SMIF fault before the
      # handler clears it. It is the main tool for TF-M bring-up and field faults.
      -DIFX_FAULTS_INFO_DUMP=ON
      # TF-M keeps its default optimization level. To step through TF-PSA-Crypto, TF-M's debug profile builds it
      # as relwithdebinfo (-O2); uncomment the next line to build it at -O0, then do a clean TF-M configure:
      # -DTF_PSA_CRYPTO_BUILD_TYPE=Debug
    )

    # CUSTOM@NDRS: dual-core build, the M55 (PC 6) is kept out of the M33 NS RAM and out of the peripherals that only the M33
    # uses. cycfg_system.c reads the defines that pse84/board/spe/CMakeLists.txt makes from these options.
    if(CONFIG_BCU_MV25_M33_RAM_ISOLATED)
      set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
        -DBCU_MV25_M33_RAM_ISOLATED=ON
      )
    endif()
    if(CONFIG_BCU_MV25_M33_PERIPH_ISOLATED)
      set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
        -DBCU_MV25_M33_PERIPH_ISOLATED=ON
      )
    endif()
  else()
    message(FATAL_ERROR "No supported board selected.")
  endif()

  # Let a board supply crypto algorithms/modules its chosen TFM_PROFILE omits,
  # without patching the vendored TF-M platform tree.
  if(EXISTS ${BOARD_DIR}/tfm_extra_crypto_config.h)
    set_property(TARGET zephyr_property_target APPEND PROPERTY TFM_CMAKE_OPTIONS
      -DTFM_TF_PSA_CRYPTO_PLATFORM_EXTRA_CONFIG_PATH=${BOARD_DIR}/tfm_extra_crypto_config.h)
  endif()

endif()

# All image signing and merging logic lives in one place. Keep this after
# the TF-M cmake-args block above so the TF-M options are set before the
# signing flow runs.
include(${CMAKE_CURRENT_LIST_DIR}/pse84_signing.cmake)

if(CONFIG_CPU_CORTEX_M33 AND CONFIG_TRUSTED_EXECUTION_SECURE)
  zephyr_sources(soc_pse84_m33_s.c)

  zephyr_sources(security_config/pse84_s_mpc.c)
  zephyr_sources(security_config/pse84_s_protection.c)
  zephyr_sources(security_config/pse84_s_system.c)
  zephyr_sources(security_config/pse84_s_sau.c)
elseif(CONFIG_CPU_CORTEX_M33)
  zephyr_sources(soc_pse84_m33_ns.c)
elseif(CONFIG_CPU_CORTEX_M55)
  zephyr_sources(soc_pse84_m55.c)
endif()

zephyr_include_directories(security_config)
zephyr_sources(security_config/pse84_boot.c)

zephyr_sources(mpu_regions.c)

zephyr_sources_ifdef(CONFIG_PM power.c)
if(NOT CONFIG_TRUSTED_EXECUTION_NONSECURE)
  zephyr_sources_ifdef(CONFIG_REBOOT reboot.c)
endif()
zephyr_sources_ifdef(CONFIG_SOC_PSE84_LPM_TIMER ${ZEPHYR_BASE}/soc/infineon/common/src/lpm_timer.c)
zephyr_sources_ifdef(CONFIG_POWEROFF poweroff.c)

zephyr_include_directories(.)

# Add sections
if(CONFIG_CPU_CORTEX_M55)
zephyr_linker_sources(SECTIONS shared_mem_m55.ld)
else()
  if(CONFIG_TRUSTED_EXECUTION_SECURE)
    zephyr_linker_sources(SECTIONS shared_mem_sec.ld)
  else()
    zephyr_linker_sources(SECTIONS shared_mem_m33.ld)
  endif()
endif()

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_m/scripts/linker.ld CACHE INTERNAL "")

zephyr_linker_sources_ifdef(CONFIG_CPU_CORTEX_M33 RWDATA rwdata.ld)
zephyr_linker_sources_ifdef(CONFIG_CPU_CORTEX_M55 RWDATA rwdata.ld)

zephyr_linker_sources_ifdef(CONFIG_CPU_CORTEX_M55 ITCM_SECTION itcm_mem.ld)
zephyr_linker_sources_ifdef(CONFIG_CPU_CORTEX_M33 RAMFUNC_SECTION ramfunc_mem.ld)
