# SPDX-FileCopyrightText: Copyright (c) 2026 Linumiz
# SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
# SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
#
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(.)

zephyr_sources_ifdef(CONFIG_CPU_CORTEX_M0PLUS soc_m0p.c)
zephyr_sources_ifdef(CONFIG_CPU_CORTEX_M7 soc_m7.c)
zephyr_sources_ifdef(CONFIG_USE_INFINEON_LEGACY_HAL soc_sys_int.c)

if(NOT CONFIG_GEN_IRQ_VECTOR_TABLE)
  zephyr_sources(soc_vector_table.c)
  zephyr_linker_sources(ROM_START SORT_KEY 0x0vectors vector_table.ld)
endif()

zephyr_linker_sources(NOINIT noinit.ld)

zephyr_compile_definitions_ifdef(CONFIG_USE_INFINEON_LEGACY_HAL CY_USING_HAL COMPONENT_CAT1C)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/arm/cortex_m/scripts/linker.ld CACHE INTERNAL "")
