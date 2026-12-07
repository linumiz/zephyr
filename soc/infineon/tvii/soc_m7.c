/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Linumiz
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @brief Infineon CAT1C SOC.
 */

#include <zephyr/cache.h>
#include <zephyr/irq.h>
#include <zephyr/sys/barrier.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <cmsis_core.h>
#include <soc.h>

#define IFX_CM7_CORE          (IS_ENABLED(CONFIG_SOC_SERIES_TVII_M7_1) ? 1U : 0U)
#define IFX_CM7_CTL           (0x4020000CU + (0x400U * IFX_CM7_CORE))
#define IFX_CM7_CTL_PPB_LOCK  (BIT(3) | BIT(1) | BIT(0))
#define IFX_CM7_CTL_INIT      (GENMASK(11, 10) | GENMASK(9, 8))
#define IFX_PERI_GR_SL_CTL(n) (0x40004010U + (0x40U * (n)))
#define IFX_TCMCR_EN          (SCB_ITCMCR_EN_Msk | SCB_ITCMCR_RMW_Msk | SCB_ITCMCR_RETEN_Msk)

static const uint8_t ifx_peri_groups[] = {3, 4, 5, 6, 8, 9};

void soc_prep_hook(void)
{
	(void)irq_lock();

	sys_clear_bits(IFX_CM7_CTL, IFX_CM7_CTL_PPB_LOCK);
	barrier_dsync_fence_full();
	barrier_isync_fence_full();

	SCB->ITCMCR |= IFX_TCMCR_EN;
	SCB->DTCMCR |= IFX_TCMCR_EN;
	sys_set_bits(IFX_CM7_CTL, IFX_CM7_CTL_INIT);
	barrier_dsync_fence_full();
	barrier_isync_fence_full();

	ARRAY_FOR_EACH(ifx_peri_groups, i) {
		sys_write32(0xFFFFU, IFX_PERI_GR_SL_CTL(ifx_peri_groups[i]));
	}
}

void soc_early_init_hook(void)
{
	sys_cache_instr_enable();
	sys_cache_data_enable();

	if (IS_ENABLED(CONFIG_USE_INFINEON_LEGACY_HAL)) {
		ifx_sys_int_init();
	}
}
