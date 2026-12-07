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

#include <zephyr/devicetree.h>
#include <zephyr/irq.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#define M7_0_FREQ DT_PROP_OR(DT_NODELABEL(m7_0), clock_frequency, 0)
#define M7_1_FREQ DT_PROP_OR(DT_NODELABEL(m7_1), clock_frequency, 0)

#define IFX_FAST_CLOCK_DOMAIN_FREQ_MHZ (MAX(M7_0_FREQ, M7_1_FREQ) / 1000000)
#define IFX_WAIT_STATES                ((IFX_FAST_CLOCK_DOMAIN_FREQ_MHZ > 100) ? 1U : 0U)

#define IFX_CM7_STATUS(n)       (0x40200004U + (0x400U * (n)))
#define IFX_CM7_CTL(n)          (0x4020000CU + (0x400U * (n)))
#define IFX_CM7_VECTOR_TABLE(n) (0x40200200U + (0x400U * (n)))
#define IFX_CM7_PWR_CTL(n)      (0x40201200U + (0x10U * (n)))
#define IFX_RAM0_CTL0           0x40201300U
#define IFX_ROM_CTL             0x402013C4U
#define IFX_FLASH_CTL           0x40240000U
#define IFX_CLK_ROOT_SELECT1    0x40261244U
#define IFX_WDT_CTL             0x4026C000U
#define IFX_WDT_LOCK            0x4026C040U

#define IFX_MEM_CTL_WS          (GENMASK(9, 8) | GENMASK(1, 0))
#define IFX_FLASH_CTL_WS        GENMASK(3, 0)
#define IFX_PWR_CTL_MASK        (GENMASK(31, 16) | GENMASK(1, 0))
#define IFX_PWR_CTL_RESET       0x05FA0001U
#define IFX_PWR_CTL_ENABLED     0x05FA0003U
#define IFX_CM7_PWR_DONE        BIT(4)
#define IFX_CM7_CPU_WAIT        BIT(4)

static void ifx_set_field(mem_addr_t addr, uint32_t mask, uint32_t val)
{
	sys_write32((sys_read32(addr) & ~mask) | val, addr);
}

static void ifx_cm7_set_pwr(uint32_t core, uint32_t val)
{
	ifx_set_field(IFX_CM7_PWR_CTL(core), IFX_PWR_CTL_MASK, val);

	while ((sys_read32(IFX_CM7_STATUS(core)) & IFX_CM7_PWR_DONE) == 0U) {
	}
}

static __maybe_unused void ifx_cm7_enable(uint32_t core, uint32_t vector_table)
{
	unsigned int key = irq_lock();

	if ((sys_read32(IFX_CM7_PWR_CTL(core)) & GENMASK(1, 0)) == 3U) {
		ifx_cm7_set_pwr(core, IFX_PWR_CTL_RESET);
	}

	sys_set_bits(IFX_CLK_ROOT_SELECT1, BIT(31));
	sys_write32(vector_table, IFX_CM7_VECTOR_TABLE(core));
	ifx_cm7_set_pwr(core, IFX_PWR_CTL_ENABLED);
	sys_clear_bits(IFX_CM7_CTL(core), IFX_CM7_CPU_WAIT);

	irq_unlock(key);
}

void soc_prep_hook(void)
{
	ifx_set_field(IFX_WDT_LOCK, GENMASK(1, 0), 1U);
	sys_set_bits(IFX_WDT_LOCK, 2U);
	sys_clear_bits(IFX_WDT_CTL, BIT(0));

	if (IFX_FAST_CLOCK_DOMAIN_FREQ_MHZ != 0) {
		ifx_set_field(IFX_ROM_CTL, IFX_MEM_CTL_WS, IFX_WAIT_STATES);
		ifx_set_field(IFX_RAM0_CTL0, IFX_MEM_CTL_WS, IFX_WAIT_STATES);
		ifx_set_field(IFX_FLASH_CTL, IFX_FLASH_CTL_WS, IFX_WAIT_STATES);
	}
}

void soc_late_init_hook(void)
{
#if CONFIG_SOC_SERIES_TVII_START_M7_0
	ifx_cm7_enable(0U, DT_REG_ADDR(DT_NODELABEL(m7_0_partition)));
#endif
#if CONFIG_SOC_SERIES_TVII_START_M7_1
	ifx_cm7_enable(1U, DT_REG_ADDR(DT_NODELABEL(m7_1_partition)));
#endif
}
