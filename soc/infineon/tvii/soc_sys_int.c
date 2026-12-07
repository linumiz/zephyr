/*
 * Copyright (c) 2025 Cypress Semiconductor Corporation (an Infineon company) or
 * an affiliate of Cypress Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @brief Infineon XMC7200 SOC.
 */

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/sw_isr_table.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <soc.h>

#if defined(CONFIG_CPU_CORTEX_M0PLUS)
void enable_sys_int(uint32_t int_num, uint32_t priority, void (*isr)(const void *param),
		    const void *arg)
{
	k_fatal_halt(K_ERR_CPU_EXCEPTION);
}
#else
#define IFX_CM7_CORE              (IS_ENABLED(CONFIG_SOC_SERIES_TVII_M7_1) ? 1U : 0U)
#define IFX_CM7_INT_STATUS(n)     (0x40200100U + (0x400U * IFX_CM7_CORE) + (4U * (n)))
#define IFX_CM7_SYSTEM_INT_CTL(n) (0x4020A000U + (0x2000U * IFX_CM7_CORE) + (4U * (n)))
#define IFX_SYS_INT_VALID         BIT(31)
#define IFX_SYS_INT_IDX           GENMASK(9, 0)
#define IFX_NUM_CPU_INT           8

static struct _isr_table_entry ifx_sys_int_table[CPUSS_SYSTEM_INT_NR]
	__attribute__((section(".dtcm_bss")));

void enable_sys_int(uint32_t int_num, uint32_t priority, void (*isr)(const void *param),
		    const void *arg)
{
	if (int_num >= CPUSS_SYSTEM_INT_NR) {
		k_fatal_halt(K_ERR_CPU_EXCEPTION);
	}

	ifx_sys_int_table[int_num].arg = arg;
	ifx_sys_int_table[int_num].isr = isr;

	sys_write32(MIN(priority, IRQ_PRIO_LOWEST + 1U) | IFX_SYS_INT_VALID,
		    IFX_CM7_SYSTEM_INT_CTL(int_num));
}

__attribute__((section(".itcm"))) static void ifx_sys_int_handler(const void *arg)
{
	uint32_t cpu_int = POINTER_TO_UINT(arg);
	uint32_t status = sys_read32(IFX_CM7_INT_STATUS(cpu_int));
	uint32_t idx = FIELD_GET(IFX_SYS_INT_IDX, status);

	if ((status & IFX_SYS_INT_VALID) != 0U) {
		struct _isr_table_entry *entry = &ifx_sys_int_table[idx];

		entry->isr(entry->arg);
	}

	k_irq_clear_pending(cpu_int);
}

#define IFX_SYS_INT_CONNECT(n, _)                                                                  \
	IRQ_CONNECT(n, MIN(n, IRQ_PRIO_LOWEST), ifx_sys_int_handler, UINT_TO_POINTER(n), 0);       \
	irq_enable(n)

void ifx_sys_int_init(void)
{
	ARRAY_FOR_EACH(ifx_sys_int_table, i) {
		ifx_sys_int_table[i].arg = NULL;
		ifx_sys_int_table[i].isr = z_irq_spurious;
	}

	LISTIFY(IFX_NUM_CPU_INT, IFX_SYS_INT_CONNECT, (;));
}
#endif
