/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file owntech_load.c
 * @brief The critical task's load on the Spin (see owntech_load.h).
 */

#include <zephyr/kernel.h>
#include <soc.h>

#include "owntech_load.h"

static struct owntech_load load;

uint32_t owntech_load_cpu_hz(void)
{
	return SystemCoreClock;
}

void owntech_cycles_enable(void)
{
	if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	}
}

void owntech_load_task_started(uint32_t period_ns)
{
	owntech_cycles_enable();
	uint64_t cycles = ((uint64_t)period_ns * SystemCoreClock + 500000000ULL) / 1000000000ULL;

	owntech_load_reset(&load, (uint32_t)cycles);
}

void owntech_load_tick(uint32_t start, uint32_t end)
{
	owntech_load_record(&load, start, end);
}

void owntech_load_snapshot(struct owntech_load_snapshot *s)
{
	owntech_load_take(&load, s);
}
