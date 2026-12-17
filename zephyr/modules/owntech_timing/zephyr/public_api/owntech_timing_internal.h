/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file owntech_timing_internal.h
 * @brief Hooks of the task API into the timing probes (TIMING image only).
 *        Not for applications: use OWN_TIMING (owntech_timing.h).
 */

#ifndef OWNTECH_TIMING_INTERNAL_H_
#define OWNTECH_TIMING_INTERNAL_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef CONFIG_OWNTECH_TIMING_IMAGE

void owntech_timing_task_started(uint32_t period_ns);
void owntech_timing_run_begin(uint32_t start);
void owntech_timing_run_end(uint32_t start, uint32_t end);
uint32_t owntech_timing_probe_cost_millicycles(void);

/** @brief The task API: is the critical task running, and its real period in ns. */
uint8_t owntech_timing_task_running(void);
uint32_t owntech_timing_task_period_ns(void);

#endif

#ifdef __cplusplus
}
#endif

#endif /* OWNTECH_TIMING_INTERNAL_H_ */
