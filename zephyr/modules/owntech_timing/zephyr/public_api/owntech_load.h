/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file owntech_load.h
 * @brief Load of the critical task, measured on every run with the DWT
 *        cycle counter (always compiled, CONFIG_OWNTECH_LOAD).
 *
 * The task API calls owntech_load_task_started() when the critical task
 * starts and owntech_load_tick() at the end of each run. A reader takes a
 * snapshot: worst run, mean run and longest gap since the previous
 * snapshot, lost periods since the task started. ThingSet publishes them
 * in the group Load (load_thingset.c).
 *
 * The run writes into one of two windows; a snapshot clears the other
 * window, switches the run to it and reads the one it left. The critical
 * task is an interrupt, so it never stops halfway through a switch: no run
 * is lost and no lock is taken.
 */

#ifndef OWNTECH_LOAD_H_
#define OWNTECH_LOAD_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** One window of runs. Cycles of the core clock. */
struct owntech_load_window {
	uint64_t sum;        /**< sum of the run times */
	uint32_t runs;       /**< runs in the window */
	uint32_t max;        /**< worst run */
	uint32_t gap_max;    /**< longest time between the starts of two runs */
};

/** State of the measurement (load_window.c: no hardware access, host-tested). */
struct owntech_load {
	struct owntech_load_window window[2];
	volatile uint32_t active;      /**< window the runs write into */
	uint32_t period_cycles;        /**< the critical task's period */
	uint32_t prev_start;           /**< start of the previous run */
	uint32_t have_prev;            /**< 0 until the first run after a start */
	volatile uint32_t lost;        /**< lost periods since the task started */
};

/** What a reader gets: times in cycles, lost periods since the start. */
struct owntech_load_snapshot {
	uint32_t runs;
	uint32_t max;
	uint32_t mean;
	uint32_t gap_max;
	uint32_t lost;
	uint32_t period_cycles;
};

/* Pure part (load_window.c) */
void owntech_load_reset(struct owntech_load *l, uint32_t period_cycles);
void owntech_load_record(struct owntech_load *l, uint32_t start, uint32_t end);
void owntech_load_take(struct owntech_load *l, struct owntech_load_snapshot *s);

/* Firmware part (owntech_load.c) */

/** @brief The critical task starts (again): period in ns; the first run has no gap. */
void owntech_load_task_started(uint32_t period_ns);

/** @brief One run of the critical task, from its first to its last cycle count. */
void owntech_load_tick(uint32_t start, uint32_t end);

/** @brief Snapshot since the previous one (a ThingSet read of the group Load). */
void owntech_load_snapshot(struct owntech_load_snapshot *s);

/** @brief Core clock in Hz (the DWT counts it). */
uint32_t owntech_load_cpu_hz(void);

/** @brief The DWT cycle counter, switched on if it was off. */
void owntech_cycles_enable(void);

/** @brief DWT->CYCCNT: one load, no call. */
#define OWNTECH_CYCLES() (*(volatile const uint32_t *)0xE0001004UL)

#ifdef __cplusplus
}
#endif

#endif /* OWNTECH_LOAD_H_ */
