/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file load_thingset.c
 * @brief The critical task's load over ThingSet (CONFIG_OWNTECH_LOAD_THINGSET).
 *
 *   ?Load   {"rMaxTick_us":12.34,"rMeanTick_us":11.02,"rLostPeriods":0,"rMaxGap_us":100.01}
 *
 * rMaxTick_us, rMeanTick_us and rMaxGap_us cover the runs since the
 * previous read of the group: any read of Load, of the whole group or of
 * one of its objects, starts a new window. Read the four together (?Load)
 * to have them over the same window. rLostPeriods counts from the start of
 * the critical task. With no run in the window, the three times read 0.
 *
 * Ids 0x8100-0x8104: inside the range OwnStudio's data_objects.yaml
 * generator reserves for Core (0x8000-0xFFFF), so no setup can collide.
 */

#include <thingset.h>
#include <thingset/sdk.h>

#include "owntech_load.h"

#define ID_LOAD            0x8100
#define ID_LOAD_MAX_TICK   0x8101
#define ID_LOAD_MEAN_TICK  0x8102
#define ID_LOAD_LOST       0x8103
#define ID_LOAD_MAX_GAP    0x8104

static float max_tick_us;
static float mean_tick_us;
static uint32_t lost_periods;
static float max_gap_us;

static void load_group_cb(enum thingset_callback_reason reason)
{
	if (reason != THINGSET_CALLBACK_PRE_READ) {
		return;
	}
	struct owntech_load_snapshot s;

	owntech_load_snapshot(&s);
	float per_us = (float)owntech_load_cpu_hz() / 1e6f;

	max_tick_us = (float)s.max / per_us;
	mean_tick_us = (float)s.mean / per_us;
	max_gap_us = (float)s.gap_max / per_us;
	lost_periods = s.lost;
}

THINGSET_ADD_GROUP(TS_ID_ROOT, ID_LOAD, "Load", &load_group_cb);
THINGSET_ADD_ITEM_FLOAT(ID_LOAD, ID_LOAD_MAX_TICK, "rMaxTick_us", &max_tick_us, 2, THINGSET_ANY_R, 0);
THINGSET_ADD_ITEM_FLOAT(ID_LOAD, ID_LOAD_MEAN_TICK, "rMeanTick_us", &mean_tick_us, 2, THINGSET_ANY_R, 0);
THINGSET_ADD_ITEM_UINT32(ID_LOAD, ID_LOAD_LOST, "rLostPeriods", &lost_periods, THINGSET_ANY_R, 0);
THINGSET_ADD_ITEM_FLOAT(ID_LOAD, ID_LOAD_MAX_GAP, "rMaxGap_us", &max_gap_us, 2, THINGSET_ANY_R, 0);
