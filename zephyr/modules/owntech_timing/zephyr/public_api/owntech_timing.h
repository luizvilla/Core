/*
 * Copyright (c) 2026-present LAAS-CNRS
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file owntech_timing.h
 * @brief Timing probes: OWN_TIMING("name") for the application, and the
 *        probes Core puts in its task API, data path and PWM writes.
 *
 * Everything here compiles to nothing unless the firmware is the TIMING
 * image (PlatformIO env TIMING, CONFIG_OWNTECH_TIMING_IMAGE). See
 * zephyr/modules/owntech_timing/README.md.
 *
 * In the application:
 *
 * @code
 * void loop_critical_task()
 * {
 *     OWN_TIMING("control law");   // from here to the end of the block
 *     ...
 * }
 * @endcode
 *
 * A section times the code of the critical task (and of what it calls)
 * between its line and the end of its block. Its time is its own: sensor
 * reads, PWM writes and inner sections inside it count for them, not for
 * it, so the sections of a report never overlap. Outside the critical
 * task, OWN_TIMING does nothing. The name must be a string literal.
 *
 * The header is included by TaskAPI.h, so a setup's src/ has it already;
 * OwnStudio may also force it into a file with `-include owntech_timing.h`.
 */

#ifndef OWNTECH_TIMING_H_
#define OWNTECH_TIMING_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Built-in sections, in the order of the report's bars. */
enum {
	OWNTECH_TIMING_SAFETY = 0,   /**< safety check (task API) */
	OWNTECH_TIMING_DISPATCH,     /**< ADC dispatch (task API) */
	OWNTECH_TIMING_SENSORS,      /**< sensor reads */
	OWNTECH_TIMING_TASK,         /**< the critical task, outside the other sections */
	OWNTECH_TIMING_PWM,          /**< PWM writes */
	OWNTECH_TIMING_FIRST_USER    /**< OWN_TIMING sections from here */
};

/** A named section: id 0 until its first run in a critical task. */
struct owntech_timing_section {
	const char *name;
	uint8_t id;
};

#ifdef CONFIG_OWNTECH_TIMING_IMAGE

/** @return 1 if the probe opened a frame, which owntech_timing_exit() closes. */
uint8_t owntech_timing_enter(uint8_t section);
/** @return as owntech_timing_enter(), for a named section (registered on its first run). */
uint8_t owntech_timing_enter_named(struct owntech_timing_section *section);
void owntech_timing_exit(void);
/** @brief C cleanup handler of OWN_TIMING. */
void owntech_timing_cleanup(uint8_t *opened);

#endif

#ifdef __cplusplus
}
#endif

#define OWNTECH_TIMING_CAT_(a, b) a##b
#define OWNTECH_TIMING_CAT(a, b) OWNTECH_TIMING_CAT_(a, b)

#ifdef CONFIG_OWNTECH_TIMING_IMAGE

#ifdef __cplusplus
/** Times its scope (RAII): a frame opened by the constructor, closed by the destructor. */
class OwnTechTimingScope {
public:
	explicit OwnTechTimingScope(uint8_t section) : opened(owntech_timing_enter(section)) {}
	explicit OwnTechTimingScope(owntech_timing_section &section)
		: opened(owntech_timing_enter_named(&section)) {}
	~OwnTechTimingScope() { if (opened) owntech_timing_exit(); }
	OwnTechTimingScope(const OwnTechTimingScope &) = delete;
	OwnTechTimingScope &operator=(const OwnTechTimingScope &) = delete;
private:
	uint8_t opened;
};

/* The section descriptor is constant-initialised: no guard, no constructor. */
#define OWN_TIMING(name)                                                              \
	static owntech_timing_section OWNTECH_TIMING_CAT(own_timing_s_, __LINE__) = {(name), 0}; \
	OwnTechTimingScope OWNTECH_TIMING_CAT(own_timing_g_, __LINE__)(OWNTECH_TIMING_CAT(own_timing_s_, __LINE__))

/** Core's own probes: one built-in section to the end of the block. */
#define OWNTECH_TIMING_PROBE(section) \
	OwnTechTimingScope OWNTECH_TIMING_CAT(own_timing_p_, __LINE__)((uint8_t)(section))

#else /* C */

#define OWN_TIMING(name)                                                              \
	static struct owntech_timing_section OWNTECH_TIMING_CAT(own_timing_s_, __LINE__) = {(name), 0}; \
	uint8_t OWNTECH_TIMING_CAT(own_timing_g_, __LINE__)                                \
		__attribute__((cleanup(owntech_timing_cleanup))) =                            \
		owntech_timing_enter_named(&OWNTECH_TIMING_CAT(own_timing_s_, __LINE__))

#define OWNTECH_TIMING_PROBE(section)                                                 \
	uint8_t OWNTECH_TIMING_CAT(own_timing_p_, __LINE__)                                \
		__attribute__((cleanup(owntech_timing_cleanup))) = owntech_timing_enter((uint8_t)(section))

#endif /* __cplusplus */

#else /* not the TIMING image: nothing at all */

#define OWN_TIMING(name) ((void)0)
#define OWNTECH_TIMING_PROBE(section) ((void)0)

#endif /* CONFIG_OWNTECH_TIMING_IMAGE */

#endif /* OWNTECH_TIMING_H_ */
