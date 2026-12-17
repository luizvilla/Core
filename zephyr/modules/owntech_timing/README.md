# owntech_timing: load gauge and TIMING image

How long the critical task takes on the Spin, measured with the DWT cycle counter (170 MHz).
OwnStudio uses it for its load gauge and its Timing check (OwnStudio ADR 0034).
Core2's on-target timing tests (Core2 ADR 0005) are where the probes come from.

## Load gauge: in every image

The task API times each run of the critical task, from its first to its last cycle.
ThingSet group `Load`, id `0x8100`:

| Object | Id | Type | Meaning |
|---|---|---|---|
| `rMaxTick_us` | `0x8101` | float | worst run since the last read of the group |
| `rMeanTick_us` | `0x8102` | float | mean run over the same window |
| `rLostPeriods` | `0x8103` | uint32 | periods with no run, since the critical task started |
| `rMaxGap_us` | `0x8104` | float | longest time between the starts of two runs, same window |

Any read of `Load` (the group or one object) starts a new window.
Read the four together (`?Load`), so they cover the same runs.
With no run in the window, the three times read 0.
A period counts as lost when a run starts more than 1.5 periods after the previous one.

Cost: about 600 B of flash, 90 B of RAM, and two counter reads plus a few stores per run.

## TIMING image

Build it with the PlatformIO env `TIMING` (`owntech/pio_extra.ini`).
It is the USB image with `-DOWNTECH_TIMING_IMAGE=1` passed to CMake.
CMake then appends `timing_image.conf`, which sets `CONFIG_OWNTECH_TIMING_IMAGE=y` after `app.conf`.
Nothing else in the application changes.

In this image:

- **Probes.** Built-in sections: `safety check` (before and after the task), `ADC dispatch`, `sensor reads` (`shield.sensors` and `spin.data` reads), `critical task` (the user's task outside every other section), `PWM writes` (`spin.pwm` and `shield.power` duty, phase, trigger, start and stop).
- **`OWN_TIMING("name")`** in the application: one section from that line to the end of its block.
- **Outputs held low.** Every HRTIM output pin is a GPIO output driven low (set in `hrtim_tu_gpio_init()`, the only place a timing unit gets its pins).
  The timers, the duty writes and the output-enable register run as usual, so the Safety API sees the same states.
  No edge leaves the Spin, whatever the application starts.
  For an unpowered board only.

Sections never overlap: a section's time excludes the sections inside it.
With the time between probes (grey in OwnStudio), they add up to the measured run.

### The report over ThingSet

ThingSet group `Timing`, id `0x8200`, in the TIMING image only:

| Object | Id | Type | Meaning |
|---|---|---|---|
| `rLayout` | `0x8201` | uint32 | 1 |
| `rStatus` | `0x8202` | string | `idle`, `measuring` or `done` |
| `wStateName` | `0x8203` | string, up to 31 characters | the host's name for the state it measures next |
| `wPeriods` | `0x8204` | uint32 | periods to measure, default 10000 |
| `xMeasure` | `0x8205` | exec, returns int32 | measure `wPeriods` runs into `wStateName` |
| `wReportOffset` | `0x8206` | uint32 | where the next chunk starts |
| `rReportChunk` | `0x8207` | string, up to 200 characters | the report from the offset; empty at the end |
| `rReportLength` | `0x8208` | uint32 | the report's length |

`xMeasure` returns:

- `0`: the measurement started;
- `-1`: a measurement is already running;
- `-2`: no critical task runs;
- `-3`: no room for another state (6 states at most).

With `wStateName` empty, `xMeasure` clears every state.
A state measured again is replaced.
While a measurement runs, `rReportChunk` is empty and `rReportLength` is 0.
The report is rendered from the results at each read, so no buffer holds it whole.

A Timing check, as the host runs it:

```
=Timing {"wStateName":""}      !Timing/xMeasure            clear
=Converter {"Mode":0}                                      the application's own objects: state "idle"
=Timing {"wStateName":"idle","wPeriods":10000}   !Timing/xMeasure
?Timing/rStatus  until "done"                              10000 periods of 100 us: 1 s
=Converter {"Mode":1}  ... "power" the same way
=Timing {"wReportOffset":0}  ?Timing/rReportChunk          then offset += length of the chunk, until empty
```

The JSON (layout 1):

```json
{"layout":1,"period_us":100.000,"cpu_mhz":170,"probe_cost_us":0.071,
 "states":{"idle":{"periods":10000,"lost":0,"gap_max_us":100.012,
   "total":{"mean_us":21.402,"worst_us":24.118},
   "sections":[{"name":"safety check","group":"task_api","mean_us":3.120,"worst_us":3.300,"count":20000}, ...]}}}
```

- Times are in µs, with three decimals.
- `mean_us` is the section's time per period, averaged over the periods.
- `worst_us` is its worst period.
- `count` is the number of times it ran.
- Groups are `task_api`, `sensors`, `user` and `pwm`.
- Sections come in bar order: safety check, ADC dispatch, sensor reads, critical task, the `OWN_TIMING` sections that ran (in the order they first ran), PWM writes.
- The five built-in sections are always listed, with count 0 when they did not run.
- `probe_cost_us` is one probe (open and close), measured when `xMeasure` starts.
  It is the best of 16 tries of 32 probes.
- The ThingSet text mode needs `CONFIG_THINGSET_JSON_STRING_ESCAPING`, so that the quotes of a chunk come escaped.
  The TIMING image turns it on.

## OWN_TIMING in a setup

```cpp
void loop_critical_task()
{
    ...
    OWN_TIMING("control law");   // to the end of this block
    ...
}
```

- `owntech_timing.h` is on Zephyr's include path, and `TaskAPI.h` includes it, so a setup's `src/` needs no `#include`.
- A file that does not include `TaskAPI.h` can get it the way OwnStudio forces its build identity: `-include owntech_timing.h` on that file's compile line (OwnStudio's `build_identity.py` middleware).
  The name resolves through the include path.
- Outside the TIMING image, `OWN_TIMING` is `((void)0)`: no code, no symbol.
- Outside the critical task, it does nothing.
- A setup has 11 named sections at most (16 sections in all).
  Further ones count as the code around them.

## Tests

- `tests/l0/timing_report/run.sh` (L0-TLG) runs on the host.
  It covers the load window, the frame arithmetic, `OWN_TIMING` in both images, and the JSON and its chunks.
