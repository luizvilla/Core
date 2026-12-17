if(CONFIG_OWNTECH_LOAD)
  zephyr_include_directories(./public_api)

  zephyr_library()

  # Load gauge: always compiled (ADR 0034 of OwnStudio, the load objects)
  zephyr_library_sources(src/load_window.c src/owntech_load.c)
  zephyr_library_sources_ifdef(CONFIG_OWNTECH_LOAD_THINGSET src/load_thingset.c)

  # TIMING image only: probes, report, ThingSet group Timing
  if(CONFIG_OWNTECH_TIMING_IMAGE)
    zephyr_library_sources(src/timing_core.c src/timing_report.c src/owntech_timing.c)
    zephyr_library_sources_ifdef(CONFIG_THINGSET src/timing_thingset.c)
  endif()
endif()
