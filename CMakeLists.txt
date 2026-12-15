if(CONFIG_INPUT_A320 OR CONFIG_ZMK_RGB_UNDERGLOW)
  zephyr_library()

  if(CONFIG_INPUT_A320)
    zephyr_library_sources(drivers/input/input_a320.c)
  endif()

  if(CONFIG_ZMK_RGB_UNDERGLOW)
    zephyr_library_sources(drivers/behaviors/behavior_rgb_save.c)
  endif()
endif()
