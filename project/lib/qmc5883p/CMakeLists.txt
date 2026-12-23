if(CONFIG_QMC5883P)
  zephyr_library()
  zephyr_library_sources(src/qmc5883p.c)
endif()
