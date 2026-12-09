cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(gnss_first_fix_location_tests)

# Replace only the modem transport: exercise the production thread, SMF and Zbus.
target_include_directories(app BEFORE PRIVATE include)
target_include_directories(app PRIVATE
  ../../src
  "${ZEPHYR_NRFXLIB_MODULE_DIR}/nrf_modem/include"
)
target_sources(app PRIVATE src/main.c ../../src/location/location_lib.c)
