cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(gnss_first_fix_controller_tests)

set(controller_source "${CMAKE_CURRENT_SOURCE_DIR}/../../src/main.c")

# Test the production controller, preserving Ztest's own main entry point.
set_source_files_properties("${controller_source}" PROPERTIES
  COMPILE_DEFINITIONS "main=gnss_poc_main"
)

# The PVT declaration is portable; no modem binary or hardware backend is linked.
target_include_directories(app PRIVATE
  ../../src
  "${ZEPHYR_NRFXLIB_MODULE_DIR}/nrf_modem/include"
)
target_sources(app PRIVATE src/main.c "${controller_source}")
