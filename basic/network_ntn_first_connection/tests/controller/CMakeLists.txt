cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(network_ntn_first_connection_controller_tests)

set(controller_source "${CMAKE_CURRENT_SOURCE_DIR}/../../src/main.c")
set_source_files_properties("${controller_source}" PROPERTIES
  COMPILE_DEFINITIONS "main=network_poc_main"
)
target_include_directories(app PRIVATE
  ../../src
  "${ZEPHYR_NRF_MODULE_DIR}/include"
  "${ZEPHYR_NRFXLIB_MODULE_DIR}/nrf_modem/include"
)
target_sources(app PRIVATE src/main.c "${controller_source}")
