cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(network_first_connection_network_tests)

# Keep the production SMF, worker and Zbus; replace only modem transport APIs.
target_include_directories(app PRIVATE
  ../../src
  "${ZEPHYR_NRF_MODULE_DIR}/include"
  "${ZEPHYR_NRFXLIB_MODULE_DIR}/nrf_modem/include"
)
target_sources(app PRIVATE src/main.c ../../src/network/network_lib.c)
# Expose the real SDK registration event enum without linking the modem driver.
target_compile_definitions(app PRIVATE CONFIG_LTE_LC_NETWORK_REGISTRATION_MODULE=1)
