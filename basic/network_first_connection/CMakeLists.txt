cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(network_first_connection)

target_include_directories(app PRIVATE src)
target_sources(app PRIVATE
  src/main.c
  src/button/button_lib.c
  src/led/led_lib.c
  src/location/location_lib.c
  src/network/network_lib.c
)
