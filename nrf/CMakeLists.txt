cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(safenet_anchor_nrf)

target_sources(app PRIVATE src/main.c src/sn_scan.c src/sn_sightings.c)
# safenet_proto.h and sn_link.h live at the repo root.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..)
