cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(safenet_anchor_nrf)

target_sources(app PRIVATE src/main.c src/sn_esp_link.c src/sn_scan.c src/sn_sightings.c
  ${CMAKE_CURRENT_SOURCE_DIR}/../nrf_common/sn_txpower.c)
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../nrf_common)
if(CONFIG_BOARD_PARTICLE_ARGON)
  target_sources(app PRIVATE src/sn_argon.c)
endif()
if(CONFIG_SN_VOICE_LOOPBACK)
  target_sources(app PRIVATE src/sn_voice_loopback.c)
else()
  target_sources(app PRIVATE src/sn_voice.c)
endif()
# safenet_proto.h and sn_link.h live at the repo root.
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/..)
