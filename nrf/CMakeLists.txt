cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(safenet_anchor_nrf)

# Protocol, provisioning and shared nRF code: common/ (safenet-common).
set(SN_COMMON ${CMAKE_CURRENT_SOURCE_DIR}/../common)
target_sources(app PRIVATE src/main.c src/sn_esp_link.c src/sn_scan.c src/sn_sightings.c src/sn_remind.c
  ${SN_COMMON}/nrf/sn_txpower.c
  # Provisioning: company ID and anchor ID set by the totem (sn_prov/).
  ${SN_COMMON}/nrf/sn_prov.c
  ${SN_COMMON}/sn_prov/sn_prov_parse.c)
target_include_directories(app PRIVATE ${SN_COMMON} ${SN_COMMON}/nrf)
if(CONFIG_BOARD_PARTICLE_ARGON)
  target_sources(app PRIVATE src/sn_argon.c)
endif()
target_sources_ifdef(CONFIG_SN_BENCH_LINK app PRIVATE src/sn_bench.c)
if(CONFIG_SN_VOICE_LOOPBACK)
  target_sources(app PRIVATE src/sn_voice_loopback.c)
else()
  target_sources(app PRIVATE src/sn_voice.c)
endif()
