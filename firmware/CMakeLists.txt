# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.20.0)

set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(sp1_zephyr_dac LANGUAGES C)

target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/drivers
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/../proto
  ${CMAKE_CURRENT_SOURCE_DIR}/../dsp
)

target_sources(app PRIVATE
  src/main.c
  src/safety.c
  src/board_io.c
  src/audio_path.c
  src/nvs_store.c
  src/walkplay_hid.c
  src/usb_audio.c
  src/cdc_cli.c
  src/ui.c
  drivers/cs42l42.c
  drivers/tas2505.c
  drivers/cybt_hci.c
  ../proto/walkplay_proto.c
  ../proto/cybt_hci_core.c
  ../proto/cybt_avrcp.c
  ../proto/dyson_zone_attr.c
  ../dsp/asrc.c
  ../dsp/atmos_binaural.c
  ../dsp/codec_math.c
  ../dsp/loudness.c
  ../dsp/peq.c
  ../dsp/spatial.c
  ../dsp/stock_emmc_fmt.c
)

set_source_files_properties(
  ../dsp/spatial.c
  ../dsp/loudness.c
  ../dsp/atmos_binaural.c
  PROPERTIES
  COMPILE_OPTIONS "-O3;-fno-math-errno;-fno-trapping-math;-ffp-contract=fast"
)

target_link_libraries(app PRIVATE m)
