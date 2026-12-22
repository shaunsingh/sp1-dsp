cmake_minimum_required(VERSION 3.20.0)

set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(spfw LANGUAGES C)

target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/drivers
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/../data
  ${CMAKE_CURRENT_SOURCE_DIR}/../proto
  ${CMAKE_CURRENT_SOURCE_DIR}/../dsp
)

target_sources(app PRIVATE
  src/main.c
  src/safety.c
  src/audio.c
  src/usb.c
  src/cli.c
  src/ui.c
  src/nvs.c
  drivers/cs42l42.c
  drivers/tas2505.c
  drivers/cybt.c
  ../proto/walkplay.c
  ../proto/cybt.c
  ../proto/avrcp.c
  ../proto/dyson.c
  ../dsp/asrc.c
  ../dsp/atmos.c
  ../dsp/codec.c
  ../dsp/loudness.c
  ../dsp/peq.c
  ../dsp/spatial.c
  ../dsp/emmc.c
)

# fpv4-sp-d16 vfma/vfms=3cyc vs vmul+vadd=2cyc: off saves 6,860 cyc/ms (-10.7% cpu)
set_source_files_properties(
  ../dsp/spatial.c
  ../dsp/loudness.c
  ../dsp/atmos.c
  ../dsp/asrc.c
  ../dsp/peq.c
  PROPERTIES
  COMPILE_OPTIONS "-O3;-fno-math-errno;-fno-trapping-math;-ffp-contract=off;-fno-tree-loop-distribute-patterns"
)

target_link_libraries(app PRIVATE m)
