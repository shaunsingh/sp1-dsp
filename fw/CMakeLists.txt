cmake_minimum_required(VERSION 3.20.0)

set(BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR})
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(spfw LANGUAGES C ASM)

target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/drivers
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/../proto
  ${CMAKE_CURRENT_SOURCE_DIR}/../dsp
)

target_sources(app PRIVATE
  src/main.c
  src/safety.c
  src/audio.c
  src/usb.c
  src/cli.c
  src/dyson.c
  src/ui.c
  src/nvs.c
  src/hcd.c
  drivers/cs42l42.c
  drivers/tas2505.c
  drivers/cybt.c
  drivers/hciuart.c
  ../proto/walkplay.c
  ../proto/wiced.c
  ../proto/avrcp.c
  ../proto/cybtboot.c
  ../proto/cybtload.c
  ../proto/sha256.c
  ../proto/dysongatt.c
  ../dsp/ahead.c
  ../dsp/asrc.c
  ../dsp/atmos.c
  ../dsp/bed.c
  ../dsp/chain.c
  ../dsp/codec.c
  ../dsp/loudness.c
  ../dsp/peq.c
  ../dsp/spatial.c
  ../dsp/m4f/asrc.S
  ../dsp/m4f/biquad.S
  ../dsp/m4f/emit.S
  ../dsp/m4f/fdn.S
  ../dsp/m4f/hrtf.S
  ../dsp/m4f/spatial.S
)

if(CONFIG_SP1_BT_SINK)
  set(SP1_VENDOR ../third_party/libsbc/src/sbc.c ../third_party/libsbc/src/bits.c)
  target_include_directories(app PRIVATE ../third_party/libsbc/include)
  target_sources(app PRIVATE src/btdecode.c ../proto/a2dpsbc.c ../dsp/btasrc.c ../dsp/m4f/btasrc.S)
  if(CONFIG_SP1_BT_AAC)
    file(GLOB SP1_HELIX ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/helix-aac/*.c)
    list(APPEND SP1_VENDOR ${SP1_HELIX})
    target_include_directories(app PRIVATE ../third_party/helix-aac)
    target_sources(app PRIVATE ../proto/latm.c)
  endif()
  target_sources(app PRIVATE ${SP1_VENDOR})
  # upstream code keeps its style, only its warnings are silenced
  set_source_files_properties(${SP1_VENDOR} PROPERTIES COMPILE_OPTIONS "-O2;-w")
  if(CONFIG_SP1_BT_AAC)
    # the relative name keeps the source tree path out of the debug info
    set_source_files_properties(
      ../third_party/helix-aac/bitstream.c
      ../third_party/helix-aac/dct4.c
      ../third_party/helix-aac/fft.c
      ../third_party/helix-aac/huffmanaac.c
      ../third_party/helix-aac/noiseless.c
      PROPERTIES COMPILE_OPTIONS "-O2;-w;-include;aacram.h")
  endif()
  set_source_files_properties(src/btdecode.c ../proto/latm.c ../proto/a2dpsbc.c PROPERTIES COMPILE_OPTIONS "-O2")
  set_source_files_properties(../dsp/btasrc.c PROPERTIES COMPILE_OPTIONS "-O3;-ffp-contract=off")
endif()

# disable fma contraction on fpv4-sp-d16 where vfma/vfms is slower than vmul+vadd
set_source_files_properties(
  src/audio.c
  ../dsp/spatial.c
  ../dsp/loudness.c
  ../dsp/atmos.c
  ../dsp/asrc.c
  ../dsp/peq.c
  ../dsp/ahead.c
  ../dsp/bed.c
  ../dsp/chain.c
  PROPERTIES
  COMPILE_OPTIONS "-O3;-fno-math-errno;-fno-trapping-math;-ffp-contract=off;-fno-tree-loop-distribute-patterns"
)

# the 2.0 apple room sits 50 db under the music and costs 8.6k cycles a block, the atmos bed and the dolby monitors keep theirs
target_compile_definitions(app PRIVATE SP1_SPATIAL_NO_REVERB)

zephyr_linker_sources(RAMFUNC_SECTION ramfunc.ld)
target_link_libraries(app PRIVATE m)

# strip source, build, and sdk roots from C and assembly debug info
get_filename_component(SP1_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
get_filename_component(SP1_BIN_DIR "${CMAKE_BINARY_DIR}" ABSOLUTE)
set(SP1_C_MAPS
  "-ffile-prefix-map=${SP1_ROOT_DIR}=."
  "-ffile-prefix-map=${SP1_BIN_DIR}=build"
  "-fdebug-prefix-map=${SP1_ROOT_DIR}=."
  "-fdebug-prefix-map=${SP1_BIN_DIR}=build"
)
set(SP1_ASM_MAP_LIST "--debug-prefix-map=${SP1_ROOT_DIR}=.,--debug-prefix-map=${SP1_BIN_DIR}=build")
if(DEFINED ZEPHYR_BASE AND NOT "${ZEPHYR_BASE}" STREQUAL "")
  get_filename_component(SP1_ZBASE "${ZEPHYR_BASE}" ABSOLUTE)
  list(APPEND SP1_C_MAPS
    "-ffile-prefix-map=${SP1_ZBASE}=zephyr"
    "-fdebug-prefix-map=${SP1_ZBASE}=zephyr"
  )
  string(APPEND SP1_ASM_MAP_LIST ",--debug-prefix-map=${SP1_ZBASE}=zephyr")
endif()
target_compile_options(app PRIVATE
  $<$<COMPILE_LANGUAGE:C>:${SP1_C_MAPS}>
  $<$<COMPILE_LANGUAGE:ASM>:-Wa,${SP1_ASM_MAP_LIST}>
)
