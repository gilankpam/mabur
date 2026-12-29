add_library(mabur_common STATIC src/crc16.cpp src/gf256.cpp src/rs_fft.cpp src/nal.cpp src/frag.cpp src/uep_encoder.cpp src/uep_decoder.cpp src/rc_proto.cpp src/profile.cpp src/node.cpp src/sw_wire.cpp src/sw_encoder.cpp src/sw_decoder.cpp src/nack_tracker.cpp src/msp_dp.cpp src/msp_source.cpp src/msp_status.cpp src/frame_wire.cpp src/probe_wire.cpp src/toml.cpp src/dvr_mux.cpp src/hevc_params.cpp src/hevc_bits.cpp src/hevc_ps.cpp src/hevc_slice.cpp src/hevc_cabac.cpp src/hevc_skip_slice.cpp src/dvr_name.cpp src/raw_dvr.cpp src/osd_rec.cpp src/threaded_sink.cpp src/siphash.cpp src/link_key.cpp src/cal_mav.cpp src/config_write.cpp src/sha256.cpp src/ota_mav.cpp)

# Speed, not size, for the hot path (frag -> SwEncoder -> SbiPacker -> CRC):
# Buildroot's toolchain file pins CMAKE_CXX_FLAGS to -Os and empties the
# Release flags, so the image-builder maburd was -Os while tools/build-arm.sh
# was -O3 -- an 8.5 % difference on the drone's producer thread, measured
# 2026-09-22 (docs/findings/2026-09-21-bitrate-ceiling.md). A per-target
# option comes after CMAKE_CXX_FLAGS on the command line, so it wins under
# either builder. Debug builds keep their -O0.
if(NOT CMAKE_BUILD_TYPE STREQUAL "Debug")
  target_compile_options(mabur_common PRIVATE -O3)
endif()
target_include_directories(mabur_common PUBLIC include ${PROJECT_SOURCE_DIR}/third_party)
find_package(Threads REQUIRED)
target_link_libraries(mabur_common PUBLIC Threads::Threads)

# ARMv7 (drone SSC338Q, Cortex-A7 = NEON-VFPv4): the cross stdenv's default
# fpu doesn't define __ARM_NEON__, which gates gf256's vtbl lincomb — the
# ~10x path that keeps sliding-window repair generation off the hot thread's
# critical budget. AArch64 has ASIMD unconditionally.
if(CMAKE_SYSTEM_PROCESSOR STREQUAL "arm")
  set_source_files_properties(src/gf256.cpp src/rs_fft.cpp src/crc16.cpp src/nal.cpp PROPERTIES
    COMPILE_OPTIONS "-mfpu=neon-vfpv4")
endif()
