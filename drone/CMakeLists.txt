set(MABUR_RELEASE "local" CACHE STRING "Release name compiled into maburd (--identify)")
set(MABUR_BOARD "local" CACHE STRING "Board name compiled into maburd (--identify)")
set_source_files_properties(src/build_ident.cpp PROPERTIES COMPILE_DEFINITIONS
  "MABUR_RELEASE_STR=\"${MABUR_RELEASE}\";MABUR_BOARD_STR=\"${MABUR_BOARD}\"")

add_library(mabur_drone_core STATIC
  src/build_ident.cpp
  src/config.cpp
  src/config_migrate.cpp
  src/debug_http.cpp
  src/frame_source.cpp
  src/frame_pipeline.cpp
  src/radio_tx.cpp
  src/rc_agent.cpp
  src/msp_serial.cpp
  src/telemetry.cpp
  src/vtx_recorder.cpp
  src/cal_apply.cpp
  src/config_apply.cpp
  src/cal_sweep.cpp
  src/wall_curve.cpp
  src/wall_cache.cpp
  src/cal_link.cpp
  src/live_power_table.cpp
  src/mav_params.cpp
  src/mav_component.cpp
  src/ota.cpp
  src/nack_responder.cpp
  src/cross_evm.cpp
  src/pa_fit.cpp
  src/wall_sweep.cpp
  vendor/venc_frame_ring.c
  # venc_cfg.c is dependency-free C99 (string.h only), so it compiles on
  # host too — config.cpp's parse_venc() needs venc_cfg_defaults() at
  # host-test time, not just on the ARM cross-build. Excluded from venc_core's glob below to avoid compiling it
  # twice into the same link. camera_modes.c likewise: config.cpp checks
  # venc.size against the sensor mode its fps selects.
  venc/venc_cfg.c
  venc/camera_modes.c)
target_include_directories(mabur_drone_core
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/vendor
  PRIVATE ${PROJECT_SOURCE_DIR}/third_party)
target_link_libraries(mabur_drone_core PUBLIC mabur_common rt devourer)
# Unconditional (not just ARM cross-builds): a later task's config header
# includes a drone/venc header on host builds too. drone/vendor is already
# on mabur_drone_core above.
target_include_directories(mabur_drone_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/venc)

add_executable(maburd src/maburd/main.cpp src/maburd/threads.cpp src/maburd/radio_glue.cpp src/maburd/real_actuator.cpp src/maburd/dry_run.cpp src/maburd/real_mode.cpp src/maburd/rx_path.cpp src/maburd/hot_thread.cpp src/maburd/tx_writer.cpp src/maburd/wall_ctl.cpp src/maburd/agent_thread.cpp src/maburd/mav_thread.cpp src/maburd/msp_thread.cpp src/maburd/igi_thread.cpp)

# Same rule as mabur_common (common/CMakeLists.txt): the producer loop lives
# in src/maburd/ and the pipeline in mabur_drone_core, and both must not fall
# back to Buildroot's -Os. venc_core below is the deliberate exception.
if(NOT CMAKE_BUILD_TYPE STREQUAL "Debug")
  target_compile_options(mabur_drone_core PRIVATE -O3)
  target_compile_options(maburd PRIVATE -O3)
endif()
target_include_directories(maburd PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/src/maburd)
target_link_libraries(maburd PRIVATE mabur_drone_core mabur_common devourer pthread)

# The encoder behind venc/venc_core.h: star6e (SigmaStar) or rkmpi (Rockchip
# RV1103/RV1106, tools/build-luckfox.sh).
set(MABUR_VENC "star6e" CACHE STRING "Encoder backend for cross-builds: star6e or rkmpi")

# Venc core: waybeam_venc star6e encoder folded in (spec
# docs/superpowers/specs/2026-08-28-venc-foldin-design.md). ARM-only: it
# drives SigmaStar MI via dlopen and has no host-runnable pipeline.
if(CMAKE_CROSSCOMPILING AND MABUR_VENC STREQUAL "rkmpi")
  set(_sdk "$ENV{LUCKFOX_SDK}/media")
  set(_abi arm-rockchip830-linux-uclibcgnueabihf)
  set(_aiq ${_sdk}/isp/release_camera_engine_rkaiq_rv1106_${_abi})
  set(_mpp ${_sdk}/mpp/release_mpp_rv1106_${_abi}/lib)
  set(_rga ${_sdk}/rga/release_rga_rv1106_${_abi}/lib)
  add_library(venc_core STATIC venc_rkmpi/venc_core_rkmpi.c
    venc/idr_rate_limit.c venc/timing.c)
  target_include_directories(venc_core
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/venc ${CMAKE_CURRENT_SOURCE_DIR}/vendor
    PRIVATE ${_sdk}/rockit/rockit/mpi/sdk/include
      ${_aiq}/include/rkaiq ${_aiq}/include/rkaiq/uAPI2 ${_aiq}/include/rkaiq/common
      ${_aiq}/include/rkaiq/xcore ${_aiq}/include/rkaiq/algos
      ${_aiq}/include/rkaiq/iq_parser ${_aiq}/include/rkaiq/iq_parser_v2)
  target_compile_definitions(venc_core PRIVATE _GNU_SOURCE)
  target_link_libraries(venc_core PUBLIC
    ${_sdk}/rockit/rockit/lib/lib32/librockit.so ${_aiq}/lib/librkaiq.so
    pthread rt m)
  target_link_libraries(mabur_drone_core PUBLIC venc_core)
  target_link_libraries(venc_core PUBLIC mabur_drone_core)  # the frame ring; see below
  target_compile_definitions(mabur_drone_core PUBLIC MABUR_HAVE_VENC MABUR_VENC_RKMPI)
  # /oem/usr/lib: where the board's image keeps the media libraries.
  # exclude-libs: maburd's static libstdc++ must not override the older one
  # those libraries were built with.
  add_executable(maburcam venc_rkmpi/maburcam.cpp)
  target_link_libraries(maburcam PRIVATE mabur_drone_core)
  foreach(_exe maburd maburcam)
    target_link_options(${_exe} PRIVATE -static-libstdc++ -static-libgcc
      -Wl,--exclude-libs,ALL -Wl,-rpath,/oem/usr/lib
      -Wl,-rpath-link,${_mpp}:${_rga})
    set_target_properties(${_exe} PROPERTIES SKIP_BUILD_RPATH TRUE)
  endforeach()
elseif(CMAKE_CROSSCOMPILING)
  # CONFIGURE_DEPENDS: without it the glob is evaluated once at configure
  # time, so adding or deleting a drone/venc/*.c between builds silently
  # keeps the stale file list until someone re-runs cmake by hand — on a
  # cross-build that surfaces as a link error (or worse, a quietly missing
  # translation unit) far from its cause.
  file(GLOB VENC_CORE_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/venc/*.c)
  # venc_cfg.c and camera_modes.c are already sources of mabur_drone_core
  # (unconditionally, for host builds) — don't compile them a second time
  # into venc_core.
  list(REMOVE_ITEM VENC_CORE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/venc/venc_cfg.c
    ${CMAKE_CURRENT_SOURCE_DIR}/venc/camera_modes.c)
  # NOTE: waybeam links these translation units as a flat .o list; here they
  # become an archive, and an archive member is pulled in only to satisfy an
  # UNDEFINED symbol. Any "registers itself / overrides a weak default"
  # pattern silently loses its object. venc_jpeg.c's weak backend stubs were
  # exactly that (star6e_jpeg.c.o never linked -> snapshot ENOSYS); they were
  # deleted rather than papered over with --whole-archive, so a missing
  # backend is now a link error. Keep new files free of that pattern.
  add_library(venc_core STATIC ${VENC_CORE_SRC})
  target_include_directories(venc_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/venc ${CMAKE_CURRENT_SOURCE_DIR}/vendor)
  target_compile_definitions(venc_core PRIVATE
    PLATFORM_STAR6E HAVE_BACKEND_STAR6E=1 _GNU_SOURCE)
  # -Os, overriding the Release -O3, to match the optimisation level waybeam
  # ships these exact translation units at. Not cosmetic: the VIF->VPE
  # "layout type 2, bindmode 4 not sync err" / "ISP channel [0] have NOT been
  # created" failure class on this SoC is documented upstream
  # (waybeam documentation/VIF_VPE_SYNC_ERROR_POSTMORTEM.md) as
  # binary-layout-dependent UB from MI struct handling, where "any binary
  # layout change -- new variables, different optimization -- can trigger the
  # latent bug". The MI structs the pipeline, the rate-control verbs and
  # the 3A threads pass by pointer are pinned with a _Static_assert at the
  # size the library copies, in star6e.h, star6e_cus3a.c, star6e_awb.c,
  # pipeline_common.c and star6e_pipeline.c (MI_VENC_Stream_t is not:
  # GetStream fills it field by field). Three were short and are fixed:
  # i6_vif_dev (48 of 52; the stack word past it broke warm restarts
  # whenever it was non-zero), MI_VENC_RcParam_t (52 of 56) and the CUS3A
  # AE status (48 of 65, written past on the 3A thread's stack). A new
  # failure of this class means checking a struct the asserts do not cover
  # yet. But running the SDK-facing code at an optimisation level nobody has flown it
  # at buys nothing. The encoder path is I/O-bound; waybeam does 1080p60 at
  # -Os on this chip.
  target_compile_options(venc_core PRIVATE -Os)
  target_link_libraries(venc_core PUBLIC dl pthread rt m)
  # maburd calls the venc_core.h facade directly on ARM. MABUR_HAVE_VENC
  # guards those call sites so the host build (which compiles none of
  # drone/venc) still builds and tests.
  target_link_libraries(mabur_drone_core PUBLIC venc_core)
  # Declared cycle, on purpose: venc_core's star6e_output.c calls
  # venc_frame_ring_{create,destroy,...}, which mabur_drone_core compiles
  # from drone/vendor. CMake repeats archives in a static-library cycle, so
  # the link does not depend on frame_source.cpp happening to pull that
  # object in first.
  target_link_libraries(venc_core PUBLIC mabur_drone_core)
  target_compile_definitions(mabur_drone_core PUBLIC MABUR_HAVE_VENC)
endif()
