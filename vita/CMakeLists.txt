cmake_minimum_required(VERSION 3.10)
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
  set(CMAKE_TOOLCHAIN_FILE "$ENV{VITASDK}/share/vita.toolchain.cmake" CACHE PATH "toolchain file")
endif()
project(wpd_bench C CXX)
include("$ENV{VITASDK}/share/vita.cmake" REQUIRED)
set(VITA_APP_NAME "Fire Pro Wrestling D")
set(VITA_TITLEID  "WPDB00001")
set(VITA_VERSION  "01.00")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O2 -fno-strict-aliasing -Wno-unused -DSH4_FAST -DSH4_SAMPLE")
set(SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../src)
file(GLOB GEN_SRC ${SRC_DIR}/gen/*.c)
set_source_files_properties(${SRC_DIR}/sh4rt.c ${SRC_DIR}/native.c PROPERTIES COMPILE_DEFINITIONS SH4_TRACE)
set_source_files_properties(${SRC_DIR}/ta_render.c PROPERTIES COMPILE_DEFINITIONS "SH4_TRACE;WPD_GPU")   # draws with the Vita GPU (gpu_vita.inc)
set_source_files_properties(${SRC_DIR}/native.c PROPERTIES COMPILE_OPTIONS "-mcpu=cortex-a9")
set_source_files_properties(${SRC_DIR}/arm7.c PROPERTIES COMPILE_DEFINITIONS ARM7_NATIVE)   # build 187: the sound program as C (arm7_nat.c)
set_source_files_properties(${SRC_DIR}/arm7_nat_os.c PROPERTIES COMPILE_OPTIONS "-Os")   # build 191: size-optimised copy of the sound program (A/B)
set_source_files_properties(${SRC_DIR}/loop464.c PROPERTIES COMPILE_OPTIONS "-mcpu=cortex-a9")   # build 173: PLDW for the destination prefetches   # build 154 test: tuned for the Vita CPU
add_executable(wpd_bench main_vita.c ${SRC_DIR}/sh4rt.c ${SRC_DIR}/ta_render.c ${SRC_DIR}/native.c ${SRC_DIR}/arm7.c ${SRC_DIR}/aica.c ${SRC_DIR}/loop464.c ${SRC_DIR}/natstrip.c ${SRC_DIR}/natstrip_uv.c ${SRC_DIR}/ctxsw.c ${SRC_DIR}/arm7_nat.c ${SRC_DIR}/arm7_nat_os.c ${SRC_DIR}/arm7_hand.c ${GEN_SRC})
target_include_directories(wpd_bench PRIVATE ${SRC_DIR} ${SRC_DIR}/gen)
target_link_libraries(wpd_bench vitaGL vitashark SceShaccCg_stub taihen_stub mathneon SceDisplay_stub SceGxm_stub SceCtrl_stub SceAudio_stub
  SceSysmodule_stub SceCommonDialog_stub SceAppMgr_stub SceKernelDmacMgr_stub pthread ScePower_stub SceRtc_stub m stdc++)
vita_create_self(eboot.bin wpd_bench UNSAFE)
vita_create_vpk(wpd_bench.vpk ${VITA_TITLEID} eboot.bin VERSION ${VITA_VERSION} NAME ${VITA_APP_NAME}
  FILE ${CMAKE_SOURCE_DIR}/sce_sys/icon0.png sce_sys/icon0.png
  FILE ${CMAKE_SOURCE_DIR}/sce_sys/pic0.png sce_sys/pic0.png
  FILE ${CMAKE_SOURCE_DIR}/sce_sys/livearea/contents/bg0.png sce_sys/livearea/contents/bg0.png
  FILE ${CMAKE_SOURCE_DIR}/sce_sys/livearea/contents/frame1.png sce_sys/livearea/contents/frame1.png
  FILE ${CMAKE_SOURCE_DIR}/sce_sys/livearea/contents/template.xml sce_sys/livearea/contents/template.xml)   # LiveArea (user's assets, Dec 19)
