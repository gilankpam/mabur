# Cross toolchain: Luckfox Pico (Rockchip RV1103/RV1106), uclibc ARMv7
# hard-float. GCC 13 built over the vendor SDK's own sysroot and binutils
# (tools/build-luckfox.sh): the vendor GCC 8.3 cannot compile mabur's C++20.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(_cross "$ENV{LUCKFOX_GCC}/bin/arm-rockchip830-linux-uclibcgnueabihf")
set(CMAKE_C_COMPILER   ${_cross}-gcc)
set(CMAKE_CXX_COMPILER ${_cross}-g++)
set(CMAKE_FIND_ROOT_PATH "$ENV{LUCKFOX_STAGING}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE BOTH)
