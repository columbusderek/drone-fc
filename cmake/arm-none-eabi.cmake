# CMake toolchain file: Arm GNU Toolchain (arm-none-eabi-gcc) for the STM32H743/H753
# (Cortex-M7, double-precision FPU fpv5-d16, hard-float ABI).
#
#   cmake --preset arm        (see CMakePresets.json)
#
# ARM_TOOLCHAIN_DIR points at the toolchain's bin/ folder; if empty the compilers must be on PATH.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(ARM_TOOLCHAIN_DIR "$ENV{ARM_TOOLCHAIN_DIR}" CACHE PATH "Arm GNU Toolchain bin directory")
if(ARM_TOOLCHAIN_DIR)
  file(TO_CMAKE_PATH "${ARM_TOOLCHAIN_DIR}" _dir)
  set(_p "${_dir}/")
else()
  set(_p "")
endif()
if(CMAKE_HOST_WIN32)
  set(_ext ".exe")
else()
  set(_ext "")
endif()

set(CMAKE_C_COMPILER   "${_p}arm-none-eabi-gcc${_ext}")
set(CMAKE_CXX_COMPILER "${_p}arm-none-eabi-g++${_ext}")
set(CMAKE_ASM_COMPILER "${_p}arm-none-eabi-gcc${_ext}")
set(CMAKE_OBJCOPY      "${_p}arm-none-eabi-objcopy${_ext}" CACHE FILEPATH "")
set(CMAKE_SIZE         "${_p}arm-none-eabi-size${_ext}" CACHE FILEPATH "")
set(CMAKE_NM           "${_p}arm-none-eabi-nm${_ext}" CACHE FILEPATH "")
set(CMAKE_READELF      "${_p}arm-none-eabi-readelf${_ext}" CACHE FILEPATH "")

# No OS: test the compiler with a static library, not an executable.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(MCU_FLAGS "-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard")
set(CMAKE_C_FLAGS_INIT   "${MCU_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${MCU_FLAGS} -fno-exceptions -fno-rtti -fno-threadsafe-statics")
set(CMAKE_ASM_FLAGS_INIT "${MCU_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${MCU_FLAGS} --specs=nano.specs -Wl,--gc-sections")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
