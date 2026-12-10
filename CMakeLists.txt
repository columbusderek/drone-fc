cmake_minimum_required(VERSION 3.20)
project(drone_fc LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Warnings for everything we own.
add_library(fc_warnings INTERFACE)
if(MSVC)
  target_compile_options(fc_warnings INTERFACE /W4 /permissive- /utf-8 /wd4324)
  target_compile_definitions(fc_warnings INTERFACE _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
else()
  target_compile_options(fc_warnings INTERFACE -Wall -Wextra -Wshadow -Wconversion -Wno-sign-conversion)
endif()

add_subdirectory(core)

# hal/: interfaces only (header-only).
add_library(fc_hal INTERFACE)
target_include_directories(fc_hal INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/hal/include)
target_link_libraries(fc_hal INTERFACE fc_core)

add_subdirectory(drivers)

if(CMAKE_CROSSCOMPILING)
  # Embedded build: core only for now, plus a link check (no heap, hard-float ABI).
  add_subdirectory(hal/stm32h7)
else()
  enable_testing()
  add_subdirectory(tests)
  add_subdirectory(sim)
endif()
