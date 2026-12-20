# Sensor and receiver drivers: device logic only (register sequences, decoding, scaling,
# protocol parsing). No MCU registers: the bus underneath is an interface, so everything here
# builds and is unit-tested on the PC, and the STM32 board code supplies the real buses.
add_library(fc_drivers STATIC
  src/bmi088.cpp
  src/bmp581.cpp
  src/ibus.cpp
  src/ist83xx.cpp
  src/ublox.cpp
  src/usb_cdc.cpp
)
target_include_directories(fc_drivers PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fc_drivers PUBLIC fc_hal PRIVATE fc_warnings)
if(NOT MSVC)
  target_compile_options(fc_drivers PRIVATE -fno-exceptions -fno-rtti)
endif()
if(CMAKE_CROSSCOMPILING)
  target_compile_options(fc_drivers PRIVATE -Wdouble-promotion -ffunction-sections -fdata-sections)
endif()
