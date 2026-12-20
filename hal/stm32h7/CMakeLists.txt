# STM32H7 target (arm-none-eabi-gcc, Cortex-M7 hard-float).
#
#   fc_link_check: bare-metal ELF that runs FlightController::step() in a loop, linked without
#                  an _sbrk, so heap use in the flight path fails the link. Never flashed.
#   fc_d0:         D0 bring-up for the NUCLEO-H753ZI (board/d0_main.cpp): 480 MHz clocks,
#                  2 kHz TIM6 loop with DWT timing, USART3 log. Builds fc_d0.bin to flash.
#   fc_d1:         D1 sensor bench: BMI088 on I2C1 with data-ready on PE7, i-BUS on USART6,
#                  BMP581 on SPI4, u-blox GPS on UART4, its compass on I2C1.
#   fc_bringup:    first firmware for the FC rev A board (docs/FC_BRINGUP.md stages 5-7): sensors,
#                  supplies and SD card, log over USB, no motor output.
#   fc_bringup_nucleo: the same program for the Nucleo, to try it before the boards arrive.

set(CMSIS_INCLUDES
  ${PROJECT_SOURCE_DIR}/third_party/cmsis_core/Include
  ${PROJECT_SOURCE_DIR}/third_party/cmsis_device_h7/Include)

add_executable(fc_link_check link_check/link_check.cpp)
target_link_libraries(fc_link_check PRIVATE fc_core fc_warnings)
target_compile_options(fc_link_check PRIVATE -ffunction-sections -fdata-sections)
target_link_options(fc_link_check PRIVATE
  -nostartfiles
  -T${CMAKE_CURRENT_SOURCE_DIR}/link_check/stm32h743_check.ld
  -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/fc_link_check.map
  -Wl,--print-memory-usage
  -Wl,--no-warn-rwx-segments
)
set_target_properties(fc_link_check PROPERTIES SUFFIX ".elf")

# Board images: startup + clocks + small peripherals, plus one main per stage.
function(fc_board_image name)
  add_executable(${name}
    board/startup_h7.c
    board/sysclk_h7.cpp
    board/periph_h7.cpp
    ${ARGN}
  )
  target_include_directories(${name} SYSTEM PRIVATE ${CMSIS_INCLUDES})
  target_include_directories(${name} PRIVATE board)
  target_compile_definitions(${name} PRIVATE STM32H743xx)
  target_link_libraries(${name} PRIVATE fc_drivers fc_hal fc_core fc_warnings)
  target_compile_options(${name} PRIVATE -ffunction-sections -fdata-sections -g)
  target_link_options(${name} PRIVATE
    -nostartfiles
    -T${CMAKE_CURRENT_SOURCE_DIR}/board/stm32h743.ld
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${name}.map
    -Wl,--print-memory-usage
    -Wl,--no-warn-rwx-segments
  )
  set_target_properties(${name} PROPERTIES SUFFIX ".elf")
  add_custom_command(TARGET ${name} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}> ${CMAKE_CURRENT_BINARY_DIR}/${name}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${name}> ${CMAKE_CURRENT_BINARY_DIR}/${name}.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${name}>
    COMMENT "${name}.bin / ${name}.hex")
endfunction()

fc_board_image(fc_d0 board/d0_main.cpp)
fc_board_image(fc_d1 board/i2c_h7.cpp board/spi_h7.cpp board/uart_gps_h7.cpp board/d1_main.cpp)

set(BRINGUP_SOURCES board/adc_h7.cpp board/i2c_h7.cpp board/sd_h7.cpp board/spi1_h7.cpp
    board/spi_h7.cpp board/uart_gps_h7.cpp board/usb_h7.cpp board/bringup_main.cpp)
fc_board_image(fc_bringup ${BRINGUP_SOURCES})
target_compile_definitions(fc_bringup PRIVATE FC_BOARD_REV_A)
fc_board_image(fc_bringup_nucleo ${BRINGUP_SOURCES})
