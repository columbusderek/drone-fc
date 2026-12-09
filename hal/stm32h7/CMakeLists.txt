# STM32H7 target (arm-none-eabi-gcc, Cortex-M7 hard-float).
#
#   fc_link_check: bare-metal ELF that runs FlightController::step() in a loop, linked without
#                  an _sbrk, so heap use in the flight path fails the link. Never flashed.
#   fc_d0:         D0 bring-up for the NUCLEO-H753ZI (board/d0_main.cpp): 480 MHz clocks,
#                  2 kHz TIM6 loop with DWT timing, USART3 log. Builds fc_d0.bin to flash.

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

add_executable(fc_d0
  board/startup_h7.c
  board/sysclk_h7.cpp
  board/periph_h7.cpp
  board/d0_main.cpp
)
target_include_directories(fc_d0 SYSTEM PRIVATE ${CMSIS_INCLUDES})
target_include_directories(fc_d0 PRIVATE board)
target_compile_definitions(fc_d0 PRIVATE STM32H743xx)
target_link_libraries(fc_d0 PRIVATE fc_hal fc_core fc_warnings)
target_compile_options(fc_d0 PRIVATE -ffunction-sections -fdata-sections -g)
target_link_options(fc_d0 PRIVATE
  -nostartfiles
  -T${CMAKE_CURRENT_SOURCE_DIR}/board/stm32h743.ld
  -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/fc_d0.map
  -Wl,--print-memory-usage
  -Wl,--no-warn-rwx-segments
)
set_target_properties(fc_d0 PROPERTIES SUFFIX ".elf")

add_custom_command(TARGET fc_d0 POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:fc_d0> ${CMAKE_CURRENT_BINARY_DIR}/fc_d0.bin
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:fc_d0> ${CMAKE_CURRENT_BINARY_DIR}/fc_d0.hex
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:fc_d0>
  COMMENT "fc_d0.bin / fc_d0.hex")
