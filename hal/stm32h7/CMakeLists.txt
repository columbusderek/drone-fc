# STM32H7 target. Until the NUCLEO-H753ZI arrives this only builds a link check: a bare-metal
# ELF that runs FlightController::step() in a loop, linked with -nostartfiles and WITHOUT an
# _sbrk, so any heap use in the flight path (malloc/new) fails the link.

add_executable(fc_link_check link_check/link_check.cpp)
target_link_libraries(fc_link_check PRIVATE fc_core fc_warnings)
target_compile_options(fc_link_check PRIVATE -ffunction-sections -fdata-sections)
target_link_options(fc_link_check PRIVATE
  -nostartfiles
  -T${CMAKE_CURRENT_SOURCE_DIR}/link_check/stm32h743_check.ld
  -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/fc_link_check.map
  -Wl,--print-memory-usage
)
set_target_properties(fc_link_check PROPERTIES SUFFIX ".elf")

add_custom_command(TARGET fc_link_check POST_BUILD
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:fc_link_check>
  COMMENT "Size of the link-check ELF")
