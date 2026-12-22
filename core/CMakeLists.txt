add_library(fc_core STATIC
  src/arming.cpp
  src/estimator.cpp
  src/failsafe.cpp
  src/filters.cpp
  src/flight_controller.cpp
  src/mixer.cpp
  src/nav_filter.cpp
  src/pid.cpp
  src/rc.cpp
  src/scheduler.cpp
  src/loop_stats.cpp
)
target_include_directories(fc_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fc_core PRIVATE fc_warnings)

if(NOT MSVC)
  # The flight core must not need exceptions or RTTI.
  target_compile_options(fc_core PRIVATE -fno-exceptions -fno-rtti)
endif()
if(CMAKE_CROSSCOMPILING)
  # Flag accidental double-precision maths on the target (the M7 FPU has both, but float is
  # the intent everywhere except Biquad::gain_at, a tuning helper).
  target_compile_options(fc_core PRIVATE -Wdouble-promotion -ffunction-sections -fdata-sections)
endif()
