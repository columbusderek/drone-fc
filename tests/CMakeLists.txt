add_executable(fc_tests
  test_main.cpp
  test_math.cpp
  test_filters.cpp
  test_pid.cpp
  test_mixer.cpp
  test_estimator.cpp
  test_gyro_zero.cpp
  test_arming.cpp
  test_flight_controller.cpp
  test_scheduler.cpp
  test_loop_stats.cpp
  test_drivers.cpp
  test_nav_filter.cpp
)
target_link_libraries(fc_tests PRIVATE fc_core fc_drivers fc_warnings)

# One ctest entry per group.
foreach(group math filters pid mixer estimator gyro_zero arming failsafe disarm_path armed_path no_surprise_arming scheduler log loop_stats drivers nav_filter)
  add_test(NAME ${group} COMMAND fc_tests ${group})
endforeach()
