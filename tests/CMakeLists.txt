add_executable(fc_tests
  test_main.cpp
  test_math.cpp
  test_filters.cpp
  test_pid.cpp
  test_mixer.cpp
  test_estimator.cpp
  test_arming.cpp
  test_scheduler.cpp
  test_loop_stats.cpp
)
target_link_libraries(fc_tests PRIVATE fc_core fc_warnings)

# One ctest entry per group.
foreach(group math filters pid mixer estimator arming failsafe disarm_path scheduler log loop_stats)
  add_test(NAME ${group} COMMAND fc_tests ${group})
endforeach()
