add_executable(fc_sim main.cpp quad_model.cpp)
target_link_libraries(fc_sim PRIVATE fc_core fc_hal fc_warnings)

# Scenarios as tests too (they assert the D3 exit criteria). Logs go to build/<cfg>/logs.
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/logs)
foreach(sc hover rate_step angle_step rc_loss motor_failure disarm_switch low_battery gyro_stale
           gyro_saturation loop_overrun wind throttle_chop)
  add_test(NAME sim_${sc} COMMAND fc_sim ${sc} --out ${CMAKE_BINARY_DIR}/logs)
endforeach()

# Position filter against the truth, 30 runs each with fresh sensor errors.
add_executable(nav_sim nav_main.cpp quad_model.cpp)
target_link_libraries(nav_sim PRIVATE fc_core fc_hal fc_warnings)
foreach(fl rich grass grass_gps_lost grass_no_gps grass_flow_fails straight_no_gps straight_gps_lost rich_no_gps vision_wrong)
  add_test(NAME nav_${fl} COMMAND nav_sim ${fl})
endforeach()
