add_executable(fc_sim main.cpp quad_model.cpp)
target_link_libraries(fc_sim PRIVATE fc_core fc_hal fc_warnings)

# Scenarios as tests too (they assert the D3 exit criteria). Logs go to build/<cfg>/logs.
file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/logs)
foreach(sc hover rate_step angle_step rc_loss motor_failure disarm_switch low_battery gyro_stale
           gyro_saturation loop_overrun wind)
  add_test(NAME sim_${sc} COMMAND fc_sim ${sc} --out ${CMAKE_BINARY_DIR}/logs)
endforeach()
