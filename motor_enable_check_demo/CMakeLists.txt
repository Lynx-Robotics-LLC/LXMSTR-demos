add_executable(motor_enable_check_demo
  main.cpp
)

target_link_libraries(motor_enable_check_demo PRIVATE lxmaster::ecnet Threads::Threads)

set_target_properties(motor_enable_check_demo PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
