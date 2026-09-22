add_executable(state_walk_demo
  main.cpp
)

target_link_libraries(state_walk_demo PRIVATE lxmaster::ecnet Threads::Threads)

set_target_properties(state_walk_demo PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
