# Build the app, using the HAL and the two-phase solver

# Protocol parsing and dispatch, kept separate from I/O and motors so it can
# be unit tested.
add_library(app_core STATIC src/protocol.cpp src/bitmap_state.cpp)
target_include_directories(app_core PUBLIC include)
target_link_libraries(app_core PUBLIC hal twophase)

add_executable(cube_solver src/main.cpp)
target_link_libraries(cube_solver PRIVATE app_core)

if(BUILD_TESTING)
  add_executable(app_protocol_tests tests/protocol_tests.cpp)
  target_include_directories(app_protocol_tests
    PRIVATE ${PROJECT_SOURCE_DIR}/solver/tests)
  target_link_libraries(app_protocol_tests PRIVATE app_core)
  add_test(NAME app_protocol_tests COMMAND app_protocol_tests)
  set_tests_properties(app_protocol_tests PROPERTIES
    ENVIRONMENT "TWOPHASE_TABLE_DIR=${CMAKE_BINARY_DIR}/twophase"
    TIMEOUT 600)

  # Python client tests: fake executor, plus end-to-end against
  # `cube_solver --dry-run`.
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_FOUND AND NOT CMAKE_CROSSCOMPILING)
    add_test(NAME python_robot_tests
      COMMAND ${Python3_EXECUTABLE} -m unittest discover -s tests -v
      WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}/python)
    set(python_test_env
      "CUBE_SOLVER_BIN=$<TARGET_FILE:cube_solver>"
      "TWOPHASE_CLI=$<TARGET_FILE:twophase_cli>"
      "TWOPHASE_TABLE_DIR=${CMAKE_BINARY_DIR}/twophase")
    set_tests_properties(python_robot_tests PROPERTIES
      ENVIRONMENT "${python_test_env}"
      TIMEOUT 600)
  endif()
endif()
