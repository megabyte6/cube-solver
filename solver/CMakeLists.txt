# Two-phase Rubik's cube solver: a port of Kociemba's RubikTwoPhase.

find_package(Threads REQUIRED)

add_library(twophase STATIC
  src/cubiecube.cpp
  src/facecube.cpp
  src/solver.cpp
  src/symmetry.cpp
  src/tables.cpp
)
target_include_directories(twophase PUBLIC include)
target_link_libraries(twophase PUBLIC Threads::Threads)

# CLI: solve a cube, run the performance test or pre-generate the tables.
add_executable(twophase_cli tools/twophase_cli.cpp)
target_link_libraries(twophase_cli PRIVATE twophase)
set_target_properties(twophase_cli PROPERTIES OUTPUT_NAME twophase)

if(BUILD_TESTING)
  add_executable(twophase_unit_tests tests/unit_tests.cpp)
  target_link_libraries(twophase_unit_tests PRIVATE twophase)
  add_test(NAME twophase_unit_tests COMMAND twophase_unit_tests)

  # Needs the ~80 MB tables; generates them into the build tree on first run.
  add_executable(twophase_solver_tests tests/solver_tests.cpp)
  target_link_libraries(twophase_solver_tests PRIVATE twophase)
  add_test(NAME twophase_solver_tests COMMAND twophase_solver_tests)
  set_tests_properties(twophase_solver_tests PROPERTIES
    ENVIRONMENT "TWOPHASE_TABLE_DIR=${CMAKE_BINARY_DIR}/twophase"
    TIMEOUT 1800)
endif()
