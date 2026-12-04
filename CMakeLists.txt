# CMake Build Configuration for root of project
cmake_minimum_required(VERSION 3.18)
project(cube_solver
  VERSION 1.0
  DESCRIPTION "Rubik's Cube Solver"
  LANGUAGES C CXX)

# Emit compile_commands.json so clangd (and other tooling) knows the real
# per-file include paths, instead of guessing.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# The Nix compiler wrappers add the standard library and dependency
# (e.g. libgpiod) include paths through environment variables, which editors'
# clangd never sees. Spell them out on every command line so
# compile_commands.json is self-contained. (Must come after project().)
macro(make_compile_commands_self_contained)
  foreach(lang C CXX)
    set(CMAKE_${lang}_STANDARD_INCLUDE_DIRECTORIES
      ${CMAKE_${lang}_IMPLICIT_INCLUDE_DIRECTORIES})
  endforeach()
endmacro()
make_compile_commands_self_contained()

# Default to an optimised build: table generation and search are CPU heavy.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Compiler options (inherited by sub-folders)
set(CMAKE_C_STANDARD 23)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Werror -Wpedantic -Wextra)
add_compile_options(-fdiagnostics-color)

# AddressSanitizer: on by default for Debug builds, off otherwise.
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(_asan_default ON)
else()
  set(_asan_default OFF)
endif()
option(ENABLE_ASAN "Build with AddressSanitizer" ${_asan_default})
if(ENABLE_ASAN)
  add_compile_options(-fsanitize=address)
  add_link_options(-fsanitize=address)
endif()

# Enable PThread library for linking
add_compile_options(-pthread)
add_link_options(-pthread)

option(BUILD_TESTING "Build the unit tests" ON)
if(BUILD_TESTING)
  enable_testing()
endif()

# What folders to build
add_subdirectory(hal)
add_subdirectory(solver)
add_subdirectory(app)
