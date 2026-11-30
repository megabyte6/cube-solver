# CMakeList.txt for HAL
#   Build a library (`hal`) which exposes the header files as "hal/*.hpp"

add_library(hal STATIC
  src/dry_run_motors.cpp
  src/gpio_motors.cpp
)
target_include_directories(hal PUBLIC include)

# Real motors need libgpiod v2. Without it only the --dry-run backend is
# available.
set(HAL_GPIO "AUTO" CACHE STRING
  "Build the libgpiod motor backend (AUTO, ON, OFF)")
set_property(CACHE HAL_GPIO PROPERTY STRINGS AUTO ON OFF)

if(NOT HAL_GPIO STREQUAL "OFF")
  find_package(PkgConfig QUIET)
  if(PKG_CONFIG_FOUND)
    pkg_check_modules(GPIOD IMPORTED_TARGET libgpiod>=2)
  endif()
  if(GPIOD_FOUND)
    target_link_libraries(hal PRIVATE PkgConfig::GPIOD)
    target_compile_definitions(hal PRIVATE HAL_HAVE_GPIOD)
    message(STATUS
      "HAL: libgpiod ${GPIOD_VERSION} found, GPIO motor backend enabled")
  elseif(HAL_GPIO STREQUAL "ON")
    message(FATAL_ERROR "HAL_GPIO=ON but libgpiod >= 2 was not found")
  else()
    message(WARNING "HAL: libgpiod >= 2 not found; building without motor "
      "support (only --dry-run works)")
  endif()
endif()

# Bench-test CLI: `cube_motor U F2 R-` turns faces directly
# (`--dry-run` only logs).
add_executable(cube_motor tools/cube_motor.cpp)
target_link_libraries(cube_motor PRIVATE hal)
