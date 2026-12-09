#-----------------------------------------------------------------------------
# Requires CMake 3.11 or later (source-less add_executable() ).
#-----------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.11)

#-----------------------------------------------------------------------------
# Default build type is 'Release' if none is specified.
# Override with
# cmake .. -DCMAKE_BUILD_TYPE=<type> (e.g. Debug).
#
# Note: values passed via -D are cached and persist across reconfigure.
#
# Return to default:
# cmake .. -U CMAKE_BUILD_TYPE  (or delete build dir).
#-----------------------------------------------------------------------------
if(NOT CMAKE_BUILD_TYPE)
  message(STATUS "Setting build type to 'Release' as none was specified")
  set(CMAKE_BUILD_TYPE Release)
endif()

#-----------------------------------------------------------------------------
# Creating a user host application project in C.
#-----------------------------------------------------------------------------
project(raspberry_pi_example_project C)

#-----------------------------------------------------------------------------
# Enforce C99 standard (codebase uses C99 features;
# fail-fast if compiler lacks support)
#-----------------------------------------------------------------------------
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

#-----------------------------------------------------------------------------
# Sanity check that this is run in a supported environment.
#-----------------------------------------------------------------------------
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
   message(FATAL_ERROR
      "Building raspberry_pi_example_project for target system "
      "'${CMAKE_SYSTEM_NAME}' is not supported. "
      "A Linux environment (e.g. Raspberry Pi OS) is required.")
endif()

#-----------------------------------------------------------------------------
# Find the required library.
#-----------------------------------------------------------------------------
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBGPIOD REQUIRED IMPORTED_TARGET libgpiod)

#-----------------------------------------------------------------------------
# ADI example selection
#
# Configure and build in one command line, e.g.:
#   cmake -B build -DADI_EXAMPLE=simple16 && cmake --build build
#
# Valid options: the folder names in ADI_examples/ (speed_example, simple16,
# separate16, alltypes). Default: speed_example.
#
# The selected example is used directly from ADI_examples/<name>/; nothing is
# copied into src/. Its folder comes first in the include path, so its
# abcc_driver_config.h is the one the driver is compiled with.
#
# The selection is cached in the build directory. To switch, re-run CMake
# with another -DADI_EXAMPLE=<name>; the next build recompiles what changed.
#-----------------------------------------------------------------------------
file(GLOB ADI_EXAMPLE_CANDIDATES LIST_DIRECTORIES true
   RELATIVE ${PROJECT_SOURCE_DIR}/ADI_examples ${PROJECT_SOURCE_DIR}/ADI_examples/*)
set(ADI_EXAMPLES "")
foreach(candidate IN LISTS ADI_EXAMPLE_CANDIDATES)
   if(IS_DIRECTORY ${PROJECT_SOURCE_DIR}/ADI_examples/${candidate})
      list(APPEND ADI_EXAMPLES ${candidate})
   endif()
endforeach()
list(SORT ADI_EXAMPLES)

# Present the examples in this order; any other folder found in ADI_examples/
# is appended after them, sorted alphabetically.
set(ADI_EXAMPLES_PREFERRED_ORDER speed_example simple16 separate16 alltypes)
set(ADI_EXAMPLES_ORDERED "")
foreach(example IN LISTS ADI_EXAMPLES_PREFERRED_ORDER)
   if(example IN_LIST ADI_EXAMPLES)
      list(APPEND ADI_EXAMPLES_ORDERED ${example})
   endif()
endforeach()
foreach(example IN LISTS ADI_EXAMPLES)
   if(NOT example IN_LIST ADI_EXAMPLES_ORDERED)
      list(APPEND ADI_EXAMPLES_ORDERED ${example})
   endif()
endforeach()
set(ADI_EXAMPLES ${ADI_EXAMPLES_ORDERED})
string(REPLACE ";" ", " ADI_EXAMPLES_TEXT "${ADI_EXAMPLES}")
string(REPLACE ";" "\n    - " ADI_EXAMPLES_LIST "${ADI_EXAMPLES}")

set(ADI_EXAMPLE "speed_example" CACHE STRING
   "ADI example to build: ${ADI_EXAMPLES_TEXT}")
set_property(CACHE ADI_EXAMPLE PROPERTY STRINGS ${ADI_EXAMPLES})

if(NOT ADI_EXAMPLE IN_LIST ADI_EXAMPLES)
   message(FATAL_ERROR
      "  Unknown ADI example '${ADI_EXAMPLE}'.\n"
      "  Valid options:\n"
      "    - ${ADI_EXAMPLES_LIST}\n"
      "  Example: cmake -B build -DADI_EXAMPLE=simple16")
endif()

set(ADI_EXAMPLE_DIR ${PROJECT_SOURCE_DIR}/ADI_examples/${ADI_EXAMPLE})

# Validate existence of required files
set(ADI_NETWORK_DATA_SRC ${ADI_EXAMPLE_DIR}/abcc_network_data_parameters.c)
set(ADI_DRIVER_CONFIG_HDR ${ADI_EXAMPLE_DIR}/abcc_driver_config.h)

if(NOT EXISTS ${ADI_NETWORK_DATA_SRC} OR NOT EXISTS ${ADI_DRIVER_CONFIG_HDR})
   message(FATAL_ERROR
      "Selected example '${ADI_EXAMPLE}' is incomplete. "
      "Required files in ${ADI_EXAMPLE_DIR}: "
      "abcc_network_data_parameters.c, abcc_driver_config.h")
endif()

# Build include paths (example-specific headers take precedence)
set(ABCC_API_INCLUDE_DIRS
  ${ADI_EXAMPLE_DIR}
  ${PROJECT_SOURCE_DIR}/src/abcc_adaptation/
  ${PROJECT_SOURCE_DIR}/src/example_application/
  ${PROJECT_SOURCE_DIR}/src/example_application/Logprint/
)

message(STATUS "[ADI] Example: ${ADI_EXAMPLE}")
message(STATUS "[ADI] Config: ${ADI_DRIVER_CONFIG_HDR}")

#-----------------------------------------------------------------------------
# Export cfg-files for PLC engineering tools
#
# These files are NOT consumed by the application itself. They are imported
# into 3rd party PLC engineering tools (EtherCAT, EtherNet/IP, PROFIBUS,
# PROFINET). They are example-specific defining the I/O process data sizes.
#
# Exported to: ${CMAKE_BINARY_DIR}/cfg_files/
# The content always matches the currently selected ADI example: the folder is
# emptied first, so no files of a previously selected example are left behind.
# Editing a cfg file in the example folder re-runs CMake on the next build.
#-----------------------------------------------------------------------------
set(ADI_CFG_EXPORT_DIR ${CMAKE_BINARY_DIR}/cfg_files)
file(REMOVE_RECURSE ${ADI_CFG_EXPORT_DIR})

if(EXISTS ${ADI_EXAMPLE_DIR}/cfg_files)
   set(ADI_CFG_SUMMARY "${ADI_CFG_EXPORT_DIR}")
   file(COPY ${ADI_EXAMPLE_DIR}/cfg_files/ DESTINATION ${ADI_CFG_EXPORT_DIR})

   file(GLOB_RECURSE ADI_CFG_FILES ${ADI_EXAMPLE_DIR}/cfg_files/*)
   set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${ADI_CFG_FILES})

   # A readme documenting what's currently exported
   file(WRITE ${ADI_CFG_EXPORT_DIR}/README.txt
"cfg-files exported by CMake
=============================
Selected ADI example : ${ADI_EXAMPLE}
Source               : ${ADI_EXAMPLE_DIR}/cfg_files
Exported on          : configure time of ${CMAKE_BINARY_DIR}

These files are for import into PLC engineering tools. They match the
process data model compiled into the firmware built from this build dir.

To switch: cmake -B build -DADI_EXAMPLE=<name> && cmake --build build
Valid names: ${ADI_EXAMPLES_TEXT}
")
   message(STATUS "[ADI] cfg-files exported to: ${ADI_CFG_EXPORT_DIR}")
else()
   set(ADI_CFG_SUMMARY "none (no cfg_files directory in the example)")
   message(WARNING "[ADI] No cfg_files directory found for '${ADI_EXAMPLE}'")
   message(STATUS "[ADI] Ensure: ${ADI_EXAMPLE_DIR}/cfg_files exists")
endif()

#-----------------------------------------------------------------------------
# User host application sources (the network data parameters come from the
# selected ADI example).
#-----------------------------------------------------------------------------
set(raspberry_pi_example_SRCS
   ${PROJECT_SOURCE_DIR}/src/main.c
   ${ADI_NETWORK_DATA_SRC}
   ${PROJECT_SOURCE_DIR}/src/example_application/implemented_callback_functions.c
   ${PROJECT_SOURCE_DIR}/src/example_application/Logprint/logprint.c
   ${PROJECT_SOURCE_DIR}/src/abcc_adaptation/abcc_hardware_abstraction.c
)

#-----------------------------------------------------------------------------
# Include files (the driver configuration comes from the selected ADI example).
#-----------------------------------------------------------------------------
set(raspberry_pi_example_INCS
   ${PROJECT_SOURCE_DIR}/src/example_application/Logprint/logprint.h
   ${ADI_DRIVER_CONFIG_HDR}
   ${PROJECT_SOURCE_DIR}/src/abcc_adaptation/abcc_software_port.h
   ${PROJECT_SOURCE_DIR}/src/abcc_adaptation/abcc_types.h
)

#-----------------------------------------------------------------------------
# Creating a user host application executable target.
#-----------------------------------------------------------------------------
add_executable(raspberry_pi_example_project)

#-----------------------------------------------------------------------------
# Adding the 'user unique' sources to the user host application executable
# target. (The include files are added to keep the file and directory tree
# structure.)
#-----------------------------------------------------------------------------
target_sources(raspberry_pi_example_project PRIVATE
   ${raspberry_pi_example_SRCS}
   ${raspberry_pi_example_INCS}
)

#-----------------------------------------------------------------------------
# GNU extensions enabled: strerrordesc_np() requires _GNU_SOURCE (glibc only).
#-----------------------------------------------------------------------------
target_compile_definitions(raspberry_pi_example_project PRIVATE _GNU_SOURCE)

#-----------------------------------------------------------------------------
# The directory containing the Anybus CompactCom Driver API repository.
#-----------------------------------------------------------------------------
set(ABCC_API_DIR ${PROJECT_SOURCE_DIR}/lib/abcc-driver-api)

#-----------------------------------------------------------------------------
# Including the Anybus CompactCom Driver API's CMake module file.
#-----------------------------------------------------------------------------
include(${ABCC_API_DIR}/abcc-driver-api.cmake)

#-----------------------------------------------------------------------------
# Adding the Anybus CompactCom Driver API related include (.h) files
# to the user host application executable target.
#-----------------------------------------------------------------------------
target_include_directories(raspberry_pi_example_project PRIVATE
  ${ABCC_API_INCLUDE_DIRS}
)

#-----------------------------------------------------------------------------
# Linking the Anybus CompactCom Driver library to the executable target.
#-----------------------------------------------------------------------------
target_link_libraries(raspberry_pi_example_project PRIVATE
   -Wl,--whole-archive abcc_api -Wl,--no-whole-archive PkgConfig::LIBGPIOD
)

#-----------------------------------------------------------------------------
# Repeat the ADI selection at the end of the build output, so it is not lost
# in the compiler output above. The target runs on every build (also when
# nothing needed recompiling) and only after the executable has been linked.
#-----------------------------------------------------------------------------
add_custom_target(ADI_example_${ADI_EXAMPLE} ALL
   COMMAND ${CMAKE_COMMAND} -E echo ""
   COMMAND ${CMAKE_COMMAND} -E echo "-- [ADI] Example: ${ADI_EXAMPLE}"
   COMMAND ${CMAKE_COMMAND} -E echo "-- [ADI] Config: ${ADI_DRIVER_CONFIG_HDR}"
   COMMAND ${CMAKE_COMMAND} -E echo "-- [ADI] cfg-files exported to: ${ADI_CFG_SUMMARY}"
   DEPENDS raspberry_pi_example_project
   VERBATIM
)