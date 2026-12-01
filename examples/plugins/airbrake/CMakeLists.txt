# Builds the example plugin on its own. It needs only Flukt's header flukt_plugin.h:
#   cmake -S . -B build -DFLUKT_INCLUDE_DIR=<the folder that holds flukt/flukt_plugin.h>
#   cmake --build build --config Release
# From Python, the folder is flukt.plugin_include_dir().
cmake_minimum_required(VERSION 3.20)
project(airbrake_plugin LANGUAGES C)

set(FLUKT_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../include" CACHE PATH
    "The folder that holds flukt/flukt_plugin.h")
if(NOT EXISTS "${FLUKT_INCLUDE_DIR}/flukt/flukt_plugin.h")
    message(FATAL_ERROR "flukt/flukt_plugin.h is not in FLUKT_INCLUDE_DIR (${FLUKT_INCLUDE_DIR})")
endif()

add_library(airbrake_plugin MODULE airbrake_plugin.c)
target_include_directories(airbrake_plugin PRIVATE "${FLUKT_INCLUDE_DIR}")
# Plugins are loaded by name: no "lib" in front; only the two entry points are exported.
set_target_properties(airbrake_plugin PROPERTIES PREFIX "" C_VISIBILITY_PRESET hidden)
# The C mathematics library is separate on Linux.
find_library(LIBM m)
if(LIBM)
    target_link_libraries(airbrake_plugin PRIVATE "${LIBM}")
endif()
