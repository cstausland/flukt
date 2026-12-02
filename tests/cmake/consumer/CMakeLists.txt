# A project that uses an installed Flukt (find_package(flukt)): a C++ program that flies a
# configuration, and the example plugin built with flukt_add_plugin. tests/cmake/check_package.cmake
# installs Flukt, builds this project and runs it.
cmake_minimum_required(VERSION 3.25)
project(flukt_consumer LANGUAGES C CXX)

# The version that check_package.cmake built (major.minor).
find_package(flukt ${FLUKT_VERSION} REQUIRED)

add_executable(consumer consumer.cpp)
target_link_libraries(consumer PRIVATE flukt::flukt)

flukt_add_plugin(airbrake_plugin "${EXAMPLE_PLUGIN_SOURCE}")
find_library(LIBM m)
if(LIBM)
    target_link_libraries(airbrake_plugin PRIVATE "${LIBM}")
endif()
if(MSVC)
    target_compile_definitions(airbrake_plugin PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()
