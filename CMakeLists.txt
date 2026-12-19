cmake_minimum_required(VERSION 3.25)

project(flukt
    VERSION 0.6.1
    DESCRIPTION "Flukt, a simulation framework for flying rigid bodies"
    LANGUAGES C CXX)

option(FLUKT_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(FLUKT_BUILD_BENCHMARKS "Build the benchmarks" ${PROJECT_IS_TOP_LEVEL})
option(FLUKT_BUILD_CLI "Build the command-line program" ${PROJECT_IS_TOP_LEVEL})
option(FLUKT_BUILD_PYTHON "Build the Python module (downloads pybind11)" OFF)
option(FLUKT_BUILD_FMU "Build the library inside FMUs (flukt fmu)" ON)
option(FLUKT_BUILD_MATLAB "Build the MEX file of the MATLAB toolbox (needs MATLAB)" OFF)
if(EMSCRIPTEN)
    set(FLUKT_C_API_DEFAULT OFF)
else()
    set(FLUKT_C_API_DEFAULT ${PROJECT_IS_TOP_LEVEL})
endif()
option(FLUKT_BUILD_C_API "Build the plain C interface as a shared library (flukt_c)" ${FLUKT_C_API_DEFAULT})
option(FLUKT_WITH_LUA "Build with Lua scripting" ON)
option(FLUKT_WITH_ERFA "Build with ERFA for Earth orientation and time scales" ON)
option(FLUKT_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(FLUKT_SANITIZE "Build with the address and undefined-behaviour sanitizers (GCC and Clang)" OFF)
option(FLUKT_INSTALL "Install the library, its headers, the programs and the CMake package" ${PROJECT_IS_TOP_LEVEL})
option(FLUKT_BOUNDS_CHECKS "Check every index into spans, vectors and strings (the standard library's own checks); on with FLUKT_SANITIZE" OFF)

include(GNUInstallDirs)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Options that must apply to every target, third-party code included.
if(EMSCRIPTEN)
    # Setup errors are C++ exceptions; WebAssembly exceptions cost nothing when none is thrown.
    add_compile_options(-fwasm-exceptions)
    add_link_options(-fwasm-exceptions)
endif()
if(FLUKT_SANITIZE)
    if(MSVC)
        message(FATAL_ERROR "FLUKT_SANITIZE is only supported with GCC and Clang")
    endif()
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()
if(FLUKT_SANITIZE OR FLUKT_BOUNDS_CHECKS)
    # libstdc++ (GCC), libc++ (Clang, Apple) and Microsoft's library each check indices into
    # std::span, std::vector and others with these; none changes the binary interface.
    add_compile_definitions(_GLIBCXX_ASSERTIONS
                            _LIBCPP_HARDENING_MODE=_LIBCPP_HARDENING_MODE_EXTENSIVE
                            _MSVC_STL_HARDENING=1)
endif()
if(WIN32)
    # Flukt's libraries run inside other programs (MATLAB, the tools that import FMUs, Python),
    # which may have loaded an older msvcp140.dll than the one Visual Studio 2022 17.10 and later
    # build against: MATLAB R2022b's is 14.29. std::mutex's constexpr constructor from those
    # versions crashes in an older one; this keeps the constructor that works with every version.
    # (Microsoft's standard library, with MSVC or Clang; MinGW's ignores it.)
    add_compile_definitions(_DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR)
endif()

include(cmake/FluktOptions.cmake)

add_subdirectory(third_party)

# Version and Git revision headers.
set(FLUKT_GENERATED_DIR "${PROJECT_BINARY_DIR}/generated")
configure_file(cmake/flukt_version.hpp.in "${FLUKT_GENERATED_DIR}/flukt_version.hpp" @ONLY)
add_custom_target(flukt_revision
    COMMAND "${CMAKE_COMMAND}"
        "-DSOURCE_DIR=${PROJECT_SOURCE_DIR}"
        "-DOUTPUT=${FLUKT_GENERATED_DIR}/flukt_revision.hpp"
        -P "${PROJECT_SOURCE_DIR}/cmake/GenerateRevision.cmake"
    BYPRODUCTS "${FLUKT_GENERATED_DIR}/flukt_revision.hpp"
    COMMENT "Reading the Git revision"
    VERBATIM)

# The units, a library of their own that needs only the standard library (units.hpp), so that
# other programs can use Flukt's units without the rest of Flukt: flukt::units.
set(FLUKT_UNITS_FILES
    "${PROJECT_SOURCE_DIR}/src/core/units.cpp"
    "${PROJECT_SOURCE_DIR}/include/flukt/core/units.hpp"
    "${PROJECT_SOURCE_DIR}/include/flukt/core/error_base.hpp")
add_library(flukt_units STATIC ${FLUKT_UNITS_FILES})
add_library(flukt::units ALIAS flukt_units)
set_target_properties(flukt_units PROPERTIES EXPORT_NAME units POSITION_INDEPENDENT_CODE ON)
target_compile_features(flukt_units PUBLIC cxx_std_20)
target_include_directories(flukt_units
    PUBLIC "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
           "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
flukt_target_options(flukt_units)

# The library.
file(GLOB_RECURSE FLUKT_SOURCES CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/src/*.cpp")
file(GLOB_RECURSE FLUKT_HEADERS CONFIGURE_DEPENDS
    "${PROJECT_SOURCE_DIR}/include/flukt/*.hpp"
    "${PROJECT_SOURCE_DIR}/src/*.hpp")
list(REMOVE_ITEM FLUKT_SOURCES ${FLUKT_UNITS_FILES})
list(REMOVE_ITEM FLUKT_HEADERS ${FLUKT_UNITS_FILES})
add_library(flukt STATIC ${FLUKT_SOURCES} ${FLUKT_HEADERS})
add_library(flukt::flukt ALIAS flukt)
# Programs that use Flukt's C++ headers need C++20 too.
target_compile_features(flukt PUBLIC cxx_std_20)
add_dependencies(flukt flukt_revision)
target_include_directories(flukt
    PUBLIC "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
           "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
    PRIVATE "${PROJECT_SOURCE_DIR}/src" "${FLUKT_GENERATED_DIR}")
target_link_libraries(flukt PUBLIC flukt_units flukt_json)
# Plugins are loaded with dlopen, which older C libraries keep in libdl.
if(CMAKE_DL_LIBS)
    target_link_libraries(flukt PRIVATE ${CMAKE_DL_LIBS})
endif()
if(NOT EMSCRIPTEN)
    find_package(Threads REQUIRED)
    target_link_libraries(flukt PUBLIC Threads::Threads)
endif()
if(FLUKT_WITH_LUA)
    target_link_libraries(flukt PRIVATE flukt_lua)
    target_compile_definitions(flukt PUBLIC FLUKT_WITH_LUA=1)
endif()
if(FLUKT_WITH_ERFA)
    target_link_libraries(flukt PRIVATE flukt_erfa)
    target_compile_definitions(flukt PUBLIC FLUKT_WITH_ERFA=1)
endif()
target_link_libraries(flukt PRIVATE flukt_geodesic)
set_target_properties(flukt PROPERTIES POSITION_INDEPENDENT_CODE ON)
flukt_target_options(flukt)

# What a plugin needs: only the header flukt_plugin.h (plugins.md).
add_library(flukt_plugin INTERFACE)
add_library(flukt::plugin ALIAS flukt_plugin)
set_target_properties(flukt_plugin PROPERTIES EXPORT_NAME plugin)
target_include_directories(flukt_plugin INTERFACE
    "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
include(cmake/FluktPlugin.cmake)

if(FLUKT_BUILD_C_API)
    add_subdirectory(bindings/c)
endif()
if(FLUKT_BUILD_FMU AND NOT EMSCRIPTEN)
    add_subdirectory(bindings/fmi)
endif()
if(FLUKT_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
if(FLUKT_BUILD_BENCHMARKS)
    add_subdirectory(bench)
endif()
if(FLUKT_BUILD_CLI)
    add_subdirectory(apps)
endif()
if(FLUKT_BUILD_PYTHON)
    add_subdirectory(bindings/python)
endif()
if(FLUKT_BUILD_MATLAB)
    add_subdirectory(bindings/matlab)
endif()
if(EMSCRIPTEN)
    add_subdirectory(bindings/wasm)
endif()

# Installing: the library, its headers, the programs and a CMake package, so that other
# projects can use find_package(flukt) (cpp.md). Wheels install the Python package instead.
if(FLUKT_INSTALL AND NOT SKBUILD AND NOT EMSCRIPTEN)
    include(CMakePackageConfigHelpers)
    set(FLUKT_INSTALL_TARGETS flukt flukt_units flukt_json flukt_plugin flukt_geodesic)
    if(FLUKT_WITH_LUA)
        list(APPEND FLUKT_INSTALL_TARGETS flukt_lua)
    endif()
    if(FLUKT_WITH_ERFA)
        list(APPEND FLUKT_INSTALL_TARGETS flukt_erfa)
    endif()
    install(TARGETS ${FLUKT_INSTALL_TARGETS} EXPORT fluktTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
    install(DIRECTORY "${PROJECT_SOURCE_DIR}/include/flukt"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
    install(DIRECTORY "${PROJECT_SOURCE_DIR}/third_party/json/include/nlohmann"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/flukt/third_party")
    install(FILES "${PROJECT_SOURCE_DIR}/third_party/json/LICENSE.MIT"
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/flukt/third_party/nlohmann")
    install(EXPORT fluktTargets NAMESPACE flukt::
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/flukt")
    configure_package_config_file(cmake/fluktConfig.cmake.in
        "${PROJECT_BINARY_DIR}/fluktConfig.cmake"
        INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/flukt")
    # The C++ interface may change between minor versions before 1.0.
    write_basic_package_version_file("${PROJECT_BINARY_DIR}/fluktConfigVersion.cmake"
        COMPATIBILITY SameMinorVersion)
    install(FILES "${PROJECT_BINARY_DIR}/fluktConfig.cmake"
        "${PROJECT_BINARY_DIR}/fluktConfigVersion.cmake"
        "${PROJECT_SOURCE_DIR}/cmake/FluktPlugin.cmake"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/flukt")
    if(TARGET flukt_cli)
        install(TARGETS flukt_cli RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
    endif()
    if(TARGET flukt_fmu)
        # Next to the program, which looks for it there.
        install(TARGETS flukt_fmu
            RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
            LIBRARY DESTINATION "${CMAKE_INSTALL_BINDIR}")
    endif()
    if(TARGET flukt_c)
        install(TARGETS flukt_c
            ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
            LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
            RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
    endif()
    install(FILES "${PROJECT_SOURCE_DIR}/LICENSE" DESTINATION "${CMAKE_INSTALL_DATADIR}/flukt")
endif()
