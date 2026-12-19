file(GLOB FLUKT_UNIT_TEST_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/unit/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/validation/*.cpp")

add_executable(flukt_tests ${FLUKT_UNIT_TEST_SOURCES})
target_link_libraries(flukt_tests PRIVATE flukt flukt_doctest)
target_include_directories(flukt_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/validation")
flukt_program_options(flukt_tests)
target_compile_definitions(flukt_tests PRIVATE
    FLUKT_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data"
    FLUKT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

add_test(NAME unit COMMAND flukt_tests)

# The example plugin (examples/plugins/airbrake), which the tests load. Built as any plugin is:
# plain C with only flukt_plugin.h, not linked with Flukt.
if(NOT EMSCRIPTEN)
    add_library(flukt_example_plugin MODULE
        "${PROJECT_SOURCE_DIR}/examples/plugins/airbrake/airbrake_plugin.c")
    target_include_directories(flukt_example_plugin PRIVATE "${PROJECT_SOURCE_DIR}/include")
    set_target_properties(flukt_example_plugin PROPERTIES
        PREFIX "" OUTPUT_NAME airbrake_plugin C_VISIBILITY_PRESET hidden
        C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF
        LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/plugins"
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/plugins")
    if(MSVC)
        target_compile_options(flukt_example_plugin PRIVATE /W4
            $<$<BOOL:${FLUKT_WARNINGS_AS_ERRORS}>:/WX>)
        # snprintf is standard C; Microsoft's library would have its own.
        target_compile_definitions(flukt_example_plugin PRIVATE _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(flukt_example_plugin PRIVATE -Wall -Wextra -Wpedantic
            $<$<BOOL:${FLUKT_WARNINGS_AS_ERRORS}>:-Werror>)
    endif()
    # The C mathematics library is separate on Linux.
    find_library(FLUKT_LIBM m)
    if(FLUKT_LIBM)
        target_link_libraries(flukt_example_plugin PRIVATE "${FLUKT_LIBM}")
    endif()
    add_dependencies(flukt_tests flukt_example_plugin)
    target_compile_definitions(flukt_tests PRIVATE
        FLUKT_EXAMPLE_PLUGIN="$<TARGET_FILE:flukt_example_plugin>")
endif()

# The C interface, from a program written in C.
if(TARGET flukt_c)
    add_executable(flukt_c_test c/test_c_api.c)
    target_link_libraries(flukt_c_test PRIVATE flukt_c)
    # The C mathematics library is separate on Linux.
    find_library(FLUKT_LIBM m)
    if(FLUKT_LIBM)
        target_link_libraries(flukt_c_test PRIVATE "${FLUKT_LIBM}")
    endif()
    target_compile_definitions(flukt_c_test PRIVATE FLUKT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
    if(TARGET flukt_example_plugin)
        add_dependencies(flukt_c_test flukt_example_plugin)
        target_compile_definitions(flukt_c_test PRIVATE
            FLUKT_EXAMPLE_PLUGIN="$<TARGET_FILE:flukt_example_plugin>")
    endif()
    set_target_properties(flukt_c_test PROPERTIES
        C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF
        RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin"
        # Linked by the C++ driver, which brings the C++ parts of the sanitizers' runtime.
        LINKER_LANGUAGE CXX)
    # C, so the C++ warning options of flukt_target_options do not apply.
    if(MSVC)
        target_compile_options(flukt_c_test PRIVATE /W4 $<$<BOOL:${FLUKT_WARNINGS_AS_ERRORS}>:/WX>)
    else()
        target_compile_options(flukt_c_test PRIVATE -Wall -Wextra -Wpedantic
            $<$<BOOL:${FLUKT_WARNINGS_AS_ERRORS}>:-Werror>)
    endif()
    add_test(NAME c_api COMMAND flukt_c_test)
endif()

# Flukt's units on their own (flukt::units), as other programs may copy them: units.cpp and
# a test built with only units.hpp and error_base.hpp on the include path, so that the build
# fails if the units come to need more of Flukt.
set(FLUKT_UNITS_ALONE_INCLUDE "${CMAKE_CURRENT_BINARY_DIR}/units_alone/include")
foreach(header units.hpp error_base.hpp)
    configure_file("${PROJECT_SOURCE_DIR}/include/flukt/core/${header}"
        "${FLUKT_UNITS_ALONE_INCLUDE}/flukt/core/${header}" COPYONLY)
endforeach()
add_executable(flukt_units_alone units_alone/units_alone.cpp
    "${PROJECT_SOURCE_DIR}/src/core/units.cpp")
target_include_directories(flukt_units_alone PRIVATE "${FLUKT_UNITS_ALONE_INCLUDE}")
target_compile_features(flukt_units_alone PRIVATE cxx_std_20)
flukt_program_options(flukt_units_alone)
add_test(NAME units_alone COMMAND flukt_units_alone)
