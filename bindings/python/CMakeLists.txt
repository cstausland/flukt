# The Python module.

set(PYBIND11_FINDPYTHON ON)
# pybind11 from the Python environment (pip install of the package brings it), else downloaded.
find_package(pybind11 3 CONFIG QUIET)
if(NOT pybind11_FOUND)
    include(FetchContent)
    FetchContent_Declare(pybind11
        GIT_REPOSITORY https://github.com/pybind/pybind11.git
        GIT_TAG v3.1.0
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(pybind11)
endif()

pybind11_add_module(_flukt module.cpp)
target_link_libraries(_flukt PRIVATE flukt)
flukt_target_options(_flukt)

# Build the package in one folder: <build>/python/flukt/{__init__.py, _flukt.*}.
set(FLUKT_PYTHON_PACKAGE_DIR "${PROJECT_BINARY_DIR}/python/flukt")
set_target_properties(_flukt PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "$<1:${FLUKT_PYTHON_PACKAGE_DIR}>"
    RUNTIME_OUTPUT_DIRECTORY "$<1:${FLUKT_PYTHON_PACKAGE_DIR}>")
set(FLUKT_PYTHON_SOURCES __init__.py __main__.py mcp_server.py)
foreach(file IN LISTS FLUKT_PYTHON_SOURCES)
    add_custom_command(TARGET _flukt POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/flukt/${file}" "${FLUKT_PYTHON_PACKAGE_DIR}/${file}"
        VERBATIM)
endforeach()
# The skill for AI agents, which python -m flukt skill writes out.
set(FLUKT_SKILL_FILE "${PROJECT_SOURCE_DIR}/plugins/flukt/skills/flukt/SKILL.md")
add_custom_command(TARGET _flukt POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${FLUKT_SKILL_FILE}" "${FLUKT_PYTHON_PACKAGE_DIR}/skill/SKILL.md"
    VERBATIM)
# The plugin header, which flukt.plugin_include_dir() finds.
add_custom_command(TARGET _flukt POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${PROJECT_SOURCE_DIR}/include/flukt/flukt_plugin.h"
        "${FLUKT_PYTHON_PACKAGE_DIR}/include/flukt/flukt_plugin.h"
    VERBATIM)
# The examples, which flukt.example() finds, next to the package in the build folder too.
add_custom_command(TARGET _flukt POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_directory
        "${PROJECT_SOURCE_DIR}/examples" "${FLUKT_PYTHON_PACKAGE_DIR}/examples"
    VERBATIM)

# Installed by pip (scikit-build-core): the package, with the examples inside it.
if(SKBUILD)
    install(TARGETS _flukt LIBRARY DESTINATION flukt RUNTIME DESTINATION flukt)
    foreach(file IN LISTS FLUKT_PYTHON_SOURCES)
        install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/flukt/${file}" DESTINATION flukt)
    endforeach()
    install(FILES "${PROJECT_SOURCE_DIR}/include/flukt/flukt_plugin.h"
        DESTINATION flukt/include/flukt)
    install(FILES "${FLUKT_SKILL_FILE}" DESTINATION flukt/skill)
    install(DIRECTORY "${PROJECT_SOURCE_DIR}/examples/" DESTINATION flukt/examples
        PATTERN "__pycache__" EXCLUDE
        PATTERN "*.pyc" EXCLUDE)
endif()

if(FLUKT_BUILD_TESTS)
    add_test(NAME python
        COMMAND "${Python_EXECUTABLE}" -m pytest -q "${PROJECT_SOURCE_DIR}/tests/python"
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}")
    set_tests_properties(python PROPERTIES
        ENVIRONMENT "PYTHONPATH=${PROJECT_BINARY_DIR}/python;FLUKT_SOURCE_DIR=${PROJECT_SOURCE_DIR}")
    # The command-line program, for the tests of the files it writes.
    if(TARGET flukt_cli)
        set_property(TEST python APPEND PROPERTY ENVIRONMENT
            "FLUKT_PROGRAM=$<TARGET_FILE:flukt_cli>")
    endif()
    # The FMUs' library, for the tests of FMUs.
    if(TARGET flukt_fmu)
        set_property(TEST python APPEND PROPERTY ENVIRONMENT
            "FLUKT_FMU_BINARY=$<TARGET_FILE:flukt_fmu>")
    endif()
    # The example plugin, for the tests of plugins.
    if(TARGET flukt_example_plugin)
        set_property(TEST python APPEND PROPERTY ENVIRONMENT
            "FLUKT_EXAMPLE_PLUGIN=$<TARGET_FILE:flukt_example_plugin>")
    endif()
endif()
