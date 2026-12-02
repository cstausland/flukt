# Installs Flukt from a build folder, builds tests/cmake/consumer against it and runs it.
#   cmake -DBUILD_DIR=<Flukt's build folder> -DWORK_DIR=<an empty folder> [-DCONFIG=Release]
#         -P tests/cmake/check_package.cmake
cmake_minimum_required(VERSION 3.25)
get_filename_component(SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
if(NOT CONFIG)
    set(CONFIG Release)
endif()
file(REMOVE_RECURSE "${WORK_DIR}")
set(PREFIX "${WORK_DIR}/prefix")

function(run)
    execute_process(COMMAND ${ARGN} RESULT_VARIABLE result)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "failed (${result}): ${ARGN}")
    endif()
endfunction()

# The version that was built, which the consumer asks for: before 1.0, another minor version
# is another interface (SameMinorVersion).
file(STRINGS "${BUILD_DIR}/CMakeCache.txt" version REGEX "^CMAKE_PROJECT_VERSION:")
string(REGEX MATCH "[0-9]+[.][0-9]+" version "${version}")
if(NOT version)
    message(FATAL_ERROR "the version of the build in ${BUILD_DIR} was not found")
endif()

run("${CMAKE_COMMAND}" --install "${BUILD_DIR}" --prefix "${PREFIX}" --config "${CONFIG}")
run("${CMAKE_COMMAND}" -S "${SOURCE_DIR}/tests/cmake/consumer" -B "${WORK_DIR}/build"
    "-DCMAKE_PREFIX_PATH=${PREFIX}" "-DCMAKE_BUILD_TYPE=${CONFIG}" "-DFLUKT_VERSION=${version}"
    "-DEXAMPLE_PLUGIN_SOURCE=${SOURCE_DIR}/examples/plugins/airbrake/airbrake_plugin.c")
run("${CMAKE_COMMAND}" --build "${WORK_DIR}/build" --config "${CONFIG}")
file(GLOB_RECURSE consumer "${WORK_DIR}/build/consumer" "${WORK_DIR}/build/consumer.exe")
file(GLOB_RECURSE plugin "${WORK_DIR}/build/airbrake_plugin.*")
list(FILTER plugin INCLUDE REGEX "\\.(so|dll|dylib)$")
if(NOT consumer OR NOT plugin)
    message(FATAL_ERROR "the consumer or the plugin was not built")
endif()
list(GET consumer 0 consumer)
list(GET plugin 0 plugin)
run("${consumer}" "${plugin}" "${SOURCE_DIR}/examples/plugins/airbrake/airbrake_rocket.jsonc")
message(STATUS "the installed package works")
