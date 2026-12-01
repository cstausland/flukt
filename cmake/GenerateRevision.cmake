# Writes the Git revision into a header. Run at build time with
#   cmake -DSOURCE_DIR=<repository> -DOUTPUT=<header> -P GenerateRevision.cmake
# The header is only rewritten when the revision changes, so nothing is rebuilt needlessly.

set(revision "unknown")
find_package(Git QUIET)
if(GIT_FOUND)
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" -C "${SOURCE_DIR}" rev-parse --short=12 HEAD
        OUTPUT_VARIABLE head
        OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE head_result
        ERROR_QUIET)
    if(head_result EQUAL 0 AND NOT head STREQUAL "")
        set(revision "${head}")
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" -C "${SOURCE_DIR}" status --porcelain --untracked-files=no
            OUTPUT_VARIABLE changes
            RESULT_VARIABLE status_result
            ERROR_QUIET)
        if(status_result EQUAL 0 AND NOT changes STREQUAL "")
            set(revision "${revision}-modified")
        endif()
    endif()
endif()

set(content "// Generated at build time by cmake/GenerateRevision.cmake. Do not edit.\n#pragma once\n#define FLUKT_GIT_REVISION \"${revision}\"\n")
set(old "")
if(EXISTS "${OUTPUT}")
    file(READ "${OUTPUT}" old)
endif()
if(NOT old STREQUAL content)
    file(WRITE "${OUTPUT}" "${content}")
endif()
