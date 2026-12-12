# The MATLAB toolbox (docs/design/matlab_toolbox.md, docs/matlab.md). The build puts together,
# in <build>/matlab/toolbox, the toolbox for this platform:
#   +flukt/                    the classes and functions (copied from toolbox/+flukt)
#   +flukt/private/flukt_mex.* the MEX file on Flukt's C++ library
#   +flukt/private/bin/<arch>/ the flukt program and the FMU library, if they are built
#   examples/                  the examples
#   LICENSE, licenses/         Flukt's licence, and those of the libraries built into it
# addpath("<build>/matlab/toolbox") makes it usable. Building needs MATLAB's headers and
# libraries, not a licence; Matlab_ROOT_DIR chooses the release when several are installed.
# The release packs the folders of the three platforms into one .mltbx (package_toolbox.m).

find_package(Matlab REQUIRED COMPONENTS MX_LIBRARY ENGINE_LIBRARY DATAARRAY_LIBRARY)
message(STATUS "MATLAB for the toolbox: ${Matlab_ROOT_DIR} (${Matlab_VERSION_STRING})")

set(FLUKT_MATLAB_TOOLBOX "${PROJECT_BINARY_DIR}/matlab/toolbox")
if(WIN32)
    set(FLUKT_MATLAB_ARCH win64)
elseif(APPLE)
    set(FLUKT_MATLAB_ARCH maca64)
else()
    set(FLUKT_MATLAB_ARCH glnxa64)
endif()

# The MATLAB files, the examples and the licences (as the Python wheels carry them), copied at
# every build.
set(third_party "${PROJECT_SOURCE_DIR}/third_party")
add_custom_target(flukt_matlab_files ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/toolbox"
            "${FLUKT_MATLAB_TOOLBOX}"
    COMMAND ${CMAKE_COMMAND} -E copy_directory "${PROJECT_SOURCE_DIR}/examples"
            "${FLUKT_MATLAB_TOOLBOX}/examples"
    COMMAND ${CMAKE_COMMAND} -E copy "${PROJECT_SOURCE_DIR}/LICENSE" "${FLUKT_MATLAB_TOOLBOX}/"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${FLUKT_MATLAB_TOOLBOX}/licenses"
    COMMAND ${CMAKE_COMMAND} -E copy "${third_party}/json/LICENSE.MIT"
            "${FLUKT_MATLAB_TOOLBOX}/licenses/nlohmann_json.txt"
    COMMAND ${CMAKE_COMMAND} -E copy "${third_party}/lua/LICENSE"
            "${FLUKT_MATLAB_TOOLBOX}/licenses/lua.txt"
    COMMAND ${CMAKE_COMMAND} -E copy "${third_party}/erfa/LICENSE"
            "${FLUKT_MATLAB_TOOLBOX}/licenses/erfa.txt"
    COMMAND ${CMAKE_COMMAND} -E copy "${third_party}/geographiclib/LICENSE.txt"
            "${FLUKT_MATLAB_TOOLBOX}/licenses/geographiclib.txt"
    COMMENT "Copying the MATLAB files, the examples and the licences into the toolbox"
    VERBATIM)

matlab_add_mex(NAME flukt_mex SRC flukt_mex.cpp LINK_TO flukt R2018a)
flukt_target_options(flukt_mex)
add_dependencies(flukt_mex flukt_matlab_files)
# No search path to the MATLAB it was built with: MATLAB has loaded its libraries already, and
# the MEX file goes to other computers and other releases.
set_target_properties(flukt_mex PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "$<1:${FLUKT_MATLAB_TOOLBOX}/+flukt/private>"
    RUNTIME_OUTPUT_DIRECTORY "$<1:${FLUKT_MATLAB_TOOLBOX}/+flukt/private>"
    SKIP_BUILD_RPATH ON)
if(MSVC)
    # Unreachable code in MATLAB's headers (ReferenceHelpers.hpp): the optimizer reports it,
    # past the /external:W0 that MATLAB's include folders have.
    target_compile_options(flukt_mex PRIVATE /wd4702)
endif()
if(APPLE)
    # matlab_add_mex links MATLAB's engine library, which a MEX file does not use and which
    # MATLAB R2026b does not have where R2023b had it: leave out the libraries not used, as
    # --as-needed does on Linux.
    target_link_options(flukt_mex PRIVATE "LINKER:-dead_strip_dylibs")
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND NOT APPLE)
    # MATLAB loads its own C++ runtime, often older than the compilers of C++20: the MEX file
    # carries its own, and the export map that matlab_add_mex gives keeps it hidden.
    target_link_options(flukt_mex PRIVATE -static-libstdc++ -static-libgcc)
endif()

# The program and the FMU library, for flukt.run, flukt.program and flukt.exportFmu.
set(FLUKT_MATLAB_BIN "${FLUKT_MATLAB_TOOLBOX}/+flukt/private/bin/${FLUKT_MATLAB_ARCH}")
set(copies "")
foreach(target IN ITEMS flukt_cli flukt_fmu)
    if(TARGET ${target})
        list(APPEND copies COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:${target}>"
             "${FLUKT_MATLAB_BIN}/")
    endif()
endforeach()
if(copies)
    add_custom_target(flukt_matlab_bin ALL
        COMMAND ${CMAKE_COMMAND} -E make_directory "${FLUKT_MATLAB_BIN}"
        ${copies}
        COMMENT "Copying the program and the FMU library into the toolbox"
        VERBATIM)
    foreach(target IN ITEMS flukt_cli flukt_fmu)
        if(TARGET ${target})
            add_dependencies(flukt_matlab_bin ${target})
        endif()
    endforeach()
    add_dependencies(flukt_matlab_bin flukt_matlab_files)
endif()
