# The compiled part of the MATLAB toolbox: one MEX file on Flukt's C++ library
# (docs/design/matlab_toolbox.md). Building it needs MATLAB's headers and libraries, not a
# licence; Matlab_ROOT_DIR chooses the release when several are installed.

find_package(Matlab REQUIRED COMPONENTS MX_LIBRARY ENGINE_LIBRARY DATAARRAY_LIBRARY)
message(STATUS "MATLAB for the toolbox: ${Matlab_ROOT_DIR} (${Matlab_VERSION_STRING})")

matlab_add_mex(NAME flukt_mex SRC flukt_mex.cpp LINK_TO flukt R2018a)
flukt_target_options(flukt_mex)
set(FLUKT_MATLAB_DIR "${PROJECT_BINARY_DIR}/matlab")
# No search path to the MATLAB it was built with: MATLAB has loaded its libraries already, and
# the MEX file goes to other computers and other releases.
set_target_properties(flukt_mex PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "$<1:${FLUKT_MATLAB_DIR}>"
    RUNTIME_OUTPUT_DIRECTORY "$<1:${FLUKT_MATLAB_DIR}>"
    SKIP_BUILD_RPATH ON)
if(APPLE)
    # matlab_add_mex links MATLAB's engine library, which a MEX file does not use and which
    # MATLAB R2026b does not have where R2023b had it: leave out the libraries not used, as
    # --as-needed does on Linux.
    target_link_options(flukt_mex PRIVATE "LINKER:-dead_strip_dylibs")
endif()
if(MSVC)
    # Unreachable code in MATLAB's headers (ReferenceHelpers.hpp): the optimizer reports it,
    # past the /external:W0 that MATLAB's include folders have.
    target_compile_options(flukt_mex PRIVATE /wd4702)
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND NOT APPLE)
    # MATLAB loads its own C++ runtime, often older than the compilers of C++20: the MEX file
    # carries its own, and the export map that matlab_add_mex gives keeps it hidden.
    target_link_options(flukt_mex PRIVATE -static-libstdc++ -static-libgcc)
endif()
