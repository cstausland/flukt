# The compiled part of the MATLAB toolbox: one MEX file on Flukt's C++ library
# (docs/design/matlab_toolbox.md). Building it needs MATLAB's headers and libraries, not a
# licence; Matlab_ROOT_DIR chooses the release when several are installed.

find_package(Matlab REQUIRED COMPONENTS MX_LIBRARY ENGINE_LIBRARY DATAARRAY_LIBRARY)
message(STATUS "MATLAB for the toolbox: ${Matlab_ROOT_DIR} (${Matlab_VERSION_STRING})")

matlab_add_mex(NAME flukt_mex SRC flukt_mex.cpp LINK_TO flukt R2018a)
flukt_target_options(flukt_mex)
set(FLUKT_MATLAB_DIR "${PROJECT_BINARY_DIR}/matlab")
set_target_properties(flukt_mex PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "$<1:${FLUKT_MATLAB_DIR}>"
    RUNTIME_OUTPUT_DIRECTORY "$<1:${FLUKT_MATLAB_DIR}>")
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND NOT APPLE)
    # MATLAB loads its own C++ runtime, often older than the compilers of C++20: the MEX file
    # carries its own, and the export map that matlab_add_mex gives keeps it hidden.
    target_link_options(flukt_mex PRIVATE -static-libstdc++ -static-libgcc)
endif()
