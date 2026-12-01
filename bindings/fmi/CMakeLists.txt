# The library inside Flukt's FMUs (docs/fmu.md): Flukt with the functions of FMI 2.0 and 3.0
# for co-simulation. `flukt fmu` packs it into each FMU; it is built next to the program, where
# the program looks for it.
add_library(flukt_fmu SHARED flukt_fmu.cpp fmi3_unsupported.inc)
target_link_libraries(flukt_fmu PRIVATE flukt)
target_include_directories(flukt_fmu SYSTEM PRIVATE "${PROJECT_SOURCE_DIR}/third_party/fmi/headers")
set_target_properties(flukt_fmu PROPERTIES
    PREFIX ""
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/apps"
    LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/apps")
flukt_target_options(flukt_fmu)
