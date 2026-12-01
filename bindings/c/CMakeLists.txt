# The plain C interface (include/flukt/flukt.h), as a shared library for other languages.
add_library(flukt_c SHARED flukt_c.cpp "${PROJECT_SOURCE_DIR}/include/flukt/flukt.h")
target_link_libraries(flukt_c PRIVATE flukt)
target_include_directories(flukt_c PUBLIC "${PROJECT_SOURCE_DIR}/include")
target_compile_definitions(flukt_c PRIVATE FLUKT_C_BUILD)
set_target_properties(flukt_c PROPERTIES
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
    RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin"
    LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")
flukt_target_options(flukt_c)
