# The documentation and the examples go into the program, so that every copy of it shows those
# of its own version (flukt docs, flukt guide, flukt examples), however it was installed. The
# reference is not among them: the program generates it.
set(FLUKT_EMBED_SCRIPT "${PROJECT_SOURCE_DIR}/cmake/EmbedFiles.cmake")
set(FLUKT_EXAMPLE_EXTENSIONS "jsonc,csv,lua,py,m,md,c,h,txt,gfc")
file(GLOB FLUKT_DOC_FILES CONFIGURE_DEPENDS "${PROJECT_SOURCE_DIR}/docs/*.md")
set(FLUKT_EXAMPLE_PATTERNS "")
string(REPLACE "," ";" FLUKT_EXAMPLE_EXTENSION_LIST "${FLUKT_EXAMPLE_EXTENSIONS}")
foreach(ext IN LISTS FLUKT_EXAMPLE_EXTENSION_LIST)
    list(APPEND FLUKT_EXAMPLE_PATTERNS "${PROJECT_SOURCE_DIR}/examples/*.${ext}")
endforeach()
file(GLOB_RECURSE FLUKT_EXAMPLE_FILES CONFIGURE_DEPENDS ${FLUKT_EXAMPLE_PATTERNS})
list(FILTER FLUKT_EXAMPLE_FILES EXCLUDE REGEX "/__pycache__/")

add_custom_command(
    OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/embedded_docs.cpp"
    COMMAND "${CMAKE_COMMAND}" "-DBASE=${PROJECT_SOURCE_DIR}/docs" -DRECURSE=OFF -DEXTENSIONS=md
            -DSKIP=reference.md -DNAME=embedded_docs
            "-DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/embedded_docs.cpp" -P "${FLUKT_EMBED_SCRIPT}"
    DEPENDS ${FLUKT_DOC_FILES} "${FLUKT_EMBED_SCRIPT}"
    COMMENT "Embedding the documentation in the program"
    VERBATIM)
add_custom_command(
    OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/embedded_examples.cpp"
    COMMAND "${CMAKE_COMMAND}" "-DBASE=${PROJECT_SOURCE_DIR}/examples" -DRECURSE=ON
            "-DEXTENSIONS=${FLUKT_EXAMPLE_EXTENSIONS}" -DNAME=embedded_examples
            "-DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/embedded_examples.cpp" -P "${FLUKT_EMBED_SCRIPT}"
    DEPENDS ${FLUKT_EXAMPLE_FILES} "${FLUKT_EMBED_SCRIPT}"
    COMMENT "Embedding the examples in the program"
    VERBATIM)

add_executable(flukt_cli flukt_cli.cpp embedded.hpp
               "${CMAKE_CURRENT_BINARY_DIR}/embedded_docs.cpp"
               "${CMAKE_CURRENT_BINARY_DIR}/embedded_examples.cpp")
set_target_properties(flukt_cli PROPERTIES OUTPUT_NAME flukt)
target_include_directories(flukt_cli PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(flukt_cli PRIVATE flukt)
flukt_program_options(flukt_cli)

# Installed by pip (scikit-build-core) as a program of the environment, with the FMUs' library
# next to it.
if(SKBUILD)
    install(TARGETS flukt_cli RUNTIME DESTINATION "${SKBUILD_SCRIPTS_DIR}")
    if(TARGET flukt_fmu)
        install(TARGETS flukt_fmu
            RUNTIME DESTINATION "${SKBUILD_SCRIPTS_DIR}"
            LIBRARY DESTINATION "${SKBUILD_SCRIPTS_DIR}")
    endif()
endif()
