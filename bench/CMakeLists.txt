add_executable(flukt_benchmark rocket_benchmark.cpp)
target_link_libraries(flukt_benchmark PRIVATE flukt)
target_include_directories(flukt_benchmark PRIVATE "${PROJECT_SOURCE_DIR}/tests/validation")
flukt_program_options(flukt_benchmark)
