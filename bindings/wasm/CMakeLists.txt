# The JavaScript module, for the browser and Node.js:
# - flukt.js and flukt.wasm: an ES module (import createFlukt from "./flukt.js"), with its
#   TypeScript definitions in flukt.d.ts;
# - flukt-single.js: a classic script with the WebAssembly embedded, which defines the global
#   function createFlukt; for pages that are opened from the disk, where browsers do not let a
#   script load a separate .wasm file.
set(FLUKT_WASM_OPTIONS
    -lembind -fwasm-exceptions -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=1MB
    -sMODULARIZE=1 -sEXPORT_NAME=createFlukt -sENVIRONMENT=web,worker,node)

add_executable(flukt_wasm flukt_wasm.cpp)
target_link_libraries(flukt_wasm PRIVATE flukt)
# --emit-tsd writes flukt.d.ts next to flukt.js; it runs the module under Node.js while linking.
target_link_options(flukt_wasm PRIVATE ${FLUKT_WASM_OPTIONS} -sEXPORT_ES6=1 --emit-tsd flukt.d.ts)
set_target_properties(flukt_wasm PROPERTIES OUTPUT_NAME flukt RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/web")
flukt_target_options(flukt_wasm)

add_executable(flukt_wasm_single flukt_wasm.cpp)
target_link_libraries(flukt_wasm_single PRIVATE flukt)
# No eval or new Function, which pages with a strict content security policy forbid.
target_link_options(flukt_wasm_single PRIVATE ${FLUKT_WASM_OPTIONS} -sSINGLE_FILE=1 -sDYNAMIC_EXECUTION=0)
set_target_properties(flukt_wasm_single PROPERTIES OUTPUT_NAME flukt-single RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/web")
flukt_target_options(flukt_wasm_single)

if(FLUKT_BUILD_TESTS)
    # Node.js runs the tests of the JavaScript interface; Emscripten's toolchain names it as the
    # emulator for its programs.
    list(GET CMAKE_CROSSCOMPILING_EMULATOR 0 FLUKT_NODE)
    add_test(NAME javascript
        COMMAND "${FLUKT_NODE}" "${PROJECT_SOURCE_DIR}/tests/wasm/test_flukt.mjs"
            "${PROJECT_BINARY_DIR}/web" "${PROJECT_SOURCE_DIR}")
endif()

# The browser demonstration: one page with the simulator and the examples inside, which opens
# from the disk (flukt-demo.html), and its content alone (flukt-demo-content.html).
set(FLUKT_DEMO_FILES
    flat_earth_rocket.jsonc six_dof_rocket.jsonc controlled_rocket.jsonc lua_recovery.jsonc
    lua/recovery.lua five_phase_rocket.jsonc launch_to_orbit.jsonc satellite_orbit.jsonc
    lunar_orbit.jsonc f16.jsonc f16_circle.jsonc data/small_motor.csv data/small_rocket_cd.csv
    data/gem_t1_8x8.gfc vehicles/example_rocket/vehicle.jsonc vehicles/example_rocket/data/motor.csv
    vehicles/example_rocket/data/drag_coefficient.csv vehicles/example_satellite/vehicle.jsonc
    vehicles/example_launcher/vehicle.jsonc
    vehicles/example_launcher/data/drag_coefficient.csv vehicles/f16/vehicle.jsonc
    vehicles/f16/data/f16_aero.jsonc vehicles/f16/data/f16_prop.jsonc
    vehicles/f16/data/f16_inertia.jsonc vehicles/f16/data/f16_control.jsonc
    vehicles/f16/data/f16_gnc.jsonc)
set(FLUKT_DEMO_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/demo/demo.html" "${PROJECT_SOURCE_DIR}/cmake/MakeDemo.cmake")
# The page's icon: Flukt's app icon drawn for small sizes (brand/README.md).
set(FLUKT_DEMO_ICON "${PROJECT_SOURCE_DIR}/brand/app-icon/dark/flukt-icon-dark-small.svg")
if(EXISTS "${FLUKT_DEMO_ICON}")
    list(APPEND FLUKT_DEMO_DEPENDS "${FLUKT_DEMO_ICON}")
endif()
foreach(name IN LISTS FLUKT_DEMO_FILES)
    list(APPEND FLUKT_DEMO_DEPENDS "${PROJECT_SOURCE_DIR}/examples/${name}")
endforeach()
string(REPLACE ";" "|" FLUKT_DEMO_FILES_ARG "${FLUKT_DEMO_FILES}")
add_custom_command(
    OUTPUT "${PROJECT_BINARY_DIR}/web/flukt-demo.html" "${PROJECT_BINARY_DIR}/web/flukt-demo-content.html"
    COMMAND "${CMAKE_COMMAND}"
        "-DTEMPLATE=${CMAKE_CURRENT_SOURCE_DIR}/demo/demo.html"
        "-DMODULE=$<TARGET_FILE:flukt_wasm_single>"
        "-DEXAMPLES=${PROJECT_SOURCE_DIR}/examples"
        "-DFILES=${FLUKT_DEMO_FILES_ARG}"
        "-DICON=${FLUKT_DEMO_ICON}"
        "-DPAGE=${PROJECT_BINARY_DIR}/web/flukt-demo.html"
        "-DFRAGMENT=${PROJECT_BINARY_DIR}/web/flukt-demo-content.html"
        -P "${PROJECT_SOURCE_DIR}/cmake/MakeDemo.cmake"
    DEPENDS flukt_wasm_single ${FLUKT_DEMO_DEPENDS}
    COMMENT "Assembling the browser demonstration"
    VERBATIM)
add_custom_target(flukt_demo ALL
    DEPENDS "${PROJECT_BINARY_DIR}/web/flukt-demo.html")
