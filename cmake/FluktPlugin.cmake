# flukt_add_plugin(<name> <sources>...): builds a plugin (plugins.md), a module library that
# Flukt loads with --plugin or flukt.load_plugin. It needs only flukt_plugin.h (flukt::plugin),
# not the library; its file is named <name> without "lib" in front, and only its entry points
# are exported.
function(flukt_add_plugin name)
    add_library(${name} MODULE ${ARGN})
    target_link_libraries(${name} PRIVATE flukt::plugin)
    set_target_properties(${name} PROPERTIES
        PREFIX ""
        C_VISIBILITY_PRESET hidden
        CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON)
endfunction()
