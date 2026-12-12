# Third-party libraries. They are compiled without Flukt's own warning flags.

# nlohmann/json: header only.
add_library(flukt_json INTERFACE)
target_include_directories(flukt_json SYSTEM INTERFACE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/json/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/flukt/third_party>")

# doctest: header only.
add_library(flukt_doctest INTERFACE)
target_include_directories(flukt_doctest SYSTEM INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/doctest/include")

# Lua, compiled as C++ so that errors are C++ exceptions.
if(FLUKT_WITH_LUA)
    file(GLOB FLUKT_LUA_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/lua/src/*.c")
    set_source_files_properties(${FLUKT_LUA_SOURCES} PROPERTIES LANGUAGE CXX)
    add_library(flukt_lua STATIC ${FLUKT_LUA_SOURCES})
    target_include_directories(flukt_lua SYSTEM PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/lua/src>")
    if(MSVC)
        target_compile_options(flukt_lua PRIVATE /W0)
    else()
        target_compile_options(flukt_lua PRIVATE -w)
    endif()
    if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
        # Lets Lua use POSIX functions such as mkstemp instead of tmpnam.
        target_compile_definitions(flukt_lua PRIVATE LUA_USE_LINUX)
        # LUA_USE_LINUX loads C modules with dlopen, which glibc before 2.34 (as in the
        # manylinux images that Python wheels are built in) keeps in libdl.
        target_link_libraries(flukt_lua PUBLIC ${CMAKE_DL_LIBS})
    elseif(APPLE)
        target_compile_definitions(flukt_lua PRIVATE LUA_USE_MACOSX)
    endif()
    set_target_properties(flukt_lua PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

# ERFA, plain C.
if(FLUKT_WITH_ERFA)
    file(GLOB FLUKT_ERFA_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/erfa/src/*.c")
    add_library(flukt_erfa STATIC ${FLUKT_ERFA_SOURCES})
    target_include_directories(flukt_erfa SYSTEM PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/erfa/src>")
    # ERFA's own build generates these in config.h.
    target_compile_definitions(flukt_erfa PRIVATE
        PACKAGE_VERSION="2.0.1"
        PACKAGE_VERSION_MAJOR=2
        PACKAGE_VERSION_MINOR=0
        PACKAGE_VERSION_MICRO=1
        SOFA_VERSION="20231011")
    if(MSVC)
        target_compile_options(flukt_erfa PRIVATE /W0)
    else()
        target_compile_options(flukt_erfa PRIVATE -w)
        find_library(FLUKT_MATH_LIBRARY m)
        if(FLUKT_MATH_LIBRARY)
            target_link_libraries(flukt_erfa PRIVATE ${FLUKT_MATH_LIBRARY})
        endif()
    endif()
    set_target_properties(flukt_erfa PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()

# GeographicLib's geodesics, plain C. GEOD_DLL empty and hidden symbols keep its functions out
# of the shared libraries and modules Flukt builds, which may be loaded beside PROJ (which has
# the same functions).
add_library(flukt_geodesic STATIC "${CMAKE_CURRENT_SOURCE_DIR}/geographiclib/src/geodesic.c")
target_include_directories(flukt_geodesic SYSTEM PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/geographiclib/src>")
target_compile_definitions(flukt_geodesic PUBLIC GEOD_DLL=)
if(MSVC)
    target_compile_options(flukt_geodesic PRIVATE /W0)
else()
    target_compile_options(flukt_geodesic PRIVATE -w)
    find_library(FLUKT_MATH_LIBRARY m)
    if(FLUKT_MATH_LIBRARY)
        target_link_libraries(flukt_geodesic PRIVATE ${FLUKT_MATH_LIBRARY})
    endif()
endif()
set_target_properties(flukt_geodesic PROPERTIES POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden)
