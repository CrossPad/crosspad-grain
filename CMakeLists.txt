# GRAIN -- ESP-IDF component.
#
# The one app of the grain firmware kit (crosspad-app.json "kits"): built into
# that image only. In any other kit it is a component with no sources -- every
# kB of an image is a kB of PSRAM. The requirements stay the same either way:
# ESP-IDF reads them in an early pass that does not know the kit.
#
# The PC simulator does not read this file: it globs src/*.cpp. The engine
# (GrainModel, GrainSample, GrainEngine) has no platform code; tests/ builds
# it on the host.

set(_grain_srcs "")
set(_grain_kit "full")
if(DEFINED CROSSPAD_FW_KIT)
    set(_grain_kit "${CROSSPAD_FW_KIT}")
endif()
file(READ "${CMAKE_CURRENT_LIST_DIR}/crosspad-app.json" _grain_app_json)
string(JSON _grain_kit_count LENGTH "${_grain_app_json}" kits)
math(EXPR _grain_last "${_grain_kit_count} - 1")
foreach(_i RANGE ${_grain_last})
    string(JSON _k GET "${_grain_app_json}" kits ${_i})
    if(_k STREQUAL _grain_kit)
        file(GLOB _grain_srcs "${CMAKE_CURRENT_LIST_DIR}/src/*.cpp")
    endif()
endforeach()

idf_component_register(
    SRCS ${_grain_srcs}
    REQUIRES
        crosspad-core
        crosspad-gui
        lvgl
)

if(_grain_srcs)
    # WHOLE_ARCHIVE keeps the REGISTER_APP-generated _register_Grain_app()
    # alive through linking -- main calls it via AppRegistry_InitAll().
    # The engine is the render's: -O2 like the rest of the audio path (the
    # firmware is -Os for the PSRAM it costs, main/CMakeLists.txt).
    set_source_files_properties(src/GrainEngine.cpp PROPERTIES COMPILE_OPTIONS -O2)
    set_property(TARGET ${COMPONENT_LIB} PROPERTY WHOLE_ARCHIVE ON)
endif()
