find_package(Python3 REQUIRED COMPONENTS Interpreter)
get_filename_component(workspace "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(mavroot "${workspace}/../../../src/modules/mavlink/mavlink")
set(mavgen "${mavroot}/pymavlink/tools/mavgen.py")
set(generated "${CMAKE_CURRENT_BINARY_DIR}/mavlink")
if(EXISTS "${mavgen}")
    set(dialect "${mavroot}/message_definitions/v1.0")
    set(generator "${Python3_EXECUTABLE}" "${mavgen}" --lang=C --wire-protocol=2.0)
    set(generator_dep "${mavgen}")
else()
    # For a separately copied plant directory, use the installed
    # pymavlink package for both its generator and its MAVLink 2 XML dialect.
    execute_process(
        COMMAND "${Python3_EXECUTABLE}" -c
            "from pathlib import Path; import pymavlink; print(Path(pymavlink.__file__).parent/'dialects/v20')"
        OUTPUT_VARIABLE dialect OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE pymavlink_result
    )
    if(NOT pymavlink_result EQUAL 0 OR NOT EXISTS "${dialect}/common.xml")
        message(FATAL_ERROR "Install requirements.txt for HITL, or configure with -DCHAINWING_HITL=OFF for plant-only tests.")
    endif()
    set(generator_dep "${CMAKE_CURRENT_SOURCE_DIR}/generate_mavlink.py")
    set(generator "${Python3_EXECUTABLE}" "${generator_dep}")
endif()
add_custom_command(
    OUTPUT "${generated}/common/mavlink.h"
    COMMAND ${generator} --output "${generated}" "${dialect}/common.xml"
    DEPENDS "${generator_dep}" "${dialect}/common.xml" "${dialect}/standard.xml" "${dialect}/minimal.xml"
    VERBATIM
)

add_executable(hitl_realtime_runner main.cpp "${generated}/common/mavlink.h")
target_include_directories(hitl_realtime_runner SYSTEM PRIVATE "${generated}")
target_compile_definitions(hitl_realtime_runner PRIVATE
    XIN0_PROPULSION_CONFIG="${CMAKE_CURRENT_LIST_DIR}/../generated/propulsion_6s.json")
target_compile_options(hitl_realtime_runner PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(hitl_realtime_runner PRIVATE xin0_model)

add_test(NAME hitl_dry_run COMMAND hitl_realtime_runner --dry-run --seconds .6)
add_test(NAME hitl_input_limits
    COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/test_limits.py"
            "$<TARGET_FILE:hitl_realtime_runner>")
add_test(NAME hitl_five_loopback
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test_loopback.py"
            "$<TARGET_FILE:hitl_realtime_runner>")
