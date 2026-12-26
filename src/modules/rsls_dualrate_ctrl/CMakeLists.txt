# [Chainwing Xin2] 构建接口｜按平台选择板间传输实现，供 PX4 模块与主机测试共用同一控制核心。
set(rsls_core_sources
    core/rsls_core.cpp core/ref_generator.cpp core/FlightLogic.cpp
    core/TakeoffIntegralGate.cpp core/watchdog_v3b.cpp core/Xin1Control.cpp
)

if(COMMAND px4_add_module)
    if(PX4_PLATFORM STREQUAL "nuttx")
        set(rsls_transport can/SocketCanTransport.cpp)
    else()
        set(rsls_transport can/UdpMulticastCanTransport.cpp core/Xin1SitlBus.cpp)
    endif()
    if(NOT CONFIG_MODULES_CONTROL_ALLOCATOR)
        set(rsls_metadata MODULE_CONFIG module.yaml)
    endif()
    px4_add_module(
        MODULE modules__rsls_dualrate_ctrl
        MAIN rsls_dualrate_ctrl
        ${rsls_metadata}
        SRCS RslsDualRateCtrl.cpp RslsZeroCal.cpp ZeroCalStorage.cpp can/Reassembly.cpp can/FullSpanCan.cpp
             ${rsls_transport} ${rsls_core_sources}
        COMPILE_FLAGS -ffp-contract=off -Wno-float-equal -Wno-double-promotion
        DEPENDS px4_work_queue
    )
    set_property(TARGET modules__rsls_dualrate_ctrl PROPERTY CXX_STANDARD 17)
    # [Chainwing Xin2] 在目标板构建中保留静态栈证据，不改变优化选项。
    if(PX4_PLATFORM STREQUAL "nuttx" AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        target_compile_options(modules__rsls_dualrate_ctrl PRIVATE -fstack-usage)
    endif()
    if(PX4_PLATFORM STREQUAL "posix")
        # Shared POSIX sample bus for both Xin2 architectures. Preserve the build interface.
        target_compile_definitions(modules__rsls_dualrate_ctrl PRIVATE RSLS_XIN1_SITL=1)
    endif()
    target_compile_options(modules__rsls_dualrate_ctrl PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:-fno-rtti;-fno-exceptions>")
    return()
endif()

cmake_minimum_required(VERSION 3.16)
project(rsls_dualrate_ctrl LANGUAGES CXX)
include(CTest)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)
add_library(rsls_core STATIC ${rsls_core_sources})
target_compile_features(rsls_core PUBLIC cxx_std_17)
target_include_directories(rsls_core PUBLIC core)
target_compile_options(rsls_core PRIVATE -ffp-contract=off)
if(BUILD_TESTING)
    add_executable(test_architecture test/test_architecture.cpp)
    target_include_directories(test_architecture PRIVATE .)
    target_link_libraries(test_architecture PRIVATE rsls_core)
    add_test(NAME architecture_mode12 COMMAND test_architecture)
    # [Chainwing Xin2] 将软件边界逐项列入独立 CTest，避免聚合掩盖漏测。
    add_executable(test_hardening test/test_hardening.cpp)
    target_include_directories(test_hardening PRIVATE .)
    target_link_libraries(test_hardening PRIVATE rsls_core)
    foreach(case age recovery bounds failover airspeed power authority heartbeat instances)
        add_test(NAME hardening_${case} COMMAND test_hardening ${case})
    endforeach()
    # [Chainwing Xin2] 将原生跟随、地面反馈、包线与桨效保护单独列为回归项。
    add_executable(test_v3 test/test_v3.cpp)
    target_include_directories(test_v3 PRIVATE .)
    target_link_libraries(test_v3 PRIVATE rsls_core)
    foreach(case follower taxi envelope thrust)
        add_test(NAME v3_${case} COMMAND test_v3 ${case})
    endforeach()
    add_executable(test_hold test/test_hold.cpp)
    target_link_libraries(test_hold PRIVATE rsls_core)
    add_test(NAME landing_hold COMMAND test_hold)
    add_executable(test_flight_logic test/test_flight_logic.cpp)
    target_link_libraries(test_flight_logic PRIVATE rsls_core)
    add_test(NAME flight_logic COMMAND test_flight_logic)
    add_executable(test_canfd test/test_canfd.cpp can/UdpMulticastCanTransport.cpp)
    target_include_directories(test_canfd PRIVATE .)
    target_link_libraries(test_canfd PRIVATE rsls_core)
    add_test(NAME canfd_codec COMMAND test_canfd codec)
    add_test(NAME canfd_clocks COMMAND test_canfd timing)
    add_test(NAME canfd_udp COMMAND test_canfd udp)
    add_executable(test_full_span test/test_full_span.cpp can/FullSpanCan.cpp)
    target_include_directories(test_full_span PRIVATE .)
    target_link_libraries(test_full_span PRIVATE rsls_core)
    add_test(NAME full_span_can COMMAND test_full_span)
    add_executable(test_zero_cal test/test_zero_cal.cpp)
    target_link_libraries(test_zero_cal PRIVATE rsls_core)
    add_test(NAME zero_cal COMMAND test_zero_cal)
    add_executable(test_zero_cal_wire test/test_zero_cal_wire.cpp)
    target_link_libraries(test_zero_cal_wire PRIVATE rsls_core)
    add_test(NAME zero_cal_wire COMMAND test_zero_cal_wire)
endif()
