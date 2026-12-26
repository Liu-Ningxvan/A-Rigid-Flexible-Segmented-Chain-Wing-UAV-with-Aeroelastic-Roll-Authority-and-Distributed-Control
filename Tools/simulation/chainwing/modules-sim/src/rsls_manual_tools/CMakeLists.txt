# [Chainwing Xin2] 仿真构建｜检查 POSIX 平台后再链接手飞工作项，防止误接入 NuttX。
if(NOT PX4_PLATFORM STREQUAL "posix")
  message(FATAL_ERROR "The RSLS manual-flight companion is SITL-only")
endif()
px4_add_module(
  MODULE modules__rsls_manual_tools
  MAIN rsls_manual_tools
  SRCS RslsManualTools.cpp

)

target_link_libraries(modules__rsls_manual_tools PRIVATE px4_work_queue)
