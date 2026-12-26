# Chainwing Xin2 · PX4 v1.16.0

五段链翼共用一套飞控源码。中心板 C0 和四块翼板 F1、F2、R1、R2 按 `RSLS_BOARD_ID` 分工，协同控制十个舵面和六个电机。默认 **MODE 2** 每 6 ms 分布式计算，**MODE 1** 每 15 ms 由 C0 集中计算。两种架构均保留 3 ms 本地反馈。五块板须使用相同架构。

**[查看全部 91 个文件的改动与理由](CHAINWING_MODIFICATIONS.md)** · [控制器导读](src/modules/rsls_dualrate_ctrl/README.md) · [仿真与安装](Tools/simulation/chainwing/README.md) · [工程手册](docs/chainwing/Chainwing_Final_Engineering_Manual.md) · [相对上游的补丁](docs/chainwing/px4_v1.16_chainwing.patch)

> **v2 实机加固验证版。** 五板必须使用相同固件。地面动力增加四翼就绪确认，`RSLS_THR_MAX=0` 保留已获准的舵闭环，零油门原地转向默认关闭。独立急停与硬锁优先。请先读[权限、超时和实板跟随边界](CHAINWING_MODIFICATIONS.md)。此版未获首飞或实板自动跟随放行。

## 快速开始

仓库根目录就是 PX4 源码树。普通克隆即可取得 [26 棵已初始化子模块和三棵构建依赖](docs/chainwing/VENDORED_SOURCES.md)。首次使用请按[环境说明](Tools/simulation/chainwing/README.md)安装工具链和 Python 依赖。在 Ubuntu 或 WSL2 的仓库根目录运行以下命令。

```bash
cw=Tools/simulation/chainwing
python3 "$cw/tools/verify_px4_sources.py"

# 7-Nano 交叉编译与软件检查
python3 "$cw/tools/configure_px4.py" --config cuav_7-nano_default -B "$cw/build-7-nano"
cmake --build "$cw/build-7-nano" --parallel 8
python3 "$cw/tools/check_xin2_firmware.py"
python3 "$cw/tools/test_chainwing_pwm.py"

# 默认 SITL、Gazebo、主机回归和双模式五板上锁冒烟
bash "$cw/tools/build_xin1.sh"
python3 "$cw/tools/smoke_xin2.py" --seconds 3
```

两个目标可独立构建。请使用上述配置入口，它保留 Xin2 版本信息，将 NuttX、IDE 和生成文件隔离到构建目录。`rsls_manual_tools` 仅由默认 SITL 载入。仿真和软件回环结果的适用范围见[验收说明](docs/chainwing/XIN2_GAZEBO_ACCEPTANCE_REPORT.md)。

## 从源码开始阅读

[上游基准 `6ea3539`](https://github.com/PX4/PX4-Autopilot/tree/6ea3539157ca358c70a515878b77077af7d4611d) 与 Xin2 `a693d580e607e2f00616149785d039e47711d51c` 的版本、依赖与批注校验值见[版本锁](Tools/simulation/chainwing/vendor/px4_sources.json)。在源码中搜索 `[Chainwing Xin2]` 可以定位改动。

| 入口 | 新增 | 修改 | 为什么改 |
|---|---:|---:|---|
| [双速率控制器](src/modules/rsls_dualrate_ctrl/README.md) | 50 | 0 | 为能相对转动的五段分别保留快速反馈，由全翼共同处理姿态、形变、推力、时序及保护 |
| [EKF2](src/modules/ekf2/) | 1 | 13 | 区分静止与加速，降低高度、伪位置观测经交叉耦合污染翼板姿态的风险 |
| [Gazebo 桥](src/modules/simulation/gz_bridge/) | 0 | 2 | 五套 IMU 接入一个 18 自由度对象，直接发送分段执行器命令并可注入传感器故障 |
| [CUAV 7-Nano](boards/cuav/7-nano/) | 1 | 4 | 保留 TIM5/TIM4 映射，配置双 FDCAN 高优先级回调、HIL 本地映射，清除无效网口调用 |
| [工作队列](platforms/common/include/px4_platform_common/px4_work_queue/WorkQueueManager.hpp) 与 [空速选择器](src/modules/airspeed_selector/) | 1 | 2 | 隔离控制栈，避免翼板无物理空速源时数组越界 |
| [SITL 板型](boards/px4/sitl/default.px4board)、[ROMFS](ROMFS/px4fmu_common/)、[构建入口](CMakeLists.txt) | 2 | 6 | 引入机架 40099，选择唯一的控制器输出路径，隔离 GCS 端口并适配 Python 查找 |
| [消息](msg/)、[记录器](src/modules/logger/logged_topics.cpp)、[MAVLink](src/modules/mavlink/mavlink_receiver.cpp) | 5 | 4 | 记录控制、收发、积分、校零及兼容诊断，避免 HITL 合成电池与外部电源数据冲突 |
| **合计** | **60** | **31** | 只统计相对官方基线的固件差异 |

下方保留 PX4 官方 README 原文。其子模块更新与下载步骤适用于官方检出。

---

<!-- BEGIN UNMODIFIED PX4 README -->
# PX4 Drone Autopilot

[![Releases](https://img.shields.io/github/release/PX4/PX4-Autopilot.svg)](https://github.com/PX4/PX4-Autopilot/releases) [![DOI](https://zenodo.org/badge/22634/PX4/PX4-Autopilot.svg)](https://zenodo.org/badge/latestdoi/22634/PX4/PX4-Autopilot)

[![Build Targets](https://github.com/PX4/PX4-Autopilot/actions/workflows/build_all_targets.yml/badge.svg?branch=main)](https://github.com/PX4/PX4-Autopilot/actions/workflows/build_all_targets.yml) [![SITL Tests](https://github.com/PX4/PX4-Autopilot/workflows/SITL%20Tests/badge.svg?branch=master)](https://github.com/PX4/PX4-Autopilot/actions?query=workflow%3A%22SITL+Tests%22)

[![Discord Shield](https://discordapp.com/api/guilds/1022170275984457759/widget.png?style=shield)](https://discord.gg/dronecode)

This repository holds the [PX4](http://px4.io) flight control solution for drones, with the main applications located in the [src/modules](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules) directory. It also contains the PX4 Drone Middleware Platform, which provides drivers and middleware to run drones.

PX4 is highly portable, OS-independent and supports Linux, NuttX and MacOS out of the box.

* Official Website: http://px4.io (License: BSD 3-clause, [LICENSE](https://github.com/PX4/PX4-Autopilot/blob/main/LICENSE))
* [Supported airframes](https://docs.px4.io/main/en/airframes/airframe_reference.html) ([portfolio](https://px4.io/ecosystem/commercial-systems/)):
  * [Multicopters](https://docs.px4.io/main/en/frames_multicopter/)
  * [Fixed wing](https://docs.px4.io/main/en/frames_plane/)
  * [VTOL](https://docs.px4.io/main/en/frames_vtol/)
  * [Autogyro](https://docs.px4.io/main/en/frames_autogyro/)
  * [Rover](https://docs.px4.io/main/en/frames_rover/)
  * many more experimental types (Blimps, Boats, Submarines, High Altitude Balloons, Spacecraft, etc)
* Releases: [Downloads](https://github.com/PX4/PX4-Autopilot/releases)

## Releases

Release notes and supporting information for PX4 releases can be found on the [Developer Guide](https://docs.px4.io/main/en/releases/).

## Building a PX4 based drone, rover, boat or robot

The [PX4 User Guide](https://docs.px4.io/main/en/) explains how to assemble [supported vehicles](https://docs.px4.io/main/en/airframes/airframe_reference.html) and fly drones with PX4. See the [forum and chat](https://docs.px4.io/main/en/#getting-help) if you need help!


## Changing Code and Contributing

This [Developer Guide](https://docs.px4.io/main/en/development/development.html) is for software developers who want to modify the flight stack and middleware (e.g. to add new flight modes), hardware integrators who want to support new flight controller boards and peripherals, and anyone who wants to get PX4 working on a new (unsupported) airframe/vehicle.

Developers should read the [Guide for Contributions](https://docs.px4.io/main/en/contribute/).
See the [forum and chat](https://docs.px4.io/main/en/#getting-help) if you need help!


## Weekly Dev Call

The PX4 Dev Team syncs up on a [weekly dev call](https://docs.px4.io/main/en/contribute/).

> **Note** The dev call is open to all interested developers (not just the core dev team). This is a great opportunity to meet the team and contribute to the ongoing development of the platform. It includes a QA session for newcomers. All regular calls are listed in the [Dronecode calendar](https://www.dronecode.org/calendar/).


## Maintenance Team

See the latest list of maintainers on [MAINTAINERS](MAINTAINERS.md) file at the root of the project.

For the latest stats on contributors please see the latest stats for the Dronecode ecosystem in our project dashboard under [LFX Insights](https://insights.lfx.linuxfoundation.org/foundation/dronecode). For information on how to update your profile and affiliations please see the following support link on how to [Complete Your LFX Profile](https://docs.linuxfoundation.org/lfx/my-profile/complete-your-lfx-profile). Dronecode publishes a yearly snapshot of contributions and achievements on its [website under the Reports section](https://dronecode.org).

## Supported Hardware

For the most up to date information, please visit [PX4 User Guide > Autopilot Hardware](https://docs.px4.io/main/en/flight_controller/).

## Project Governance

The PX4 Autopilot project including all of its trademarks is hosted under [Dronecode](https://www.dronecode.org/), part of the Linux Foundation.

<a href="https://www.dronecode.org/" style="padding:20px" ><img src="https://dronecode.org/wp-content/uploads/sites/24/2020/08/dronecode_logo_default-1.png" alt="Dronecode Logo" width="110px"/></a>
<div style="padding:10px">&nbsp;</div>
