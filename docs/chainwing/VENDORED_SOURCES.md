# 源码来源、版本锁与单仓库边界

仓库以 PX4 为根目录。普通 `git clone` 取得全部 38,273 个跟踪条目，包含源码、依赖、配套工程与文档。主树计去独立批注后的 v2 固件，其他树计原始来源树，符号链接按目标字符串计，不含本次新增批注、生成文件和 Git 元数据。

| 计数范围 | 来源树 | 源文件及链接 | 原始字节 |
|---|---:|---:|---:|
| v2 去批注 PX4 主树，排除子模块指针 | 1 | 12,487 | 366,472,901 |
| 已初始化的 25 个一级子模块及 1 个嵌套子模块 | 26 | 25,579 | 580,397,889 |
| 原构建阶段另取的 Micro-CDR、PX4-OpticalFlow 和 KLT | 3 | 87 | 318,516 |
| **可复核 Git 树的源码合计** | **30** | **38,153** | **947,189,306** |

v2 的源码提交仅标识固件和配套逻辑，随后的文档和清单提交单独计。含批注的主树有 12,487 项、366,502,939 B。通过应用相对上游的补丁复算 `annotated_tree`。去批注 `tree` 仍含全部 v2 代码，不能直接与首版 `f083c4d` 比较。补丁 SHA-256 为 `6066bd1c2f43055760bfa247bbc72d79333bd3532217d2ed5685d87a6c760856`。

固件基于上游 `6ea3539157ca358c70a515878b77077af7d4611d`。主树固定到 `a693d580e607e2f00616149785d039e47711d51c`。下表区分主源码、各子仓库和构建依赖，同一文件只计一次。上游的 `.gitmodules` 作为来源记录保留在各自目录。仓库索引不含 160000 条目，内层不含 Git 目录或子模块指针文件。

## 内嵌目录

下表的路径相对仓库根目录。各行独立计算，子树不在父树重复计数。精确的原始 Git 树对象、各级提交及补丁摘要记录在 [px4_sources.json](../../Tools/simulation/chainwing/vendor/px4_sources.json)。上游仓库地址可在各自的 `.gitmodules` 中查到，主清单见 [PX4 子模块来源](../../.gitmodules)。

| 源码位置 | 固定提交 | 文件数 | 字节数 | 用途 |
|---|---|---:|---:|---|
| [`./`](../../) | `a693d580e607e2f00616149785d039e47711d51c` | 12,487 | 366,472,901 | 主树与 Xin2 的 91 处文件差异 |
| [`Tools/simulation/flightgear/flightgear_bridge/`](../../Tools/simulation/flightgear/flightgear_bridge/) | `f47ce7b5fbbb3aa43d33d2be1f6cd3746b13d5bf` | 27 | 1,501,971 | FlightGear 仿真桥，保留上游代码 |
| [`Tools/simulation/gazebo-classic/sitl_gazebo-classic/`](../../Tools/simulation/gazebo-classic/sitl_gazebo-classic/) | `70683dc759cbd3ebccfa78429b564f8b1fb5d149` | 512 | 195,059,419 | Gazebo Classic 模型和旧版桥接 |
| [`Tools/simulation/gz/`](../../Tools/simulation/gz/) | `e05f4312d3f28aa621157610584a4870406cb6d3` | 178 | 55,714,520 | Gazebo Harmonic 上游模型与世界 |
| [`Tools/simulation/jmavsim/jMAVSim/`](../../Tools/simulation/jmavsim/jMAVSim/) | `66b764ada522893c05224950aa6268c809f8e48a` | 108 | 70,630,250 | jMAVSim 仿真器 |
| [`Tools/simulation/jsbsim/jsbsim_bridge/`](../../Tools/simulation/jsbsim/jsbsim_bridge/) | `68de2cc63ded9a0d6641d45e9eb3ed2b43454cba` | 69 | 904,768 | JSBSim 桥接 |
| [`boards/modalai/voxl2/libfc-sensor-api/`](../../boards/modalai/voxl2/libfc-sensor-api/) | `85151aaf6ba8b24ce82b387e088452c63f7e2096` | 6 | 2,341 | VOXL2 板型的传感器接口 |
| [`platforms/nuttx/NuttX/apps/`](../../platforms/nuttx/NuttX/apps/) | `e37940d8535f603a16b8f6f21c21edaf584218aa` | 3,063 | 18,169,886 | NuttX 应用程序和系统命令 |
| [`platforms/nuttx/NuttX/nuttx/`](../../platforms/nuttx/NuttX/nuttx/) | `886acbbdb4f061e5c0ce1a76afbcfa7cb7df9849` | 16,784 | 184,945,958 | NuttX 实时内核、STM32H7 与板级驱动 |
| [`src/drivers/actuators/vertiq_io/iq-module-communication-cpp/`](../../src/drivers/actuators/vertiq_io/iq-module-communication-cpp/) | `c488af4e8807de80739aa48efd2ea51614dd8195` | 56 | 192,440 | Vertiq 执行器通信 |
| [`src/drivers/cyphal/legacy_data_types/`](../../src/drivers/cyphal/legacy_data_types/) | `36a01e428b110ff84c8babe5b65667b5e3037d5e` | 306 | 289,603 | Cyphal 兼容数据类型 |
| [`src/drivers/cyphal/libcanard/`](../../src/drivers/cyphal/libcanard/) | `5c69d451ab0787a81dcb615692d707f2a286f5e5` | 30 | 748,822 | Cyphal CAN 传输库 |
| [`src/drivers/cyphal/public_regulated_data_types/`](../../src/drivers/cyphal/public_regulated_data_types/) | `d0bd6516dac8ff61287fe49a9f2c75e7d4dc1b8e` | 239 | 230,087 | Cyphal 公共数据类型 |
| [`src/drivers/gps/devices/`](../../src/drivers/gps/devices/) | `4cea5de87ce7e2a52e5289bd3639fd8eb770eafa` | 30 | 374,966 | GNSS 设备驱动 |
| [`src/drivers/uavcan/libdronecan/dsdl/`](../../src/drivers/uavcan/libdronecan/dsdl/) | `993be80a62ec957c01fb41115b83663959a49f46` | 155 | 111,453 | DroneCAN 接口定义 |
| [`src/drivers/uavcan/libdronecan/libuavcan/dsdl_compiler/pydronecan/`](../../src/drivers/uavcan/libdronecan/libuavcan/dsdl_compiler/pydronecan/) | `19fdf2e5b383243ccdb1094edae0603cf11469e8` | 48 | 275,125 | DroneCAN 数据类型生成器 |
| [`src/lib/cdrstream/cyclonedds/`](../../src/lib/cdrstream/cyclonedds/) | `314887ca403c2fb0a0316add22672102936ed36c` | 1,399 | 20,258,091 | Cyclone DDS 序列化相关源 |
| [`src/lib/cdrstream/rosidl/`](../../src/lib/cdrstream/rosidl/) | `7790c70717e09c003711f6f65015666c223fc283` | 330 | 1,344,312 | ROS 接口定义工具 |
| [`src/lib/crypto/libtomcrypt/`](../../src/lib/crypto/libtomcrypt/) | `673f5ce29015a9bba3c96792920a10601b5b0718` | 669 | 9,151,040 | LibTomCrypt |
| [`src/lib/crypto/libtommath/`](../../src/lib/crypto/libtommath/) | `fd73d7630b9d3ed5a79d613ff680a549e9780de7` | 217 | 803,190 | LibTomMath |
| [`src/lib/crypto/monocypher/`](../../src/lib/crypto/monocypher/) | `baca5d31259c598540e4d1284bc8d8f793abf83a` | 196 | 1,222,488 | Monocypher |
| [`src/lib/events/libevents/`](../../src/lib/events/libevents/) | `9ef591c447fe0386d698bf6fb9a6d27e43988ee4` | 45 | 1,170,282 | PX4 事件定义及工具 |
| [`src/lib/heatshrink/heatshrink/`](../../src/lib/heatshrink/heatshrink/) | `052e6de72f67f1777198bce98f3de62f7f3c16a0` | 20 | 182,585 | 嵌入式压缩库 |
| [`src/modules/mavlink/mavlink/`](../../src/modules/mavlink/mavlink/) | `5bfd76d80281f6027134e854aafe6cb3dbfbe9e1` | 57 | 1,319,718 | MAVLink 协议与 XML 方言 |
| [`src/modules/mavlink/mavlink/pymavlink/`](../../src/modules/mavlink/mavlink/pymavlink/) | `4960d4d20dcf9fc2981785355567fc5773416bc9` | 314 | 10,175,937 | 嵌套的 pymavlink 代码生成器 |
| [`src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client/`](../../src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client/) | `711aef423edd1820347b866d1e4164832df35d04` | 305 | 3,436,825 | Micro XRCE-DDS 客户端 |
| [`src/modules/zenoh/zenoh-pico/`](../../src/modules/zenoh/zenoh-pico/) | `f093aa7955bb24dfa3e626de084583711e3bac5c` | 416 | 2,181,812 | Zenoh Pico 客户端 |
| [`Tools/simulation/chainwing/vendor/PX4-OpticalFlow/`](../../Tools/simulation/chainwing/vendor/PX4-OpticalFlow/) | `8758bd5567aadf2f8ab5deee97701d2c495d0756` | 16 | 58,046 | SITL 可选光流插件的算法库 |
| [`Tools/simulation/chainwing/vendor/PX4-OpticalFlow/external/klt_feature_tracker/`](../../Tools/simulation/chainwing/vendor/PX4-OpticalFlow/external/klt_feature_tracker/) | `a2733b54f17b571dd958be498b57479a4104d8cd` | 9 | 38,035 | 光流依赖的 KLT 特征跟踪 |
| [`Tools/simulation/chainwing/vendor/Micro-CDR/`](../../Tools/simulation/chainwing/vendor/Micro-CDR/) | `3d1b17703c7cf4f22def2910bc845bdb5152d7b5` | 62 | 222,435 | Micro XRCE-DDS 构建使用的 CDR 实现 |

### 范围判断

- `libuavcan` 本体已在 [PX4 的 DroneCAN 源码](../../src/drivers/uavcan/libdronecan/libuavcan/)中。DSDL 和 Python 编译工具以各自的提交固定。7-Nano 目标使用本项目的双路 SocketCAN FD，保留这部分上游代码有利于查阅完整基线。
- [Micro-CDR](https://github.com/eProsima/Micro-CDR/tree/3d1b17703c7cf4f22def2910bc845bdb5152d7b5) 对应 Micro XRCE-DDS 的 v2.0.1 要求。[PX4-OpticalFlow](https://github.com/PX4/PX4-OpticalFlow/tree/8758bd5567aadf2f8ab5deee97701d2c495d0756) 与它的 KLT 子模块沿用原验证构建实际使用的提交。默认 SITL 全目标用到这些代码，构建目录不需要再下载滚动分支。
- 此版本的 PX4 没有单独的 Eigen 子模块。[Plant 构建](../../Tools/simulation/chainwing/plant/CMakeLists.txt) 用 `find_package(Eigen3 3.4 REQUIRED NO_MODULE)` 从系统的 `libeigen3-dev` 取得 Eigen。Gazebo Harmonic、OpenCV、交叉编译器及 Python 包同样按[安装指南](../../Tools/simulation/chainwing/README.md)准备。
- 控制器的18 项 Host CTest 不依赖 GoogleTest。额外的上游 EKF2 GTest 目标使用 [上游固定版本](../../cmake/gtest/CMakeLists.txt.in) `b796f7d44681514f58a683a3a71ff17c94edb0c1`，首次单独开启该套件需要网络或同版本本地归档。它不属于本次交付的两个默认构建目标。
- 本次保留上游原本追踪的设计文件、示例日志、测试向量、图像、压缩包、引导程序及各子目录版权声明。体积最大的文件是 Gazebo Classic 的 Matrice 100 模型，36,250,800 B。没有 50 MB 或以上的单文件。用户的飞行记录、验证数据和本机构建缓存不属于这些上游资源。
- [PX4 许可证](PX4-LICENSE) 与根目录的 [LICENSE](../../LICENSE) 内容一致。各子仓库按原有许可和标注分发，请对照目录内的 `LICENSE`、`COPYING`、`NOTICE` 和各文件头部。

## 原检出中未初始化的其他仿真器依赖

以下八个条目在已验收的递归子模块状态中均以 `-` 开头，未装载源码。它们属于 FlightGear、Gazebo Classic、jMAVSim 或 JSBSim。两个目标以及本工程的 Gazebo Harmonic 世界均未读取它们。保留原始提交号以便追溯，没有创建空 Git 链接。以下路径相对 `./`，仅作来源记录。

| 可选路径 | 锁定提交 |
|---|---|
| `Tools/simulation/flightgear/flightgear_bridge/models/Rascal` | `cbdb2fc7dd44331da1dcd04a891ed7f8c27b1ef0` |
| `Tools/simulation/flightgear/flightgear_bridge/models/TF-G1` | `fdb6dd685f55097230c0eb29aa7e9f5b8d0abf1e` |
| `Tools/simulation/flightgear/flightgear_bridge/models/TF-G2` | `99529413531106836f4303c5389928a4fef04b05` |
| `Tools/simulation/flightgear/flightgear_bridge/models/TF-R1` | `158e429a0110589b1e2adfe868e166271470e144` |
| `Tools/simulation/gazebo-classic/sitl_gazebo-classic/external/OpticalFlow` | `28ef45c1fcb532b2bfd54c16b059c6a545143b2f` |
| `Tools/simulation/jmavsim/jMAVSim/jMAVlib` | `c08380767b21938391bec676a43b36b837af9ba4` |
| `Tools/simulation/jsbsim/jsbsim_bridge/models/ATI-Resolution` | `40571cd808a204f4062128daeb6bb6db8c134c48` |
| `Tools/simulation/jsbsim/jsbsim_bridge/models/Rascal` | `d0d1db1961549e557885002cf9c3cff40cc27be2` |

## 怎样验证克隆的内容

在根目录执行下列命令。前两个检查的计数都应为零，第三项应通过 30 棵树的校验。

```bash
git ls-files --stage | awk '$1 == "160000" { n++ } END { print n+0 }'
find . -mindepth 2 -name .git -print | wc -l
python3 Tools/simulation/chainwing/tools/verify_px4_sources.py
git ls-tree -rl HEAD | awk '$2=="blob" { n++; bytes+=$4 } END { print n, bytes }'
```

[核对工具](../../Tools/simulation/chainwing/tools/verify_px4_sources.py) 按文件内容、可执行位和符号链接目标计算 Git 对象标识。复算每棵来源树时，在内存中把其子模块还原成原始提交记录，并单独验证每个实际交付的子树。上游 README 只取分隔标记后的原文。`docs/chainwing`、`Tools/simulation/chainwing`、两篇专题说明、三个新增的 `.gitattributes`、根目录的 `.git` 和 `build` 不参与主树哈希。三个构建依赖单独校验。主树同时检查含批注的 `annotated_tree` 和仅移除独立批注行后的 v2 归一化 `tree`。三处规则分别位于 `Tools/`、`src/`、`platforms/`，防止合仓后继承 PX4 的换行转换，保留原子模块字节。

[配置入口](../../Tools/simulation/chainwing/tools/configure_px4.py) 在构建目录的 `px4-source` 内建立链接视图。只有版本生成、子模块存在性、固件封装及依赖定位等构建片段在视图内适配。NuttX 与需要写入的配置区使用临时副本，IDE 和可选测试生成文件留在视图中。清除相应的 `build-…` 目录即可移除该视图。请勿把视图作为另一份源码维护。更换机型或修改控制源码后重新配置，并按[差异审阅说明](../../CHAINWING_MODIFICATIONS.md)重新核准受影响的版本锁、补丁及参考数据。
