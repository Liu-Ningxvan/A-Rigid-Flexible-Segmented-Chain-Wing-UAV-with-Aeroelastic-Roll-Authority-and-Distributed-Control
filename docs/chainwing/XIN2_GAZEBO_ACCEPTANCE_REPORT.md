# Xin2 五板仿真与构建验证范围

> 本页记录首版 f083c4d 的历史验收，数值保留用于对照。v2 改用独立工作队列、独立地面授权与校零订阅，主机测试扩展至 18 项。 详见[当前权限与硬件边界](../../CHAINWING_MODIFICATIONS.md)。

本页命令及仿真资源路径以 [Tools/simulation/chainwing](../../Tools/simulation/chainwing/) 为基准。可从仓库根目录执行 `cd Tools/simulation/chainwing`。飞控路径以 [PX4 根目录](../../) 为基准。

本页记录本地复核的范围。上游为 PX4 v1.16.0 `6ea3539157ca358c70a515878b77077af7d4611d`，固件源码提交为 `f083c4db8d18514023f121c48f897927738317ba`。验证环境为 Ubuntu 24.04、WSL2、Gazebo Harmonic、gz-sim 8.10、Python 3.12 和 Arm GNU 13.2。仅使用本地仿真、离线数值数据和 UDP 回环。

## 五板冒烟

运行 `python3 tools/smoke_xin2.py --seconds 3`。每组启动独立的 Gazebo 服务和五个 PX4 进程。按仿真时间等待，再回读各板控制器状态、心跳、油门上限和上锁状态。检查真值 CSV 每列可解析、时间严格递增、存在五板完整输入掩码，退出后复查进程和临时目录。

| 架构 | 五板实际模式 | 心跳掩码 | 五板油门指令上限 | 真值数据行 × 列 | 最后仿真时间 | 退出残留 |
|---|---|---|---|---|---|---|
| MODE 2 | 2 / 2 / 2 / 2 / 2 | 全部 31 | 全部 0.20 | 308 × 100 | 3.070125 s | 0 |
| MODE 1 | 1 / 1 / 1 / 1 / 1 | 全部 31 | 全部 0.20 | 308 × 100 | 3.070125 s | 0 |

行数受退出时机和主机调度影响，回归应以时间、输入完整性和进程状态为准。`--speed` 表示请求的倍率。当前主机的墙钟耗时可能高于仿真时间。

本轮直接在 PX4 根目录布局下构建并运行两种上锁冒烟。使用 `--save-dir` 可保留每组真值、会话及五板日志，回放原始文件时注意运行目录与本机路径。

- 上一轮同一固件的常规手飞入口在独立回环网络验证了 `xin2` 机架标记、默认 MODE 2、18570 → 14550 端口、兼容入口状态命令和 0.20 保护。未接入真实地面站或遥控器。
- 上一轮 GUI 检查在 WSLg 以 X11 窗口和软件渲染运行 MODE 1，`--gui --speed 0.7 --air-spawn` 透传正确。相机跟随和偏移请求均成功。MODE 2 的无头延迟初值也通过检查。所有这些测试均保持上锁且未释放模型。
- 上一轮在临时模式切换测试中，0、−1、257 和 3 分别触发五板告警。实际执行值均为 2。恢复到 1 和 2 时，五板逐一核对通过。

## 构建与回归

| 检查 | 本轮记录 |
|---|---|
| 版本与构建 | 30 棵来源树匹配。7-Nano 与 SITL 均完成干净构建，固件标识均为 `v1.16.0-13-gf083c4d` |
| CUAV 7-Nano | `text=1413808`、`data=4352`、`bss=70976` B，应用 Flash 1,418,160 / 1,966,080 B，72.13% |
| 参数与 ELF | 废弃控制器及数据符号为 0，七个废弃参数均未注册，X、U、D 和共享解码器均存在 |
| EKF | 额外启用 PX4 测试配置，27/27 个 EKF 单元测试目标，176/176 个用例。包含姿态隔离专项 29 项 |
| 控制器 | Host 9/9，六组 MATLAB 参考数据对拍的最大误差 9.53674 × 10⁻⁷ |
| PWM | 板级源码与打包后的脚本各通过 41/41，核对 TIM5 和 TIM4 的映射 |
| Plant 与 HITL | 6/6。包括多体基准、机型与气动表、750 组对称滑流检查、干运行、14 个错误输入及五节点回环 |
| Gazebo | 7/7。包含上述六项，另检查插件动态加载、SDF、网格、轮胎、传感器和初始姿态 |

以 `caf5bed9` 为整理前基线，两版使用同一构建路径、固定 `SOURCE_DATE_EPOCH` 并串行复制 ROMFS 板级脚本。`.text` 和完整 `.bin` 逐字节一致。普通并行构建中，构建时间、路径长度与 ROMFS 文件排列可影响镜像字节。MATLAB R2025b 另从仓库黄金文件和本次 C++ 输出独立复核了六组结果。

Gazebo 套件会重新运行 Plant 与 HITL 测试。两列通过数存在重合。HITL 的五个 UDP 对端均为软件进程，平均实时因子接近 1 仍可能伴随调度迟到。实物时序、总线带宽和最坏执行时间需要独立测量。当前 7-Nano 的 HITL 脚本引用了构建中未启用的 NETMAN，实板 UDP 联网应单独核查，见 [PX4 硬件边界](../../CHAINWING_MODIFICATIONS.md)。

## 额外复现 EKF 测试

主机控制器九项测试不自动运行上游 EKF 套件。在仿真工具目录使用独立构建目录执行下述步骤。第二条配置按上游清单取固定版本的 GoogleTest，需要联网。本次验证用同一提交的临时本地归档，未将它作为运行依赖打包。

```bash
python3 tools/configure_px4.py --config px4_sitl_default -B build-ekf
cmake -S build-ekf/px4-source -B build-ekf -DCMAKE_TESTING=ON -DBUILD_TESTING=ON
mapfile -t targets < <(ninja -C build-ekf -t targets all | awk -F: '/^unit-test_EKF_[A-Za-z0-9_]+: CXX_EXECUTABLE/ {print $1}')
cmake --build build-ekf --parallel 6 --target "${targets[@]}"
ctest --test-dir build-ekf -R '^unit-test_EKF_' --no-tests=error --output-on-failure
```

## 历史试验边界

早期跑道、巡航、转弯、满方向杆、侧风滑翔、高速改出、空速故障和双路断链记录来自不同版本与试验条件。本次没有重新飞完这些科目。历史数据中，持续大方向输入曾使侧滑超过气动表 ±20° 的覆盖范围，收油改出后也有残余侧滑。应固定初始姿态、来流、积分与动力状态后重放，分别比较模型真值、空速与地面站显示。短时上锁检查不能消除这些疑点。

用户可依照 [README](../../Tools/simulation/chainwing/README.md) 从源码重新构建，使用[双架构与 CAN 说明](XIN2_MODE2_6MS_CANFD_REPORT.md)的被动回环流程采集自己的日志。
