# Xin2 五板双速率控制器

一块 C0 和四块翼板 F1、F2、R1、R2 共用本模块。每板控制两个舵面。C0 有两路电机，翼板各一路。板号按 0 到 4 排列。机架 `SYS_AUTOSTART=40099` 选择这条控制路径。

[完整改动说明](../../../CHAINWING_MODIFICATIONS.md) · [仓库构建入口](../../../README.md) · [CAN 时序](../../../docs/chainwing/XIN2_MODE2_6MS_CANFD_REPORT.md) · [起降与 Hold](../../../docs/chainwing/XIN2_HOLD_LOGIC_REPORT.md)

## 阅读顺序

1. [RslsDualRateCtrl.cpp](RslsDualRateCtrl.cpp) 的 `Run()` 读取角速度、姿态、解锁状态与链路快照，决定本拍相位。沿 `updateReference → computeGroup / computeWing → publishActuators` 查看命令生成。I/O 循环独立工作。
2. [FlightLogic.cpp](core/FlightLogic.cpp) 的 `centralized()` 使用整组历史，`distributed()` 使用当前本板列与上一拍完整集合。板号与观测列的对应关系见 [RslsCommonConfig.hpp](core/data_profiles/RslsCommonConfig.hpp)。配平、尺度及 X/U/D 系数见 [ProfileNewRearWing.hpp](core/data_profiles/ProfileNewRearWing.hpp)。
3. [rsls_core.cpp](core/rsls_core.cpp) 按本板角速度形成快反馈。[ref_generator.cpp](core/ref_generator.cpp) 对驾驶参考整形。[TakeoffIntegralGate.cpp](core/TakeoffIntegralGate.cpp) 把抬轮、空中积分、着陆保持和复飞条件分开。
4. [BoardPackets.hpp](can/BoardPackets.hpp) 把逻辑字段打包为双路 CAN FD 记录。[FullSpanCan.cpp](can/FullSpanCan.cpp) 和 [Reassembly.cpp](can/Reassembly.cpp) 配对、去重并检查时序。[watchdog_v3b.cpp](core/watchdog_v3b.cpp) 负责失联后的退出与恢复。
5. [RslsZeroCal.cpp](RslsZeroCal.cpp) 协调上锁静态校零，[ZeroCalStorage.cpp](ZeroCalStorage.cpp) 在低优先级工作队列保存，失败时处理回滚。

`Xin1Control` 的 `YawFreeDecoder`、`Xin1SitlBus` 和 `rsls_xin1_status` 是两种架构的共享接口。已移除旧 MODE 0 控制器。

## v2 实板审阅入口

[ControlGuard.hpp](core/ControlGuard.hpp) 将硬锁、舵、动力和组控分开判定。`RslsDualRateCtrl::Run` 每拍统一更新，`publishActuators` 在输出末端保留 ±20° 和每 3 ms 0.6° 的限制。`CommandAge` 分开维护成功慢舵序号、时间及电机有效期。单独更新电机不能复活舵。`wq:rsls_ctrl` 栈 8,192 B，计算工作区归每个实例。`ioLoop` 独立监测双话题成功代数，受控发布停顿 30 ms 后锁存并请求停输出，需明确上锁。

地面 C0 等待四翼就绪，翼板再核验 C0 动力许可。新增 CAN 标志要求五板同版。`rsls_dualrate_ctrl status` 给出拒绝位、采样有效性、输出代数与故障锁存。详见[权限表和 Commander 方案](../../../CHAINWING_MODIFICATIONS.md)。实板不使用仿真辅助解锁，本地 Commander 拒绝就绪时保持禁止。

## 参数入口

| 参数 | 含义 |
|---|---|
| `RSLS_BOARD_ID` | 0=C0，1=F1，2=F2，3=R1，4=R2。板号与测量顺序不同 |
| `RSLS_ARCH_MODE` | 五板设置一致。2 为默认，每 2 个 3 ms 快拍执行分布式慢环。1 每 5 拍执行集中式慢环。非法值告警并回退 2 |
| `RSLS_CAN_MODE` | 0 为镜像双路，1 为主路优先。该参数不选择控制架构 |
| `RSLS_INT_GATE_EN`、`RSLS_TO_*`、`RSLS_HOLD_PHI` | 首项只控制积分冻结，始终跟踪起降，分开检查气压基准、有效空速、杆量及连续计时 |
| `RSLS_THR_CMD_MAX`、`RSLS_THR_MAX` | 前者限制杆量指令，后者为零只禁动力，不取消获准的舵闭环。跑道仿真前者默认 0.20 |
| `RSLS_GND_PIVOT`、`RSLS_GND_LK_CH` | 默认不准零油门原地转向。需独立有效开关、有效落地和 GroundRoll，软件锁不能代替物理开关 |
| `RSLS_WD_GLIDE` | 负值取 0.045 占空比，0 保持为 0。恢复用 225 ms 默认权重渐变 |
| `RSLS_WD_*`、`RSLS_CAL_*` | 失效保护与静态校零。校零要求上锁，未接实物前请勿将仿真偏置移植到实板 |

核对[参数定义](rsls_dualrate_ctrl_params.c)时同时查看[机架默认值](../../../ROMFS/px4fmu_common/init.d/airframes/40099_chainwing_rsls)。待处理的架构变化只在收到有效上锁状态后装载。`param show` 反映存储值，`rsls_dualrate_ctrl status` 可核对实际运行模式。

## 主机回归

在仓库根目录运行以下命令。首条仅需要主机编译工具与工程所列的 Python 依赖。第二条另需已构建的 SITL 与 Gazebo。

```bash
bash Tools/simulation/chainwing/tests/xin2_m2/check.sh
python3 Tools/simulation/chainwing/tools/smoke_xin2.py --seconds 3 --check-switches
```

| 组 | CTest 名称 |
|---|---|
| 架构、起降、共享控制逻辑 | `architecture_mode12`、`landing_hold`、`flight_logic` |
| 帧编解码、节拍、回环和整翼时隙 | `canfd_codec`、`canfd_clocks`、`canfd_udp`、`full_span_can` |
| [工程边界](test/test_hardening.cpp) | `hardening_` 前缀下的 `age`、`recovery`、`bounds`、`failover`、`airspeed`、`power`、`authority`、`heartbeat`、`instances` |
| 校零状态与协议 | `zero_cal`、`zero_cal_wire` |

共 18 项，测试源位于 [test](test/)。[校验脚本](../../../Tools/simulation/chainwing/tests/xin2_m2/check.sh) 另核对 MATLAB 导出的固定输入、D 数据及两架构的六组 200×16 输出。五板测试在临时上锁实例间核对模式切换与非法值告警。硬件时序、真实姿态标定及飞行包线另行验证。
