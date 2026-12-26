# Chainwing Xin2 定制说明与逐文件差异

**仓库根目录以 PX4 v1.16.0 为基准。** 五段链翼用五块飞控分别测量自身姿态，每块板都需要及时抑制本段角运动，整翼还要协调十个舵面和六个电机。定制工作将本地反馈、全翼协同、姿态估计和五板仿真接到同一套 PX4 接口，保留 Commander 的解锁裁决与执行器保护。

| 对照项 | 精确标识或范围 |
|---|---|
| 上游 | [PX4 v1.16.0](https://github.com/PX4/PX4-Autopilot/tree/6ea3539157ca358c70a515878b77077af7d4611d) · `6ea3539157ca358c70a515878b77077af7d4611d` |
| 当前固件 | `feat/v3-flight-and-follower` · `69f2b442d86dd4ed81817117a980bda4e47f12d6`，从已发布的 `v2.0-p0-hardening`（`fb04f6ff0`）继续加固。源码提交与附带补丁、清单和文档的最终提交分开标识 |
| 去批注固件 Git 树 | `8e5b91aaea21ad9171fab51f3374494efa7548fc`，还原原来的子模块指针并移除独立批注行后复算 |
| 含批注的固件 Git 树 | `b4c04d60814fa07cbcebb47af8214901b11ad739`，在干净上游应用补丁并暂存差异文件后所得的树 |
| 固件差异 | **93 个文件，62 个新增、31 个修改，增加 13,189 行、删除 123 行**。文末给出逐文件统计和原因 |
| 审阅标记 | 搜索 `[Chainwing Xin2]` 查阅定制原因。去批注核验只剔除以该标记起首的独立 `//` 或 `#` 注释行。v2、v3 的逻辑改动仍保留 |
| 源码交付 | [依赖清单](docs/chainwing/VENDORED_SOURCES.md) 与 [版本锁](Tools/simulation/chainwing/vendor/px4_sources.json) 记录 26 棵已初始化子模块树和 3 棵构建依赖。版本、构建和行尾适配单独列出，不计入 93 项 |
| 审阅入口 | [93 个文件的带批注补丁](docs/chainwing/px4_v1.16_chainwing.patch) · [构建与复现](README.md) · [PX4 许可](LICENSE) |

### 仓库布局

| 内容 | 当前入口 |
|---|---|
| 固件与机型 | [控制器](src/modules/rsls_dualrate_ctrl/README.md) · [消息](msg/) · [板级支持](boards/cuav/7-nano/) · [机架 40099](ROMFS/px4fmu_common/init.d/airframes/40099_chainwing_rsls) |
| 仿真工程 | [安装与使用](Tools/simulation/chainwing/README.md) · [Plant/HITL](Tools/simulation/chainwing/plant/) · [Gazebo](Tools/simulation/chainwing/gazebo/) · [模型](Tools/simulation/chainwing/assets/) |
| 构建与回归 | [构建工具](Tools/simulation/chainwing/tools/) · [启动器](Tools/simulation/chainwing/scripts/) · [数值对拍](Tools/simulation/chainwing/tests/xin2_m2/) · [依赖源码](Tools/simulation/chainwing/vendor/) |
| 仅仿真模块 | [rsls_manual_tools](Tools/simulation/chainwing/modules-sim/src/rsls_manual_tools/) 由 `px4_sitl_default` 通过 `EXTERNAL_MODULES_LOCATION` 引入。7-Nano 配置不传此参数 |
| 工程报告 | [工程手册](docs/chainwing/Chainwing_Final_Engineering_Manual.md) · [数据替换](docs/chainwing/DATA_SWAP_README.md) · [测试范围](docs/chainwing/XIN2_GAZEBO_ACCEPTANCE_REPORT.md) |

### 怎样对照上游

在仓库根目录执行下列只读检查。补丁从 `6ea3539` 到上表的含批注固件树生成，只包含飞控差异。展开子模块、移动仿真工具和撰写文档属于仓库整理。校验器首先核对含批注的完整固件树，再移除独立批注行，复算本版去批注源码树。

```bash
python3 Tools/simulation/chainwing/tools/verify_px4_sources.py
git apply --stat docs/chainwing/px4_v1.16_chainwing.patch
git apply --numstat docs/chainwing/px4_v1.16_chainwing.patch
less docs/chainwing/px4_v1.16_chainwing.patch
```

若有独立的官方 PX4 干净检出，可在单仓库根目录设置 `UPSTREAM` 指向该检出后复算。以下最后两行会把补丁应用到外部副本并暂存改动，适合一次性审阅副本。只做冲突检查时停在 `--check`。

```bash
patch="$PWD/docs/chainwing/px4_v1.16_chainwing.patch"
test "$(git -C "$UPSTREAM" rev-parse HEAD)" = 6ea3539157ca358c70a515878b77077af7d4611d
git -C "$UPSTREAM" apply --check --whitespace=error "$patch"
bash Tools/simulation/chainwing/tools/apply_to_px4.sh "$UPSTREAM"
git -C "$UPSTREAM" add -A && git -C "$UPSTREAM" write-tree
```

当前源码树已经包含全部改动。无参数的 `bash Tools/simulation/chainwing/tools/apply_to_px4.sh` 只校验源码和补丁。不要向当前仓库重复应用补丁。

## 1. 双速率控制与五板协同

### 1.1 从传感器到执行器

入口在 [RslsDualRateCtrl.cpp](src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.cpp)。从 `Run()` 顺序阅读最容易分辨哪些动作每拍执行、哪些动作需要全翼数据。

1. 每板按角速度采样时间推进。控制线程取得本板姿态、角速度、传感器有效性、Commander 状态与通信快照。I/O 线程单独收发数据，避免套接字阻塞本板反馈。
2. C0 读取操纵输入、空速与气压信息，生成全翼参考和起降阶段。翼板依据已确认的 C0 参考对齐慢拍。仿真中 `SimSlowSlot` 只消费真实样本，同一慢拍周期即使第一份有效样本迟到也只触发一次慢计算。
3. `computeGroup()` 和 `computeWing()` 按架构分工，`publishActuators()` 合并慢拍舵面基值、本地角速度反馈和限幅。电机另经差动、母线补偿和电机上限处理。快拍与慢拍是调度目标，不能用来推断每个物理执行器的实际响应时间。
4. 慢拍的 `sendSlow()` 负责打包本轮通信内容，`diagnostics()` 发布状态。用 `reference_seq`、时间戳、心跳掩码和失效位联合判断数据是否来自同一轮。

| 路径 | 每次更新使用的数据 | 为什么这样分工 |
|---|---|---|
| 3 ms 本板快环 | `core/rsls_core.cpp` 按板号、舵面端口、局部陀螺及期望角速度计算反馈，使用本机型的安装映射和增益 | 邻段可相对转动。让本板先响应本段角速度，可以降低等待完整通信轮次带来的延迟 |
| MODE 1，15 ms 集中式 | 每 5 个快拍由 C0 组织观测。`NewSls::centralized` 用 X 响应扣除历史状态贡献，按 U 响应计算 16 路基值，翼板从有效的 C0 命令取本板基值 | 保留一个使用完整整翼观测与较长历史的集中式对照。各板仍执行 3 ms 局部反馈 |
| MODE 2，6 ms 分布式 | 每 2 个快拍由各板计算本板负责的端口。`NewSls::distributed` 当前抽头只使用本板列，滞后一拍才使用全翼集合。C0 仍负责公共参考、外环积分和电机协调 | 当前拍可立即使用本地新息，避免将尚未送达的远端观测当成本拍数据。四个翼板保留自己的局部求解能力 |

**分布式边界。** [FlightLogic.cpp](src/modules/rsls_dualrate_ctrl/core/FlightLogic.cpp) 组织前馈、快慢动压滤波、外环积分、慢响应、地面转向与空中电机差动。C0 占 7 个观测分量，四块翼板各占 5 个，共 27 个。C0 的第 7 个分量位于全局列 26。每块翼板向 C0 回传的附加电机量不计入这 27 列。翼板使用本地求得的舵面基值，电机目标取自匹配时隙的 C0 命令。仅凭“分布式”不能假定断开 C0 后仍可正常运行。

`updateDistributed()` 按 16 位序号寻找上一时隙的新息，检查本板及远端数据年龄。只有 `mask == 31` 才写入完整历史，缺板会使可用历史失效。`pushCohort()` 拒绝重复和逆序集合，序号跳变时截断历史。相关帧还受各自的有效期限制。链路心跳齐全与一整轮新息齐全是两项独立条件。

### 1.2 参数、参考与数据

| 文件或符号 | 改动和原因 |
|---|---|
| [RslsCommonConfig.hpp](src/modules/rsls_dualrate_ctrl/core/data_profiles/RslsCommonConfig.hpp) | 统一快慢周期、端口所属关系、舵面符号、线序到测量顺序的映射。五块板按 C0、F1、F2、R1、R2 编号 0–4，内部解码顺序通过 `WireToMeasurement` 转换 |
| [ProfileNewRearWing.hpp](src/modules/rsls_dualrate_ctrl/core/data_profiles/ProfileNewRearWing.hpp) | 固化配平、尺度、几何、前馈、局部增益、X/U/D。X 为 20×27×27，U 为 20×16×27，D 为 2×16×27，分别占 58,320、34,560、3,456 B。它们对应具体的采样周期与机型，不能只改周期就继续沿用 |
| [Xin1Control.cpp](src/modules/rsls_dualrate_ctrl/core/Xin1Control.cpp) | 共享 `YawFreeDecoder` 用相邻板的重力方向、角速度和关节几何恢复相对运动。观测几何变差时降低重力校正权重。消除对五板绝对偏航一致的需求，仍须保证安装坐标与静态零位正确 |
| [AirBaroVelocity.hpp](src/modules/rsls_dualrate_ctrl/core/AirBaroVelocity.hpp) | 将可用空速和气压高度变化结合姿态转换为前向及机体向下速度，分别报告有效位。侧向速度缺乏独立实测，解码器采用横向配平值。不能将这个占位量当作实测侧滑角 |
| [ref_generator.cpp](src/modules/rsls_dualrate_ctrl/core/ref_generator.cpp) | 分开处理 Manual、Acro 与 Stabilized。增稳参考受位置、角速率和加速度约束，协调转弯与手动偏航叠加。地面阶段清零角速率参考并屏蔽预抬轮俯仰杆，避免离地首拍释放先前的整形量 |
| [Xin1SitlBus.cpp](src/modules/rsls_dualrate_ctrl/core/Xin1SitlBus.cpp) | 保留按时隙访问的 POSIX 共享采样接口，以序号检查并发读写。普通五板通信用 CAN FD 仿真传输。离线整组采样和可选空气数据通道是单独的实验入口 |
| [参数表](src/modules/rsls_dualrate_ctrl/rsls_dualrate_ctrl_params.c) | 64 个参数定义涵盖板号、架构、气动调度、推力、门控、看门狗、校零和总线路由。参数声明、40099 机架默认值、板级配置和仿真启动覆盖值须分别核对 |

**为什么移除 MODE 0。** 旧控制器使用另一套响应数据与专属参数，继续提供该路径会让同一个模式号指向不同机型，也会占用板载 Flash。当前目标只有两种 Xin2 架构。原有七个专属参数与旧数据头不再链接。保留 `Xin1` 名称的解码、采样和状态主题是兼容接口。此处比较对象是官方 v1.16.0，旧实验分支的内部删除不会显示成官方补丁里的删除项。

`RSLS_ARCH_MODE` 的元数据范围为 1–2，默认 2。先校验有符号整数再转为枚举，0、−1、3、257 等非法输入均产生告警并实际使用 2，避免 257 截断后变成 1。保存值不自动重写。飞行中发现待处理参数更新后，需收到新鲜的 Commander 上锁状态才重新装载，失联不构成上锁确认。切换时清空慢响应、外环积分、本地新息、时隙与相位。软件地面锁有独立的即时读取路径。

### 1.3 保护逻辑与校零

- **执行器许可。** `hardLock()` 检查 lockdown、手动锁、强制失效、ESC 校准与急停。`updateAuthority()` 统一汇总本机和主板许可。翼板先见到 C0 上锁，再由 `followerArming()` 向本地 Commander 提交 `param2=0` 的普通请求，保留本地 `ready_to_arm`、硬锁和急停否决。预解锁仅可能有舵，不给动力。详见 §1.6。
- **地面与起飞。** [TakeoffIntegralGate.cpp](src/modules/rsls_dualrate_ctrl/core/TakeoffIntegralGate.cpp) 记录静态气压基准并跟踪来源。常规抬轮门槛为 14 m/s，也接收独立离地确认。进入爬升阶段后，需增稳、非手动、有效相对高度至少 3 m、有效空速至少 14.8 m/s，连续保持 0.30 s 才激活空中积分。13.5 m/s 用于地面判断。参数 `RSLS_TO_*_MS` 中用于速度的后缀表示 m/s。
- **着陆与复飞。** 有效且未冻结的空速在 0 与 10 m/s 之间、有效油门不高于 5%、C0 滚转绝对值不高于 15°，同时持续 0.45 s 后进入 Hold，抑制低速积分累积。地面锁解除且空速至少 11.5 m/s 或油门至少 15% 的恢复条件持续 0.25 s 才允许恢复。计时中断重新累计。详见 [Hold 门控说明](docs/chainwing/XIN2_HOLD_LOGIC_REPORT.md)。
- **指令与物理限制。** 舵面 ±20°，每个 3 ms 快拍的变化上限为 0.6°。`RSLS_THR_CMD_MAX` 对归一化油门指令缩放，`RSLS_THR_MAX` 约束电机输出。仿真启动器先设跑道会话的 0.20 指令限制，通用脚本只在缺值时提供 1.0。地面差动上限 `RSLS_GND_MAX` 的参数定义为 0.24，机架 40099 设置缺省值 0.24。日志追因应读取实际参数。
- **通信失效。** [watchdog_v3b.cpp](src/modules/rsls_dualrate_ctrl/core/watchdog_v3b.cpp) 以物理时间累计丢失。默认 `RSLS_WD_TRIP=4` 仍按 15 ms 单位换算为 60 ms。对端报警和传输超时也可触发降级。慢环权重默认用 75 ms 退出，连续健康 3 s 且退出完成后，再以 225 ms 渐入。翼板油门保持和滑翔过渡另计时。采用物理时间可避免 MODE 2 把原有超时压缩为 24 ms。
- **静态校零。** [RslsZeroCal.cpp](src/modules/rsls_dualrate_ctrl/RslsZeroCal.cpp) 对接遥控开关、各板静止状态和异步存储。`core/ZeroCal.hpp` 管理释放、触发、取样、暂存、保存及确认阶段，`core/ZeroCalWire.hpp` 在上锁状态传递命令和各板回执。`ZeroCalStorage.cpp` 在低优先级队列校验偏置、复查上锁和截止时间、保存或回滚。目的在于避免部分板带新偏置、部分板仍带旧偏置运行，也避免写存储器拖延 3 ms 回路。失败需检查状态、掩码和 `rollback_failed`。

### 1.4 双路 CAN FD

| 层次 | 实现与约束 | 设计理由 |
|---|---|---|
| [CanProtocol.hpp](src/modules/rsls_dualrate_ctrl/can/CanProtocol.hpp)、[BoardPackets.hpp](src/modules/rsls_dualrate_ctrl/can/BoardPackets.hpp) | 规定板号、字段量化、扩展 ID、长度、序号和应用层 CRC。每条链路每个完整慢拍为 C0 两条 64 B 和四块翼板各一条 48 B。电源等辅助字段按节拍嵌入 | 将控制向量、观测和兼容字段压入可预测的帧数。代码中兼容分片及 32 维中间布局不能当成实际总线帧数或 27 维控制矩阵大小 |
| `FullSpanCan.hpp/.cpp` | 复原参考、角速率、定向命令、重力、陀螺、电源及新息。保留最新和前一批记录，主要观测新鲜度上限 45 ms | 接收时刻与消费时刻不同。先匹配序号和年龄，再把分片解释成同一轮物理量 |
| `Reassembly.hpp/.cpp`、`PeerLinkMonitor.hpp` | 检查分片一致性、超时、重复和跨板集合，区分最近一次收齐时间与最近一次收到的散帧。心跳位按板号排列 | 冗余线路可能重复、乱序到达。重复帧不能成为第二份独立观测 |
| `ICanTransport.hpp`、`DualCanTransport.hpp` | `RSLS_CAN_MODE=0` 对两路镜像发送。值 1 时优先主路，冷启未见主路时须等待 ≥100 ms 且副路有三次连续有效进展、相邻和最近帧均小于 30 ms。主路曾建立后按 30 ms 丢失切换。完整 C0 帧对走同一选定路线 | 将通信冗余策略与 `RSLS_ARCH_MODE` 解耦。看到 CAN 路由值 0 不代表旧控制架构仍存在 |
| `SocketCanTransport.cpp`、`UdpMulticastCanTransport.cpp`、`TxWake.hpp` | 实板采用 SocketCAN FD，SITL 采用 72 B UDP 封装，Linux 使用非阻塞 eventfd 唤醒发送线程 | 两个环境共用编解码和序号检查。回环测试能验证接收逻辑，电气终端、仲裁和线束延迟仍需实测 |

### 1.5 如何验证控制器

运行 `bash Tools/simulation/chainwing/tests/xin2_m2/check.sh`。模块 CMake 在 PX4 构建时注册工作队列模块，在独立配置时编译共享计算库。22 项 CTest 由九份测试源码注册。MATLAB 对拍另计六组，每组 200 行 × 16 路，分别检查两种架构的 `core`、`update` 和 `dual`，最大绝对误差要求小于 10⁻⁵。参考文件是随仓库发布的 MATLAB 导出数据。

| 主机测试 | 验证的问题 |
|---|---|
| `architecture_mode12` | 默认模式、0 与其他非法值回退、两架构周期、切换与边界输入 |
| `landing_hold` | 进入、拒绝、保持和复飞计时，以及阶段间的输入有效性 |
| `flight_logic` | 参考、空气数据、地面差动、电机约束与控制器计算 |
| `canfd_codec`、`canfd_clocks`、`canfd_udp` | 物理记录编解码、时序与仿真传输分别检查，便于定位失败层次 |
| `full_span_can` | 全翼帧的时隙匹配、配对和异常接收 |
| `hardening_age/recovery/bounds/failover/airspeed/power/authority/heartbeat/instances` | [test_hardening.cpp](src/modules/rsls_dualrate_ctrl/test/test_hardening.cpp) 的九项独立用例，覆盖慢舵时效、滑翔与恢复、参数、冷启、空速、供电、权限、发布及实例隔离 |
| `v3_follower`、`v3_taxi`、`v3_envelope`、`v3_thrust` | [test_v3.cpp](src/modules/rsls_dualrate_ctrl/test/test_v3.cpp) 检查跟随拒绝和上锁沿、地面速率与制动、参考含积分限幅、空中正斜率与权限 |
| `zero_cal`、`zero_cal_wire` | 校零状态机与线协议分别回归，检查异常回执和上锁约束 |

### 1.6 v2 实机加固的权限、时间与故障边界

**同版五板成组验证。** `FullSpanCan.hpp` 的原有帧内增加 `health.MotorReady=4` 和 `flags.MotorPermit=32` 的含义，仍经 CRC、配对、去重和新鲜度检查。五板须一起升级或一起回退。旧固件不能正确表达新增的否决。ULog 的五条 `Rsls*.msg` 保持字段类型、顺序、名称和兼容槽不变。不得从心跳掩码 31 推断动力、解算或校零已获准。

[ControlGuard.hpp](src/modules/rsls_dualrate_ctrl/core/ControlGuard.hpp) 的 `ControlAuthority::evaluate` 是本拍唯一的输出权限计算点。地面准备由翼板先报告本地条件，C0 再给动力许可，避免相互等待。下表每行都叠加上一层的必要条件，独立硬锁始终优先。

| 场景 | 舵面及组控 | 电机 |
|---|---|---|
| 硬锁、急停、发布超时锁存，或无有效传感、模式、对端许可 | 锁定发布，清理旧解算 | 锁定发布 |
| 只有 Commander 预解锁 | 沿用原本地舵通路，不进入组控 | 禁止 |
| 有本机解锁、I/O 和传感许可，`RSLS_THR_MAX≤0` | 舵仍可用。受控模式、非地面、链路就绪、未进 Failsafe，另有新慢解才用组控 | 本机无动力，C0 不发动力许可 |
| 地面滑跑 | 保留地面阻尼，无全翼慢舵 | C0 还要求四翼的观测和回执各 ≤24 ms、有效、已解锁、就绪且无报警。翼板还查主控许可、本机上限和命令时效 |
| 已进入飞行 | 一块翼板掉线触发监视及局部降级 | 不用地面四翼全票逻辑切断全机。翼板保留最近明确否决，失联降级不得越过本机限值 |

`rsls_dualrate_ctrl status` 显示 `deny`，按十进制位值组合，1 硬锁、2 未解锁、4 传感无效、8 I/O 未就绪、16 无模式、32 对端否决、64 动力上限无效或为零、128 组控条件不足、256 动力许可被拒、512 发布故障。部分位只影响一条路径。比如地面有 128 属于正常现象。

- **慢舵和电机分账。** `CommandAge` 记录成功的慢舵序号、时刻、有效位。有效期严格小于 6 或 15 ms。仅有新电机输出、同序重放或快拍不续期。缺组控授权、缺观测或本拍失败撤下舵基值，仍走本地快反馈和最终限速。MODE 2 缺上一组新息时可发送本地新息以重新成组，不能把部分解算当完整命令。
- **积分和地面阶段。** `RSLS_INT_GATE_EN=0` 只取消 `holdIntegral` 的积分冻结，阶段和地面混控仍运行。`takeSlowState()` 的复飞沿保留到首次成功的慢解。`RSLS_GND_LOCK` 软件请求在已解锁 Active 被拒绝。其余空中阶段还需落地、有效低空速和气压相对高度小于 0.3 m。原物理地面开关仍有独立作用，不得作为空中切模式开关。
- **零油门转向。** 默认 `RSLS_GND_PIVOT=0`，地面零总油门清空差动。只有明确开启、地面开关 `RSLS_GND_LK_CH` 非零且不同于校零通道、有效遥控高位 >1750 µs、油门有效、`RSLS_THR_CMD_MAX>0`、有效落地及 GroundRoll、动力权限齐全、偏航超过死区时才允许原地差动。v3 在低油门经接地与反馈核验后允许有限增推，回中后制动仍需动力权限。见 1.8 节。零油门许可不可旁路急停和硬锁。地面通道和校零通道使用独立的 `input_rc` 订阅，防止 `copy` 消耗另一路 `update` 的代数。实板先拆桨、核对独立急停和失联回低、上电低位及舵向。不要复用校零、解锁或急停通道。`0.20` 缩放油门杆，不是所有电机的绝对上限。40099 的原地差动另受 `RSLS_GND_MAX=0.24` 和电机上限约束，可能超过 0.20，并会产生平移。
- **供电和故障恢复。** `updateBattery()` 仅用已连接、非未来、正有限、年龄 ≤500 ms 的电压。失效清滤波，补偿回 1.0。电流另查非负有限性。状态命令显示 `battery_valid`，电源记录报警位值 1/2 分别表示电压/电流无效。负 `RSLS_WD_GLIDE` 选 0.045 最终占空比，显式 0 仍为 0。`GlideBlend` 在已补偿的输出域插值，`restoreServo` 用 `outer_fade_alpha` 从降级局部端向完整端过渡。恢复默认 225 ms，末端仍限舵角与速率。
- **参数边界。** `setting` / `integerSetting` 校正时 `PX4_WARN` 同时报告请求与生效值。`RSLS_WD_HOLD_S` 为 0–20 s，`RSLS_WD_REC_S` 为 0.1–20 s，C0/W 的 PITCH、ROLL 为 0–20。`RSLS_TO_ACT_MS` 为 10–35 m/s，且不低于 `RSLS_TO_ROT_MS`（5–35 m/s）。`RSLS_LIFT_V_LO` 为 8–34、`HI` 为 9–35 m/s，且 HI 至少比 LO 高 1 m/s。正常参数待确认上锁才重新加载。软件地面锁单独实时读取并过阶段判定。
- **校零和估计。** 校零仅把偏航圆均值用于诊断，偏航偏置固定 0，保留滚俯、静止、采样、写前写后上锁检查与回滚。`airspeed_selector` 使用 [AirspeedIndex.hpp](src/modules/airspeed_selector/AirspeedIndex.hpp) 校验上个及当前索引，物理编号须在 1 到已接入数内且不超过数组容量。−1、0 和无传感器情况的物理诊断为 NaN，保留有效的非物理空速源语义。
- **任务停摆。** 首次尝试受控解锁写入前即置观察位，`published` 仅在电机与舵两个话题均发布成功时推进代数。独立 `ioLoop` 发现该代数停顿 ≥30 ms 后锁存、尝试发布两路 NaN，需新鲜的 Commander 上锁报告才清除。用 `output_seq / timeouts / latched` 诊断。此监控不能检测置观察位前的启动停摆，不能证明下游 PWM、ESC、机械动作安全，控制和 I/O 同停还需独立硬件看门狗及失信号保护。
- **计算预算。** [工作队列配置](platforms/common/include/px4_platform_common/px4_work_queue/WorkQueueManager.hpp) 通过按名创建机制建立同优先级的 `wq:rsls_ctrl`，栈 8,192 B。`_work`、`NewSls::work_` 和 `DecoderScratch` 为实例私有，矩阵用引用与输出参数。常量在初始化/切换架构时核验，动态输入仍逐拍检查。该版 7-Nano ELF 在指定的 WorkQueueRunner 到矩阵叶子调用链上，MODE 2 两条各 1,088 B，MODE 1 C0 为 928 B。静态路径不含其他分支和中断。v3 新增的跟随模式路径到 `followerMode` 为 640 B，至 `MotorMixer::step` 为 544 B。与发布的 v2 相比，`task_spawn` 的单实例分配由 28,760 B 增至 29,104 B，另计 uORB 队列和调度开销。实板需测高水位、最小剩余堆及最坏调度延迟。

### 1.7 v3 原生翼板跟随与本地拒绝

[RslsDualRateCtrl.cpp](src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.cpp) 在 `parameters()` 校验机架、板号和架构。只有 `SYS_AUTOSTART=40099` 且配置和实例板号一致的 1–4 号翼板进入注册流程。C0 持有飞手输入。翼板按 40099 机架设置 `COM_RC_IN_MODE=4`，不伪造摇杆。Commander 的通用检查和其他机型均未改动。执行链可对照 [ModeManagement](src/modules/commander/ModeManagement.cpp)、[ExternalChecks](src/modules/commander/HealthAndArmingChecks/checks/externalChecks.cpp) 及 [PX4 v1.16 外部模式说明](https://docs.px4.io/v1.16/en/ros2/px4_ros2_control_interface)。

1. `followerMode()` 注册 `RSLS CAN follower`，校验请求 ID、名称、外部模式号和预检号。无执行器注册、无内置模式替换。每板只向自己的 Commander 发布，正常停机时注销。[仿真助手](Tools/simulation/chainwing/modules-sim/src/rsls_manual_tools/RslsManualTools.cpp) 仅提供遥测，已删掉原来的简化预检和解锁路径。隔离采集时遥测间隔由 50 ms 缩短到 20 ms，避免慢仿真下仪表板超过墙钟超时，保留接收端全部检查。
2. [FullSpanCan.hpp](src/modules/rsls_dualrate_ctrl/can/FullSpanCan.hpp) 的 `Reference.flags` 高两位 `01/10` 对应 MODE 1/2。只认源板为 C0 的成对帧。未声明、错配、非法配置或 C0 无法给出可信姿态和解锁状态时，不产生新的跟随授权。沿用原帧长度、序号和 CRC。**五板必须整组更新**，旧控制器不识别新位，禁止混装。CRC 与板号检查用于检错，不能证明发送者身份。
3. [FollowerGuard.hpp](src/modules/rsls_dualrate_ctrl/core/FollowerGuard.hpp) 检查本地姿态、陀螺、硬锁、急停、安全按钮、输出故障、I/O 与 Commander 时效。心跳窗口 24 ms，配对参考窗口 45 ms，要求五板齐全、无对端告警且 Watchdog 为 Normal。必须先看到健康的新鲜 C0 心跳与参考同时上锁。失配后直接恢复参数或重启翼板，不允许追随已有高电平。必须重新给出上锁沿。曾经解锁的翼板自行上锁后也要重新走该流程。
4. 预检应答要求姿态和角速度。只有双帧都请求解锁、本地预检通过、确实选中了已注册模式，才发送 `VEHICLE_CMD_COMPONENT_ARM_DISARM`，`param2=0`。不替代 Commander 的最终决策。已解锁时链路中断只保留现有局部降级运行资格，同时声明 `mode_req_prevent_arming`。地面还要通过 C0 的四翼共识，飞行中保留独立 Watchdog。收到明确上锁立即撤去输出，随后提交正常上锁请求。

`rsls_dualrate_ctrl status` 中的 `follower_deny` 是当前原因位图。0 表示这组本地条件满足，仍需 Commander 许可。

| 位值 | 触发原因 | 位值 | 触发原因 |
|---:|---|---:|---|
| 1 | 机架或板号不在范围 | 2 | 姿态或陀螺无效 |
| 4 | 锁定、急停或安全按钮 | 8 | C0 心跳无效或超时 |
| 16 | 参考无效或超时 | 32 | 板号配置或架构不匹配 |
| 64 | 失联、对端告警或恢复期 | 128 | 本地抑制锁存 |
| 256 | 未见有效上锁沿 | 512 | 本地 Commander、发布或 I/O 异常 |
| 1024 | C0 降级或解锁时导航无效 | | |

### 1.8 低油门桨效、坡度和地面转向

[FlightLogic.cpp](src/modules/rsls_dualrate_ctrl/core/FlightLogic.cpp) 的 `MotorMixer::step` 处理两类工作点。X/U/D、27 维观测、快慢周期和舵面限幅保持不变。

**空中。** [六桨模型](Tools/simulation/chainwing/plant/src/Propulsion.cpp) 中前进比随转速变化。大前进比下 `Ct` 为负且前进比被截到 1.2，增加指令会先增加阻力。15 m/s、标称 6S、静止起转扫点在约 0.200 占空比出现推力极小值。把原来在巡航正斜率区使用的差动搬到这里，可能给出反向偏航力矩。这个现象在直飞、侧滑尚未越过气动表之前即可复现。

- 新参数 `RSLS_J_GUARD` 为每 m/s 的占空比下界系数，范围 0–0.020，默认 0.015。0 仅供回归旧分配。仅正常空中组控且空速有效时，分配下界取 `max(RSLS_AIR_IDLE, RSLS_J_GUARD × Vslow)`。共同抬升预留至多 0.025 或配置差动上限中较小者。抬升受 `RSLS_AIR_LIFT` 和原高速退抬升曲线限制，集体指令从 0 到 0.07 线性给出抬升权限。预算不足时按比例压缩负端差动，正端仍受 1.0 约束。最终电压补偿与 `RSLS_THR_MAX` 继续有效。下界是分配器的目标工作区，不保证每只桨的瞬时转速或推力为正。
- 本机反馈只使用可用传感量和原控制输出。`beta_true_deg` 只属于试验观测或既有隔离驾驶脚本。仿真的 0.20 是杆量缩放，原有差动和抬升可使单桨超过此值。低油门下仍会失高。空速回退、低电压、侧风和实桨刹车区都需额外验证。
- [ref_generator.cpp](src/modules/rsls_dualrate_ctrl/core/ref_generator.cpp) 保留每满杆 65° 的原始小杆标度，限制目标与整形状态，再由 `OuterPI::reserveBank` 约束积分空间。`RSLS_BANK_MAX` 默认 40°，范围 10°–45°。`FD_FAIL_R` 默认 60°，启用时参考另受 `max(0, FD_FAIL_R − 15°)` 约束，关闭检测不会放大本机上限。起飞过渡还受 `RSLS_TKF_BANK` 约束。只限增稳参考，不限制手动或特技模式的真实姿态。仿真不再把故障角放宽到 80°。

**地面。** `RSLS_GND_RATE` 设满杆目标偏航角速率，默认 18°/s、范围 5–20°/s。C0 陀螺 Z 轴与目标之差按 0.115 rad/s 归一化，限幅后用 0.38 s 建推、0.08 s 卸载。反向先卸载再增推。杆回中后仅在此前有方向输入且仍获许可时允许最长 1.2 s 的反向力矩，速率绝对值低于约 1.43°/s 时停止。没有负推力，制动只抑制偏航，地速仍可能增加。

- 有油门时需要确认接地、有效杆量和完整翼板角速度反馈才能低速增推。未给原地许可时，增推权在 0–0.04 有效油门内由零平滑建立，0.09–0.19 再逐渐退回只减推。0.046 工况对应 23% 杆乘 0.20。差动优先长力臂，C0、内翼、外翼原权重分别再乘 0.06、0.32、2.2 并封顶为 1。两侧前摆削减继续工作。零油门撤销 CH7 许可当拍清空混控，物理停桨存在时延。
- 0.24 是低油门额外转向上限，不截断原有高油门直线滑跑。CH7 控制零油门许可，带油转向不需要 CH7 高位。正常入口默认不允许零油门转向，CH6 校零订阅独立。对照任务中零油门转到 90° 后，保持 CH7 高位观察 1.7 s 制动，再拉低。v2 在到角时立即拉低，比较时须区分这项操作差异。

### 1.9 隔离复核入口

在 `Tools/simulation/chainwing/` 已完成构建后执行以下命令。每次使用新的运行名。`native` 省略五板手飞助手并记录真实 uORB 状态，故意在上锁时让 2 号翼板架构错配，然后验证拒绝、重新上锁、双路失联和恢复。`clean` 保留旧空投驾驶脚本，`turn` 不使用该脚本的真值偏航修正。巡航用例的环境覆盖只在隔离仿真进程内使用。

```bash
bash tools/xin2_isolated.sh native-v3 2 native
bash tools/xin2_isolated.sh taxi-v3 2 ground
python3 tools/score_xin2.py taxi-v3
for m in 2 1; do
    bash tools/xin2_isolated.sh "low-v3-$m" "$m" clean
    XIN0_TEST_THR_CAP=1 bash tools/xin2_isolated.sh "cruise-v3-$m" "$m" turn
done
```

## 2. EKF2 姿态隔离与地面重力融合

**问题出在观测与状态的耦合。** 飞机弯曲时，各段 IMU 的重力投影和角速度可以不同。四块翼板缺少独立磁航向、气压和空速观测。把加速滑跑误判为静止，会令零速度或陀螺零偏学习吸收真实运动。高度残差还可能经协方差交叉项修正姿态和偏置，使控制器把估计误差解释为翼段形变。

[EKF2 的参数定义](src/modules/ekf2/module.yaml) 为 `EKF2_ATT_LOCK` 提供三个位，通用默认值为 0。40099 机架与跑道脚本给 C0 设 3，翼板设 7。这里的“锁”限定特定观测可以修正哪些状态，IMU 姿态传播、独立的初始倾角对准及其他许可的观测仍然工作。

| 位 | C0 / 翼板 | 哪个环节改变 | 原因 |
|---|---|---|---|
| 0，值 1 | 开 / 开 | 重力矢量校正需处于上锁、着陆、静止且未在空中的许可窗口，仍受原加速度及水平辅助条件约束 | 机动加速度和翼段振动会改变加速度计测得的比力，直接按重力解释会引入倾角误差 |
| 1，值 2 | 开 / 开 | 解锁即停止并清空零速、静态陀螺学习的待处理量，伪位置也不再依赖被否决的“静止”标志 | 避免滑跑加速被观测强拉到零速度，避免旧静态均值在起飞后继续更新 |
| 2，值 4 | 关 / 开 | 解锁或判定在空中时，相关高度和伪水平位置更新仅允许影响位置与速度 | 翼板缺少中心的导航观测。保留本地姿态独立性，C0 继续使用其自身的导航链路 |

### 2.1 从参数到状态修正的 14 个文件

| 涉及文件，均相对 `src/modules/ekf2/` | 改动和依据 |
|---|---|
| `module.yaml`、`params_gravity.yaml`、`EKF/common.h` | 给出位掩码和默认关闭的兼容开关。`EKF2_GRAV_GND` 可单独限制地面重力融合，`EKF2_HGT_ATT_BLK` 的旧行为只在空中生效。检查旧参数时需与新位掩码合并判断 |
| `EKF2.hpp`、[EKF2.cpp](src/modules/ekf2/EKF2.cpp)、`EKF/estimator_interface.h` | 把 Commander 的解锁状态与延迟送入融合的落地标志分开。只有两个来源都有效，窗口才从两者时间戳的较晚者开始，到 Commander 时间加 750 ms 与落地状态时间加 1,500 ms 中的较早者为止。来源不合格则关窗。`gnss_ctrl == 0` 时跳过 GPS 送样 |
| `EKF/aid_sources/gravity/gravity_fusion.cpp`、`EKF/control.cpp` | 按最新 IMU 时钟复核重力许可，独立处理静态更新复位，避免只依赖延迟标志。初始对准与后续连续重力融合分开 |
| `EKF/aid_sources/fake_pos_control.cpp`、`EKF/aid_sources/range_finder/range_height_fusion.cpp` | 为伪水平位置与测距更新增加来源标记。测距只在 `update_height` 为真时沿高度辅助分支处理，避免误伤单纯的地形估计 |
| [EKF/ekf.h](src/modules/ekf2/EKF/ekf.h)、[EKF/ekf_helper.cpp](src/modules/ekf2/EKF/ekf_helper.cpp) | 集中判定位掩码，在 Joseph 协方差更新前清除非位置、速度分量的卡尔曼增益。状态修正跳过四元数与偏置等项，隔离观测内不再通过方差限幅引入间接修正。预测路径继续维持方差约束 |
| `test/CMakeLists.txt`、[隔离测试](src/modules/ekf2/test/test_EKF_height_attitude_isolation.cpp) | 单独注册 PX4 的 EKF 测试，覆盖高度与伪位置、协方差半正定性、位组合、地面/空中差异、加速误判静止、陀螺学习恢复和重力许可。此套 GTest 与控制器的 22 项 Host CTest 分开计数 |

### 2.2 如何区分 C0 和翼板

[SITL 启动器](Tools/simulation/chainwing/scripts/launch.sh) 为各板分别传入参数。C0 连接气压、空速及中心导航传感器，当前跑道场景将 `EKF2_GPS_CTRL` 设为 0。传感器主题有消息不等于 EKF2 启用了相应融合。翼板设 `EKF2_MAG_TYPE=5`、`SYS_HAS_MAG=0`、`EKF2_BARO_CTRL=0`、`SYS_HAS_BARO=0`、`SYS_HAS_NUM_ASPD=0`。检查翼段倾斜时，首先按板号核对原始姿态、校零后姿态、许可状态和相邻板惯性数据，不应强迫五块板的俯仰与滚转相等。

## 3. Gazebo Harmonic 五板并行桥接

| 改动位置 | 行为 | 原因 |
|---|---|---|
| [GZBridge.hpp](src/modules/simulation/gz_bridge/GZBridge.hpp) | 为专用桥增加舵面、电机回调、最近样本、发布器、时钟与故障状态 | 让每个 PX4 进程保留该段的数据，标准 Gazebo 机型仍走上游路径 |
| [GZBridge.cpp](src/modules/simulation/gz_bridge/GZBridge.cpp) 的 `initChainwing()` | 匹配 `chainwing_c0`、`chainwing_f1`、`chainwing_f2`、`chainwing_r1`、`chainwing_r2`。五板各订阅本段 IMU，只有 C0 额外订阅磁场、气压、卫星导航、空速与世界位姿。整机位姿按 `chainwing_5seg` 识别 | 一个 18 自由度模型具有五套运动不同的传感器，若按五架刚性飞机订阅会混淆机体与分段坐标 |
| `publishChainwingActuators()` | 直接消费 `actuator_servos` 和 `actuator_motors`，向 `/model/<段名>/rsls_actuators` 发送时间（秒）、两个舵面和两个电机槽。无更新时不发，已有更新时过期达 50 ms 或非有限的通道填 0 | 控制器已确定每段执行器归属。[18 自由度插件](Tools/simulation/chainwing/gazebo/LegacyGround.cpp) 负责执行器和动力学，重复走标准混控会再次分配相同命令。仍保留控制器许可和幅值限制 |
| 回调与时钟 | 输出更新可唤醒桥接，周期工作间隔为 3 ms。时钟向下对齐至 1 ms 网格，同一毫秒内不重复推进 | 将物理子步与 IMU/控制任务区分，减少锁步仿真中的重复更新 |
| 气压与空速回调 | `--fault-at-s` 规定启用时刻。`--baro-bias-m` 按高度偏差换算静压，`--pitot-freeze-mps` 用原始静压与温度估算密度并合成指定速度对应的差压 | 可分别观察高度基准偏移及空速停滞对积分门控、调度与回退的影响。故障作用于传感器输入，物理真值保持独立 |

默认气压偏置为零，未指定空速冻结值时不注入冻结。比较估计量与 `xin0_truth.csv` 时应说明 `RSLS_SIM_AIR_TRUTH` 的实际设置。研究传感器故障时可用 `--no-air-truth` 排除仿真空气数据旁路。上锁冒烟只验证数据流与退出，不证明故障条件下的闭环性能。

## 4. CUAV 7-Nano 板级支持

板卡为 STM32H753II，配置入口在 [boards/cuav/7-nano](boards/cuav/7-nano/)。**7-Nano 板级目录有五个固件差异文件。** [timer_config.cpp](boards/cuav/7-nano/src/timer_config.cpp) 沿用上游的物理定时器映射，两个版本的 Git blob 均为 `beee94fbf05cb43d085fd0f9321282e682dc5048`。频率和功能分配来自启动参数，上游映射文件不计为本项目修改。

| 板级改动 | 内容与原因 |
|---|---|
| [default.px4board](boards/cuav/7-nano/default.px4board) | 编入 RSLS 与 `PWM_OUT_SIM`。移除标准分配器、多套通用飞行控制、标准 UAVCAN、以太网和部分外设。给五板专用栈腾出 Flash，避免重复控制与总线驱动争用。这份目标固件按 40099 裁剪，切到普通机架不能恢复已经裁掉的模块 |
| [init/rc.board_defaults](boards/cuav/7-nano/init/rc.board_defaults) | 仅对 40099 设定舵机、电机、逻辑电平和原有 50 Hz 到 333 Hz 的定向迁移。其他明确保存的舵机频率保留 |
| [init/rc.board_mavlink](boards/cuav/7-nano/init/rc.board_mavlink) | 仅当机架为 40099 且 `SYS_HITL=1` 时设置 HIL 映射、系统号 1–5，不启动未配置的 UDP 链路 |
| [init/rc.board_sensors](boards/cuav/7-nano/init/rc.board_sensors) | 保留传感器启动和 PWM 电平应用，去除无网口镜像的网络初始化 |
| [nuttx-config/nsh/defconfig](boards/cuav/7-nano/nuttx-config/nsh/defconfig) | 启用网络 CAN、扩展 ID、CAN FD、套接字选项、接口索引和 FDCAN1/2，仲裁 1 Mbit/s、数据 2 Mbit/s，两路一致。裁剪原以太网/DHCP/TCP 等配置并保留 UDP，以容纳双路实时帧和保留的网络功能 |

### 4.1 输出通道与电平

| 接口 | 原有硬件映射 | 40099 的选择及依据 |
|---|---|---|
| M1、M2 | TIM5 CH4、CH3 | `PWM_MAIN_FUNC1/2=201/202`，两个舵机。`PWM_MAIN_TIM0=333` 对应约 3.003 ms 的周期，接近本地快环 |
| M3、M4 | TIM5 CH2、CH1 | 同一定时器组，当前机架未分配。不要在此组期待独立的 400 Hz |
| M5、M6 | TIM4 CH2、CH3 | `PWM_MAIN_TIM1=400`，周期 2.5 ms。M5 为功能 101。C0 的 M6 为第二电机 102，翼板为 0。独立计时器组允许电机和舵面采用不同更新频率 |

`PWM_LEVEL_CONT=1` 选择板载 5 V PWM **信号电平**，由已有 [pwm_voltage.cpp](boards/cuav/7-nano/pwm_voltage/pwm_voltage.cpp) 处理。信号幅度、舵机供电、中立脉宽、行程和实际频率需分别核对。`Tools/simulation/chainwing/tools/test_chainwing_pwm.py` 检查定时器映射和启动脚本的参数组合，不能替代实体测量。

### 4.2 HITL 的硬件边界

默认镜像没有 NETMAN 和 ETHMAC。板级脚本不再执行 `netman update` 或预设不存在的板载 UDP 链路。`SYS_HITL=1` 仍保留硬锁和虚拟执行器映射。不能据此假定 RSLS 有实物输出或已经能跑真板 HIL。Linux 五端回环只验证主机端协议。

恢复有线 HIL 需要单独板型或构建变体。以同版本上游 7-Nano 为参照，在 `default.px4board` 复核 `CONFIG_BOARD_ETHERNET=y` 和 `CONFIG_SYSTEMCMDS_NETMAN=y`，在 `nuttx-config/nsh/defconfig` 恢复 `CONFIG_STM32H7_ETHMAC=y`、`CONFIG_ETH0_PHY_LAN8742A=y`、`CONFIG_NETDEV_PHY_IOCTL=y`、`CONFIG_NET_ETH_PKTSIZE=1518`、`CONFIG_STM32H7_PHY_POLLING=y`、`CONFIG_STM32H7_PHYSR=31`、`CONFIG_STM32H7_PHYSR_100MBPS=0x8`、`CONFIG_STM32H7_PHYSR_SPEED=0x8`、`CONFIG_STM32H7_PHYSR_FULLDUPLEX=0x10`、`CONFIG_STM32H7_PHYSR_MODE=0x10`。根据实际网络复查 IPv4、UDP、地址分配、启动顺序、板号与各自 MAVLink 端点、PHY 接线及 Flash。须独立区分虚拟输出与物理禁止，不能删除 `hardLock()` 来取数。

`CONFIG_STM32H7_FDCAN_HPWORK=y` 将 FDCAN 回调从 LPWORK（优先级 50，1,632 B）切到 HPWORK（249，栈从 1,280 B 调到 3,072 B），LPWORK 未提权。HPWORK 仍是共享队列，需在双路满载、错误重发和日志并发下测最坏延迟、栈余量与其他驱动饥饿。

## 5. SITL 板级配置、机架启动与构建

| 位置 | 改动与理由 |
|---|---|
| [SITL 板级配置](boards/px4/sitl/default.px4board) 与两个 `airframes/CMakeLists.txt` | 将模块编入默认 SITL，两种 ROMFS 仅在模块启用时打包 40099，避免未编入控制器时暴露不可用机架 |
| [通用 40099](ROMFS/px4fmu_common/init.d/airframes/40099_chainwing_rsls) | 基于固定翼默认设置，指定 MODE 2、40 Hz 陀螺截止频率、333 Hz 速率上限、地面转向与 C0/翼板参数。关闭摇杆手势解锁，避免地面零油门满方向操作与解锁手势冲突。翼板接受 C0 请求，同时执行本板检查 |
| [POSIX 40099](ROMFS/px4fmu_common/init.d-posix/airframes/40099_chainwing_rsls) | 引用通用 40099，并为虚拟翼板明确没有独立空速传感器，防止两条启动路径各自维护一组默认值 |
| [rc.fw_apps](ROMFS/px4fmu_common/init.d/rc.fw_apps) | 对 40099 启动 RSLS，跳过标准固定翼控制、控制分配和自动调参。保留其他机架的条件分支，避免同一执行器主题出现两套控制命令 |
| [px4-rc.mavlink](ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink) | 启用隔离时，其他实例使用独立目的端口。仿真启动器另为 C0 区分测试回环 18670 → 14650 与普通手飞 18570 → 14550，减少地面站误连 |
| [顶层 CMakeLists.txt](CMakeLists.txt) | 使用可用的 Python3 解释器查找机制，并兼容旧版 CMake 和显式 `PYTHON_EXECUTABLE`，避免较新 CMake 移除旧查找模块导致配置失败 |

### 5.1 为什么单仓库有单独的配置入口

上游 `cmake/px4_git.cmake` 把子模块的 `.git` 列为生成依赖，`src/lib/version/CMakeLists.txt` 还直接检查 PX4 自己的 `.git`。只设置 `GIT_SUBMODULES_ARE_EVIL=1` 不能消除这些依赖，直接在仓库根目录调用 `git describe` 会得到发布历史，无法还原固件版本。

[configure_px4.py](Tools/simulation/chainwing/tools/configure_px4.py) 在 `-B` 下建立 `px4-source` 构建视图。飞控模块和其他业务源码链接到此目录的实际文件，可写的 NuttX 和 IDE 文件留在构建树。生成的构建元数据处理 Git 标记、子模块检查、版本头和固件包身份，Micro-CDR 与 OpticalFlow 改读本地源码。原始 PX4 文件及审阅补丁均不被写回。重新配置时若源码指纹与版本锁不同，会给版本标记加 `-dirty`。发布校验会拒绝该标记。外部模块通过 `EXTERNAL_MODULES_LOCATION` 接入。请使用 [根目录命令](README.md) 构建。

## 6. 自定义 uORB、ULog 与 HITL

[msg/CMakeLists.txt](msg/CMakeLists.txt) 将五条自定义消息纳入 PX4 代码生成。[logged_topics.cpp](src/modules/logger/logged_topics.cpp) 登记控制和 CAN 状态，积分门控、兼容诊断与校零使用可选主题。控制线程按慢拍发布诊断，日志能否采到每一拍还取决于记录器配置、订阅和丢包情况。

[接收器头文件](src/modules/mavlink/mavlink_receiver.h) 引入 `SYS_AUTOSTART` 参数，[接收实现](src/modules/mavlink/mavlink_receiver.cpp) 在 40099 的 HIL 传感器路径中跳过原有模拟电池生成，供外部 `BATTERY_STATUS` 提供 6S 电源数据。这样不会由两套电源来源抢写同一诊断量。

以下字段以 [RslsDualRateCtrl.cpp](src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.cpp) 的 `diagnostics()`、`publishTakeoffIntegral()` 和 [RslsZeroCal.cpp](src/modules/rsls_dualrate_ctrl/RslsZeroCal.cpp) 的 `publishZeroCal()` 为准。时间戳单位为微秒。标为“预留”的字段在本版发布处没有单独赋值，零初始化不能解读为测得的零误差。分段位图最低位对应 C0，随后依次是 F1、F2、R1、R2。

### 6.1 [RslsCanStatus.msg](msg/RslsCanStatus.msg) · `rsls_can_status`

各板收发状态。用于区分线路丢失、帧格式错误、重组丢弃及看门狗恢复计数。

| 字段 | 声明类型 | 本版读法 |
|---|---|---|
| `timestamp` | `uint64` | 状态发布时间 |
| `can_miss_count` | `uint32` | 看门狗连续缺失计数，完整接收后重置 |
| `can_ok_count` | `uint32` | 看门狗恢复资格期内的健康拍数，不是总收帧数 |
| `rx_drop_count` | `uint32` | 传输错误与重组丢弃之和 |
| `rx_transport_error_count` | `uint32` | 传输层格式错误、系统调用失败等 |
| `rx_reassembly_drop_count` | `uint32` | 不一致、过期或被覆盖的分片集合 |
| `rx_duplicate_count` | `uint32` | 兼容消息和整翼接收器识别的重复记录 |
| `tx_drop_count` | `uint32` | 发送打包、入队或传输失败的丢弃计数 |
| `board_id` | `uint8` | 本机板号 0–4 |
| `seq` | `uint8` | 本轮参考对应的短序号 |
| `heartbeat_mask` | `uint8` | 本机加新鲜对端的位图，31 表示五板可见 |
| `can1_lost` | `bool` | 第一条 CAN 链路失联指示 |
| `can2_lost` | `bool` | 第二条 CAN 链路失联指示 |
| `primary_failover` | `bool` | 单主路策略已切至第二路，依据通信策略与活动线路判断 |

### 6.2 [RslsCtrlStatus.msg](msg/RslsCtrlStatus.msg) · `rsls_ctrl_status`

各板控制诊断。判断实际控制状态时同时检查导航模式、解锁门控、参考有效性与看门狗。

| 字段 | 声明类型 | 本版读法 |
|---|---|---|
| `timestamp` | `uint64` | 控制状态的发布时间 |
| `timestamp_sample` | `uint64` | 触发本轮计算的角速度样本时间 |
| `exec_time_us` | `uint32` | 本次控制计算到诊断点的耗时 |
| `board_id` | `uint8` | 当前板号 |
| `nav_mode` | `uint8` | 导航状态编码，禁用 0、手动 1、本地 Acro 2、增稳 4，与架构编号独立 |
| `wd_state` | `uint8` | WatchdogV3b 状态，正常、失效或恢复 |
| `saturated` | `bool` | 本板舵面存在限幅的标志 |
| `armed` | `bool` | 通过本地执行器解锁门控的结果 |
| `outer_fade_alpha` | `float32` | 慢环控制量在失效与恢复过渡中的权重 |
| `s_aero` | `float32` | 参考消息中的气动调度倍率 |
| `s_thr` | `float32` | 兼容推力倍率字段，当前固定为 1 |
| `u_fast` | `float32[4]` | 本板局部快反馈的两个有效舵面值，数组后两项预留 |
| `u_rsls` | `float32[4]` | 本板限幅及限速后的两个舵角值，数组后两项预留 |
| `eta` | `float32[3]` | 滚转和俯仰外环积分，第三项预留 |
| `integral_innovation` | `float32[2]` | 预留，接口定义为量化前的两路积分残差 |
| `integral_hold_mask` | `uint8` | 积分保持位图，位 0 为滚转，位 1 为俯仰 |
| `yaw_ekf_rad` | `float32` | 校零处理前的本板偏航角 |
| `yaw_common_rad` | `float32` | 应用当前校零偏置后的偏航角 |
| `can_innovation_clip_count` | `uint8` | 预留，评分工具以 `not_instrumented` 标记，不给出次数 |
| `differential_scale` | `float32` | 电机差动量在剩余可用推力内的缩放比例 |
| `velocity_yaw_offset_rad` | `float32` | 预留，原定义为速度坐标的偏航偏置 |
| `velocity_frd` | `float32[3]` | 传入控制器的机体前、右、下速度向量 |
| `velocity_observation_valid` | `bool` | 前向与向下两项观测同时有效 |
| `velocity_observation_valid_mask` | `uint8` | 位 0 指示前向空速，位 2 指示重建向下速度。横向项无独立测量 |
| `schedule_airspeed_m_s` | `float32` | C0 慢滤波空速或翼板收到的调度空速 |
| `schedule_bank_rad` | `float32` | 调度使用的滚转参考角 |
| `schedule_pitch_rad` | `float32` | 调度使用的俯仰参考角 |
| `effective_throttle` | `float32` | 经指令上限缩放后的总油门需求 |
| `schedule_seq` | `uint8` | 预留。追踪当前参考请读 reference_seq |
| `reference_seq` | `uint8` | C0 最近一次发送或翼板采用的参考序号 |
| `reference_valid` | `bool` | 本地传感器有效且翼板主参考新鲜，C0 只检查本地有效性 |
| `roll_reference_rad` | `float32` | 滚转参考 |
| `pitch_reference_rad` | `float32` | 俯仰参考 |
| `common_heading_reference_rad` | `float32` | 当前参考包中 C0 的实测航向 |
| `roll_error_rad` | `float32` | 本板姿态滚转角减参考滚转角 |
| `rate_ref_body_c0` | `float32[3]` | C0 参考在机体 FRD 坐标系中的三轴角速度 |
| `yaw_heading_age_s` | `float32` | 预留，原定义为翼板接收至消费的时间 |
| `yaw_heading_rate_c0_rad_s` | `float32` | 参考中传送的 C0 偏航速率量，发送端取陀螺 z 分量 |
| `yaw_heading_extrap_rad` | `float32` | 当前实现直接记录参考中的实测航向，没有另作时延外推 |
| `yaw_relative_error_rad` | `float32` | 预留，原定义为相对偏航新息 |
| `yaw_gyro_rad_s` | `float32[3]` | 本板用于诊断的三轴陀螺角速度 |
| `heading_common_observed_rad` | `float32` | 预留，原定义为共同航向观测 |
| `heading_common_alignment_rad` | `float32` | 预留，原定义为航向对齐修正量 |
| `xin1_active` | `bool` | 现役 Xin2 控制计算当前是否有效，保留旧读数接口 |
| `xin1_tail_scale` | `float32` | 兼容量，固定为 1 |
| `xin1_exec_us` | `uint32` | 预留，实际耗时读 exec_time_us |
| `xin1_sample_age_us` | `uint32` | 控制器记录的整组采样年龄，按 3 ms 拍数换算 |
| `xin1_missed_samples` | `uint32` | 未能使用整组样本的累计次数 |

### 6.3 [RslsIntegralGateStatus.msg](msg/RslsIntegralGateStatus.msg) · `rsls_integral_gate_status`

起降与积分状态。state 用于详细状态机，takeoff_phase 用于板间参考。传感器判据主要由 C0 维护。

| 字段 | 声明类型 | 本版读法 |
|---|---|---|
| `timestamp` | `uint64` | 状态发布时间 |
| `timestamp_sample` | `uint64` | 控制样本时间 |
| `last_resume_timestamp` | `uint64` | 最近一次复飞恢复 Active 的系统时刻，未恢复时为 0 |
| `ground_altitude_m` | `float32` | 上锁静态地面气压高度基准 |
| `relative_altitude_m` | `float32` | 当前高度相对地面基准的差 |
| `true_airspeed_m_s` | `float32` | 门控使用的真空速，无效为 NaN |
| `throttle` | `float32` | 归一化的 C0 原始油门杆量，无效为 NaN |
| `debounce_s` | `float32` | 当前资格条件已连续保持的时长 |
| `resume_count` | `uint16` | 本轮解锁或最近手动复位以来的恢复次数 |
| `state` | `uint8` | 0 禁用、1 上锁、2 起飞前归零、3 空中激活、4 着陆保持、5 抬轮爬升 |
| `landing_reason` | `uint8` | 着陆触发位图，位 0 低空速，位 1 低油门 |
| `baro_valid` | `bool` | 气压源、校准代次和样本状态满足门控要求 |
| `pitot_valid` | `bool` | 皮托管输入满足有效性要求且未进入调度回退 |
| `throttle_valid` | `bool` | 油门杆输入有效、新鲜且有限 |
| `armed` | `bool` | 门控所见的解锁许可 |
| `stabilized` | `bool` | 当前是否为增稳控制 |
| `reported_landed` | `bool` | 门控收到的落地检测结果 |
| `board_id` | `uint8` | 诊断来源板号 |
| `takeoff_phase` | `uint8` | 0 禁用、1 地面滑跑、2 抬轮爬升、3 激活、4 保持 |
| `slow_history_peak` | `float32` | 预留，慢环历史峰值 |
| `slow_tail_x_peak` | `float32` | 预留，X 尾部峰值 |
| `slow_tail_u_peak` | `float32` | 预留，U 尾部峰值 |
| `motor_history_peak` | `float32` | 预留，电机历史峰值 |
| `motor_tail_peak` | `float32` | 预留，电机尾部峰值 |

### 6.4 [RslsXin1Status.msg](msg/RslsXin1Status.msg) · `rsls_xin1_status`

C0 在两种 Xin2 架构共用的诊断。保留原消息名、字段与顺序，使已有 ULog 读取器和评分脚本可以继续解析。该主题的出现不能作为 MODE 0 存在的证据。

| 字段 | 声明类型 | 本版读法 |
|---|---|---|
| `timestamp` | `uint64` | C0 发布时间 |
| `timestamp_sample` | `uint64` | 采样时间 |
| `body_down_airspeed_m_s` | `float32` | 控制输入使用的机体向下空气速度分量 |
| `true_airspeed_m_s` | `float32` | 控制路径使用的真空速 |
| `eta` | `float32[2]` | 滚转、俯仰两路外环积分 |
| `q_scale` | `float32` | 按标称空速与快滤波空速的平方比得到的限幅倍率 |
| `t2_scale` | `float32` | 兼容量，固定为 1 |
| `pitch_reference_rad` | `float32` | 俯仰参考角 |
| `runway_pitch_weight` | `float32` | 跑道俯仰参考向飞行参考过渡的权重 |
| `inner_servo_limit_mask` | `uint16` | 预留的内段舵面限制位图 |
| `sample_age_us` | `uint16` | 整组采样年龄，单位为微秒，此字段为 16 位 |
| `integral_hold_mask` | `uint8` | 积分冻结位图，位 0 滚转、位 1 俯仰 |
| `takeoff_phase` | `uint8` | C0 的起降阶段代码 |
| `active` | `bool` | 控制器本轮是否得到有效解 |
| `air_observation_valid` | `bool` | 仿真空气数据时隙读取是否成功，不代表所有来源的空速均失效或均有效 |
| `slow_tick` | `bool` | 该诊断由慢拍路径发布 |
| `fy_norm` | `float32` | 经滤波并按动压归一化的横向比力量 |
| `q_slow` | `float32` | 由慢滤波空速计算的动压 |
| `du_sat_max` | `float32` | 本板最大舵面限幅前后差值 |
| `sat_mask` | `uint16` | 本板舵面对应的饱和位图 |
| `airmode_lift` | `float32` | 为保留差动余量增加的公共推力 |
| `decoder_wg` | `float32` | 关节解码器采用的重力校正权重，反映最弱观测几何 |
| `est_bus_current` | `float32` | 当前采用的母线电流，来源可能为电池消息或仿真功率通道 |
| `ground_mode` | `bool` | 已解锁并处于地面逻辑 |
| `air_idle_active` | `bool` | 空中最低油门约束是否起作用 |
| `sw_gnd_lock` | `bool` | 当前地面锁状态，含辅助开关或软件锁 |
| `pitot_fallback` | `bool` | 空速输入无效或停滞时使用调度回退 |
| `can_fault_mask` | `uint8` | 位 0、1 分别表示两路失联，位 2 指示主路已切换 |
| `recovery_weight` | `float32` | 预留，恢复权重请读控制主题 outer_fade_alpha |
| `ground_diag_valid` | `bool` | SITL 地面相对速率诊断是否完整 |
| `ground_rate` | `float32[4]` | SITL 四块翼板地面前摆相对角速率，按 F1、F2、R1、R2 排列 |
| `ground_angle` | `float32[4]` | SITL 四块翼板地面前摆角估计 |
| `ground_scale` | `float32[4]` | SITL 四块翼板推力约束倍率 |
| `slow_servo_deg` | `float32[10]` | SITL 按 C0、F1、F2、R1、R2 顺序报告十个慢环舵角基值，不能当作十路实测舵位 |

### 6.5 [RslsZeroCalStatus.msg](msg/RslsZeroCalStatus.msg) · `rsls_zero_cal_status`

校零已启用或已有有效配置等条件下发布。C0 报告协调器状态，翼板报告本地进度。应组合检查保存和应用阶段。

| 字段 | 声明类型 | 本版读法 |
|---|---|---|
| `timestamp` | `uint64` | 校零状态发布时间 |
| `timestamp_sample` | `uint64` | 对应角速度样本时间 |
| `raw_attitude_deg` | `float32[3]` | 偏置校正前的滚转、俯仰、偏航，单位为度 |
| `effective_attitude_deg` | `float32[3]` | 应用偏置后的三轴角度 |
| `offset_deg` | `float32[3]` | 当前使用的三个零位偏置 |
| `switch_pwm` | `uint16` | 原始开关 PWM 值 |
| `board` | `uint8` | 本板编号 |
| `state` | `uint8` | 校零协调器或本地处理阶段 |
| `sequence` | `uint8` | 校零事务序号，区分不同轮次 |
| `failure` | `uint8` | 本次失败原因编码，定义见 core/ZeroCal.hpp |
| `switch_position` | `uint8` | 含迟滞的开关判定，未知、低、高 |
| `online_mask` | `uint8` | 当前可见的板 |
| `disarmed_mask` | `uint8` | 已确认上锁的板 |
| `static_mask` | `uint8` | 达到静止条件的板 |
| `staged_mask` | `uint8` | 已形成候选偏置的板 |
| `saved_mask` | `uint8` | 报告保存完成的板 |
| `applied_mask` | `uint8` | 报告已应用偏置的板 |
| `local_report` | `uint8` | 本板在校零协议中的回执码 |
| `cal_valid` | `bool` | 本板校准偏置是否有效 |
| `worker_busy` | `bool` | 低优先级存储任务是否忙 |
| `local_persisted` | `bool` | 本地偏置已保存待生效或已有有效值 |
| `rollback_failed` | `bool` | 写入失败后未能成功回滚，需要单独检查参数存储 |

## 7. 逐文件差异索引

路径相对 PX4 根目录，按上游差异顺序排列。计数仅包含固件差异，合计新增文件 62 个、修改文件 31 个。行数由当前带批注补丁的 `git apply --numstat` 统计，含自动导出的矩阵头。点击路径可直接打开实际文件。

| 路径 | 性质 | 增行 | 删行 | 改动及原因 |
|---|---|---:|---:|---|
| [`CMakeLists.txt`](CMakeLists.txt) | 修改 | +13 | −2 | 改用新版 Python3 解释器查找并保留显式覆盖，使新旧 CMake 都能启动 PX4 代码生成。 |
| [`ROMFS/px4fmu_common/init.d-posix/airframes/40099_chainwing_rsls`](ROMFS/px4fmu_common/init.d-posix/airframes/40099_chainwing_rsls) | 新增 | +16 | −0 | 让 POSIX 机架调用通用 40099，并关掉虚拟翼板的空速计要求，符合五板传感器布局。 |
| [`ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt`](ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt) | 修改 | +5 | −0 | 为 POSIX 按 RSLS 编译开关收录机架，避免不存在控制模块的构建暴露该入口。 |
| [`ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink`](ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink) | 修改 | +6 | −1 | 按隔离标志分离其他 PX4 实例的 GCS 目标端口，减少五板遥测串入同一操纵链。 |
| [`ROMFS/px4fmu_common/init.d/airframes/40099_chainwing_rsls`](ROMFS/px4fmu_common/init.d/airframes/40099_chainwing_rsls) | 新增 | +41 | −0 | 区分中心和无本地 RC 翼板，统一 40° 参考、60° 故障阈值与低速转向边界。 |
| [`ROMFS/px4fmu_common/init.d/airframes/CMakeLists.txt`](ROMFS/px4fmu_common/init.d/airframes/CMakeLists.txt) | 修改 | +5 | −0 | 条件打包通用 40099，供 NuttX 直接使用以及 POSIX 启动脚本引用。 |
| [`ROMFS/px4fmu_common/init.d/rc.fw_apps`](ROMFS/px4fmu_common/init.d/rc.fw_apps) | 修改 | +15 | −12 | 仅对 40099 选择 RSLS 并跳过标准分配与调参，防止对执行器的重复控制。 |
| [`boards/cuav/7-nano/default.px4board`](boards/cuav/7-nano/default.px4board) | 修改 | +16 | −25 | 选择 RSLS、模拟 PWM 并裁去闲置通用控制链和外设，释放 Flash 及总线资源。 |
| [`boards/cuav/7-nano/init/rc.board_defaults`](boards/cuav/7-nano/init/rc.board_defaults) | 修改 | +28 | −8 | 为机架配置 PWM 组频率、电平和功能，仅迁移旧 50 Hz，避免覆盖其他已保存频率。 |
| [`boards/cuav/7-nano/init/rc.board_mavlink`](boards/cuav/7-nano/init/rc.board_mavlink) | 新增 | +28 | −0 | 保留按板区分的 HIL 标识与虚拟映射，移除默认镜像不可用的以太网入口。 |
| [`boards/cuav/7-nano/init/rc.board_sensors`](boards/cuav/7-nano/init/rc.board_sensors) | 修改 | +1 | −1 | 移除未编入的网络工具调用，保留传感器和 PWM 电平初始化。 |
| [`boards/cuav/7-nano/nuttx-config/nsh/defconfig`](boards/cuav/7-nano/nuttx-config/nsh/defconfig) | 修改 | +21 | −21 | 启用双 FDCAN 和扩展帧，将驱动回调移到 3,072 B 的 HPWORK，减少低优先级拥塞。 |
| [`boards/px4/sitl/default.px4board`](boards/px4/sitl/default.px4board) | 修改 | +2 | −0 | 使默认的 PX4 SITL 也能启动 RSLS，用同一模块对照板端和仿真。 |
| [`msg/CMakeLists.txt`](msg/CMakeLists.txt) | 修改 | +6 | −0 | 加入五条消息的生成清单，使 uORB 头文件和日志类型随固件共同编译。 |
| [`msg/RslsCanStatus.msg`](msg/RslsCanStatus.msg) | 新增 | +16 | −0 | 分列收发错误、重组、重复、心跳与失联，便于定位两路通信问题。 |
| [`msg/RslsCtrlStatus.msg`](msg/RslsCtrlStatus.msg) | 新增 | +53 | −0 | 将调度、参考、快慢输出、保护状态和执行时间对齐到采样点，支持跨板追踪。 |
| [`msg/RslsIntegralGateStatus.msg`](msg/RslsIntegralGateStatus.msg) | 新增 | +25 | −0 | 记录积分门控阶段、气压与空速资格、计时和复飞，使误触发可以重放。 |
| [`msg/RslsXin1Status.msg`](msg/RslsXin1Status.msg) | 新增 | +38 | −0 | 保持既有 ULog 接口并承载 Xin2 的空速、积分、推力及地面诊断，避免旧工具断链。 |
| [`msg/RslsZeroCalStatus.msg`](msg/RslsZeroCalStatus.msg) | 新增 | +24 | −0 | 记录校零前后姿态、保存和回滚掩码，区分采样失败与多板提交失败。 |
| [`platforms/common/include/px4_platform_common/px4_work_queue/WorkQueueManager.hpp`](platforms/common/include/px4_platform_common/px4_work_queue/WorkQueueManager.hpp) | 修改 | +2 | −0 | 定义与 rate_ctrl 同优先级的专用队列，为五板计算留独立的 8 KiB 栈。 |
| [`src/modules/airspeed_selector/AirspeedIndex.hpp`](src/modules/airspeed_selector/AirspeedIndex.hpp) | 新增 | +10 | −0 | 统一实传感器索引、数量和容量判定，供飞控及边界测试复用。 |
| [`src/modules/airspeed_selector/airspeed_selector_main.cpp`](src/modules/airspeed_selector/airspeed_selector_main.cpp) | 修改 | +15 | −5 | 保护旧、新索引的数组读取，未选物理传感器时把滤波诊断显式置为无效。 |
| [`src/modules/ekf2/EKF/aid_sources/fake_pos_control.cpp`](src/modules/ekf2/EKF/aid_sources/fake_pos_control.cpp) | 修改 | +9 | −3 | 阻断不可信静止标志带来的强伪位置约束，并标记其观测来源以便限制修正范围。 |
| [`src/modules/ekf2/EKF/aid_sources/gravity/gravity_fusion.cpp`](src/modules/ekf2/EKF/aid_sources/gravity/gravity_fusion.cpp) | 修改 | +13 | −1 | 同时检查上锁、静止、地面、新鲜窗口和融合许可，降低机动加速度误校正倾角的风险。 |
| [`src/modules/ekf2/EKF/aid_sources/range_finder/range_height_fusion.cpp`](src/modules/ekf2/EKF/aid_sources/range_finder/range_height_fusion.cpp) | 修改 | +2 | −1 | 向通用测量更新传递是否修正高度，分开处理测距高度辅助与地形更新。 |
| [`src/modules/ekf2/EKF/common.h`](src/modules/ekf2/EKF/common.h) | 修改 | +12 | −0 | 定义三位姿态保护掩码和兼容参数，使不同估计实例有明确的独立配置。 |
| [`src/modules/ekf2/EKF/control.cpp`](src/modules/ekf2/EKF/control.cpp) | 修改 | +13 | −4 | 解锁且保护位启用时复位零速度和静态陀螺更新，阻断延迟静止标志。 |
| [`src/modules/ekf2/EKF/ekf.h`](src/modules/ekf2/EKF/ekf.h) | 修改 | +30 | −4 | 集中封装保护条件，并向更新接口传递观测种类与状态修正范围。 |
| [`src/modules/ekf2/EKF/ekf_helper.cpp`](src/modules/ekf2/EKF/ekf_helper.cpp) | 修改 | +55 | −16 | 在协方差更新前投影增益，限制高度和伪位置修正，避免改写姿态与 IMU 偏置。 |
| [`src/modules/ekf2/EKF/estimator_interface.h`](src/modules/ekf2/EKF/estimator_interface.h) | 修改 | +22 | −0 | 把最新解锁状态与带起止时间的地面窗口单独送入 EKF，防止融合时钟滞后。 |
| [`src/modules/ekf2/EKF2.cpp`](src/modules/ekf2/EKF2.cpp) | 修改 | +43 | −5 | 绑定参数、构造双时间戳许可窗口，GNSS 禁用时跳过送样，保持估计配置与数据源一致。 |
| [`src/modules/ekf2/EKF2.hpp`](src/modules/ekf2/EKF2.hpp) | 修改 | +5 | −0 | 声明三个增量参数的绑定，确保 EKF2 更新时能读入保护位与兼容开关。 |
| [`src/modules/ekf2/module.yaml`](src/modules/ekf2/module.yaml) | 修改 | +30 | −0 | 描述 ATT_LOCK 的位含义与旧高度隔离参数，使用户能够区分默认行为和板级覆盖。 |
| [`src/modules/ekf2/params_gravity.yaml`](src/modules/ekf2/params_gravity.yaml) | 修改 | +12 | −0 | 提供独立地面重力融合开关，为旧参数集保留原有语义。 |
| [`src/modules/ekf2/test/CMakeLists.txt`](src/modules/ekf2/test/CMakeLists.txt) | 修改 | +2 | −0 | 将姿态隔离回归接入 PX4 的 GTest 目标，以复核融合算法的内部状态。 |
| [`src/modules/ekf2/test/test_EKF_height_attitude_isolation.cpp`](src/modules/ekf2/test/test_EKF_height_attitude_isolation.cpp) | 新增 | +383 | −0 | 构造高度、静止、伪位置和时窗边界用例，检查状态修正与协方差一致性。 |
| [`src/modules/logger/logged_topics.cpp`](src/modules/logger/logged_topics.cpp) | 修改 | +7 | −0 | 收录两条常用状态和三条可选状态，便于联合复核总线、控制、门控与校零。 |
| [`src/modules/mavlink/mavlink_receiver.cpp`](src/modules/mavlink/mavlink_receiver.cpp) | 修改 | +3 | −2 | 在 40099 的 HIL 路径停发合成电池，避免与外部 6S 电源遥测竞争。 |
| [`src/modules/mavlink/mavlink_receiver.h`](src/modules/mavlink/mavlink_receiver.h) | 修改 | +3 | −1 | 接入 SYS_AUTOSTART 参数，将 HIL 电池处理限制在指定机架。 |
| [`src/modules/rsls_dualrate_ctrl/CMakeLists.txt`](src/modules/rsls_dualrate_ctrl/CMakeLists.txt) | 新增 | +87 | −0 | 按平台选择真实或仿真传输，保留 ARM 栈报告，注册含 v3 的 22 项 Host 回归。 |
| [`src/modules/rsls_dualrate_ctrl/Kconfig`](src/modules/rsls_dualrate_ctrl/Kconfig) | 新增 | +4 | −0 | 为各板提供编译开关，让配置系统识别新模块。 |
| [`src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.cpp`](src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.cpp) | 新增 | +1531 | −0 | 在专用队列内处理原生预检、普通解锁与拒绝位图，贯通坡度、空中桨效、地面速率和五板动力共识。 |
| [`src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.hpp`](src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.hpp) | 新增 | +260 | −0 | 将工作区、注册状态及含事件数组的应答驻实例，避免挤占工作栈。 |
| [`src/modules/rsls_dualrate_ctrl/RslsZeroCal.cpp`](src/modules/rsls_dualrate_ctrl/RslsZeroCal.cpp) | 新增 | +475 | −0 | 把遥控校零、全板安全回执和本地应用动作接入模块，避免在未确认上锁时更新偏置。 |
| [`src/modules/rsls_dualrate_ctrl/ZeroCalStorage.cpp`](src/modules/rsls_dualrate_ctrl/ZeroCalStorage.cpp) | 新增 | +150 | −0 | 在低优先级任务中复查截止时间并持久化偏置，写入失败时回滚，降低对控制线程的阻塞。 |
| [`src/modules/rsls_dualrate_ctrl/ZeroCalStorage.hpp`](src/modules/rsls_dualrate_ctrl/ZeroCalStorage.hpp) | 新增 | +68 | −0 | 定义带序号的保存请求、结果与忙标志，让调用者能识别过期或并发写入。 |
| [`src/modules/rsls_dualrate_ctrl/can/BoardPackets.hpp`](src/modules/rsls_dualrate_ctrl/can/BoardPackets.hpp) | 新增 | +111 | −0 | 把参考、命令、兼容字段和新息组装为固定长度的 FD 记录，限制每个时隙的帧数。 |
| [`src/modules/rsls_dualrate_ctrl/can/CanProtocol.hpp`](src/modules/rsls_dualrate_ctrl/can/CanProtocol.hpp) | 新增 | +376 | −0 | 集中规定板号、位布局、量化、序号、校验和总线预算，避免两种平台自行解释协议。 |
| [`src/modules/rsls_dualrate_ctrl/can/DualCanTransport.hpp`](src/modules/rsls_dualrate_ctrl/can/DualCanTransport.hpp) | 新增 | +48 | −0 | 统一生产路由与主机断言，以连续副路有效进展处理主路从未可用的冷启动。 |
| [`src/modules/rsls_dualrate_ctrl/can/FullSpanCan.cpp`](src/modules/rsls_dualrate_ctrl/can/FullSpanCan.cpp) | 新增 | +129 | −0 | 按来源和时隙合并参考、重力、陀螺与新息，拒收错板、乱序与重复内容。 |
| [`src/modules/rsls_dualrate_ctrl/can/FullSpanCan.hpp`](src/modules/rsls_dualrate_ctrl/can/FullSpanCan.hpp) | 新增 | +244 | −0 | 用既有参考帧的高两位标识架构，保留原有动力许可、校零字段和帧长度。 |
| [`src/modules/rsls_dualrate_ctrl/can/ICanTransport.hpp`](src/modules/rsls_dualrate_ctrl/can/ICanTransport.hpp) | 新增 | +50 | −0 | 给硬件与主机传输提供共同的收发和描述符接口，隔离平台差异。 |
| [`src/modules/rsls_dualrate_ctrl/can/PeerLinkMonitor.hpp`](src/modules/rsls_dualrate_ctrl/can/PeerLinkMonitor.hpp) | 新增 | +39 | −0 | 把新鲜消息汇总为五板位图和对端失效标志，供闭环许可与保护逻辑判断。 |
| [`src/modules/rsls_dualrate_ctrl/can/Reassembly.cpp`](src/modules/rsls_dualrate_ctrl/can/Reassembly.cpp) | 新增 | +85 | −0 | 检查分片超时、序号和一致性，在收齐后再提交，避免混用不同周期的数据。 |
| [`src/modules/rsls_dualrate_ctrl/can/Reassembly.hpp`](src/modules/rsls_dualrate_ctrl/can/Reassembly.hpp) | 新增 | +172 | −0 | 定义每板接收记录、链路时间和完整集合快照，使控制线程取得一致的数据视图。 |
| [`src/modules/rsls_dualrate_ctrl/can/SocketCanTransport.cpp`](src/modules/rsls_dualrate_ctrl/can/SocketCanTransport.cpp) | 新增 | +106 | −0 | 将扩展 ID、长度和 CAN FD 读写映射到两路实板套接字，隔离底层传输细节。 |
| [`src/modules/rsls_dualrate_ctrl/can/TxWake.hpp`](src/modules/rsls_dualrate_ctrl/can/TxWake.hpp) | 新增 | +52 | −0 | 用非阻塞 eventfd 唤醒 Linux 发送线程，减少仅靠定期轮询带来的等待。 |
| [`src/modules/rsls_dualrate_ctrl/can/UdpMulticastCanTransport.cpp`](src/modules/rsls_dualrate_ctrl/can/UdpMulticastCanTransport.cpp) | 新增 | +105 | −0 | 通过本地多播承载两路 CAN FD 数据，让无 CAN 硬件的五个 SITL 实例共用接收逻辑。 |
| [`src/modules/rsls_dualrate_ctrl/core/AirBaroVelocity.hpp`](src/modules/rsls_dualrate_ctrl/core/AirBaroVelocity.hpp) | 新增 | +107 | −0 | 组合空速、气压变化与姿态，分别标明机体速度通道的可信度，避免使用无效观测。 |
| [`src/modules/rsls_dualrate_ctrl/core/ControlGuard.hpp`](src/modules/rsls_dualrate_ctrl/core/ControlGuard.hpp) | 新增 | +142 | −0 | 统一控制权限、慢舵和电机时效、参数修正、滑翔混合与独立超时判断。 |
| [`src/modules/rsls_dualrate_ctrl/core/ControlUtils.hpp`](src/modules/rsls_dualrate_ctrl/core/ControlUtils.hpp) | 新增 | +29 | −0 | 统一时间和角度单位、摇杆归一化与有限值保护，防止非法油门进入执行器计算。 |
| [`src/modules/rsls_dualrate_ctrl/core/FlightLogic.cpp`](src/modules/rsls_dualrate_ctrl/core/FlightLogic.cpp) | 新增 | +521 | −0 | 在原有 FIR、调度和限幅外处理低占空比推力反向、地面速率阻尼与松杆制动。 |
| [`src/modules/rsls_dualrate_ctrl/core/FlightLogic.hpp`](src/modules/rsls_dualrate_ctrl/core/FlightLogic.hpp) | 新增 | +175 | −0 | 传递桨效、偏航速率和接地许可，为外环积分保留坡度裕量。 |
| [`src/modules/rsls_dualrate_ctrl/core/FollowerGuard.hpp`](src/modules/rsls_dualrate_ctrl/core/FollowerGuard.hpp) | 新增 | +53 | −0 | 在同一预检中核验翼板身份、传感器、双帧、独立否决和上锁沿，避免失联后自行重启。 |
| [`src/modules/rsls_dualrate_ctrl/core/Platform.hpp`](src/modules/rsls_dualrate_ctrl/core/Platform.hpp) | 新增 | +82 | −0 | 提供固定容量数组与数学兼容层，适配 NuttX 的精简 C++ 环境并保持主机可测。 |
| [`src/modules/rsls_dualrate_ctrl/core/SimSlowSlot.hpp`](src/modules/rsls_dualrate_ctrl/core/SimSlowSlot.hpp) | 新增 | +29 | −0 | 按架构周期接受真实采样，在仿真错过标称首拍时仍避免重复慢计算。 |
| [`src/modules/rsls_dualrate_ctrl/core/TakeoffIntegralGate.cpp`](src/modules/rsls_dualrate_ctrl/core/TakeoffIntegralGate.cpp) | 新增 | +252 | −0 | 以实际时间和多源资格管理滑跑、爬升、空中、着陆与复飞，避免低速积分累积。 |
| [`src/modules/rsls_dualrate_ctrl/core/TakeoffIntegralGate.hpp`](src/modules/rsls_dualrate_ctrl/core/TakeoffIntegralGate.hpp) | 新增 | +116 | −0 | 分开内部状态和板间阶段，约定高度、空速、油门、锁定及计时输入。 |
| [`src/modules/rsls_dualrate_ctrl/core/Xin1Control.cpp`](src/modules/rsls_dualrate_ctrl/core/Xin1Control.cpp) | 新增 | +249 | −0 | 以重力及角速率解码相邻段，矩阵改用引用和输出参数，避免深调用额外副本。 |
| [`src/modules/rsls_dualrate_ctrl/core/Xin1Control.hpp`](src/modules/rsls_dualrate_ctrl/core/Xin1Control.hpp) | 新增 | +70 | −0 | 保留两种模式共用的几何、测量与解码接口，使已有调用方继续使用同一类型。 |
| [`src/modules/rsls_dualrate_ctrl/core/Xin1SitlBus.cpp`](src/modules/rsls_dualrate_ctrl/core/Xin1SitlBus.cpp) | 新增 | +171 | −0 | 用共享内存和原子序号在同一时隙交换样本，拒绝跨拍或写入未完成的数据。 |
| [`src/modules/rsls_dualrate_ctrl/core/Xin1SitlBus.hpp`](src/modules/rsls_dualrate_ctrl/core/Xin1SitlBus.hpp) | 新增 | +31 | −0 | 规定仿真样本、空速与电源通道接口，避免仿真特有依赖进入硬件传输。 |
| [`src/modules/rsls_dualrate_ctrl/core/ZeroCal.hpp`](src/modules/rsls_dualrate_ctrl/core/ZeroCal.hpp) | 新增 | +326 | −0 | 协调五板校零交易，偏航仅作诊断，保留滚俯否决及保存失败回滚。 |
| [`src/modules/rsls_dualrate_ctrl/core/ZeroCalWire.hpp`](src/modules/rsls_dualrate_ctrl/core/ZeroCalWire.hpp) | 新增 | +133 | −0 | 定义校零事务序号、握手、命令和回执载荷，让各板能核对同一次提交。 |
| [`src/modules/rsls_dualrate_ctrl/core/data_profiles/ProfileNewRearWing.hpp`](src/modules/rsls_dualrate_ctrl/core/data_profiles/ProfileNewRearWing.hpp) | 新增 | +2752 | −0 | 固定新后翼的配平、几何、尺度和 X/U/D 系数，使固件与 MATLAB 基准采用同一数据。 |
| [`src/modules/rsls_dualrate_ctrl/core/data_profiles/RslsCommonConfig.hpp`](src/modules/rsls_dualrate_ctrl/core/data_profiles/RslsCommonConfig.hpp) | 新增 | +55 | −0 | 统一合法架构、周期比、端口及观测列映射，防止非法值截断和板序误用。 |
| [`src/modules/rsls_dualrate_ctrl/core/ref_generator.cpp`](src/modules/rsls_dualrate_ctrl/core/ref_generator.cpp) | 新增 | +76 | −0 | 整形前后约束滚角，保留小杆灵敏度、起飞过渡和协调转弯前馈。 |
| [`src/modules/rsls_dualrate_ctrl/core/rsls_core.cpp`](src/modules/rsls_dualrate_ctrl/core/rsls_core.cpp) | 新增 | +34 | −0 | 提供配平值和分板局部反馈，让各段直接使用自身陀螺响应。 |
| [`src/modules/rsls_dualrate_ctrl/core/rsls_core.hpp`](src/modules/rsls_dualrate_ctrl/core/rsls_core.hpp) | 新增 | +133 | −0 | 声明传感器、操纵、参考及看门狗接口，使快慢任务共享明确的数据结构。 |
| [`src/modules/rsls_dualrate_ctrl/core/watchdog_v3b.cpp`](src/modules/rsls_dualrate_ctrl/core/watchdog_v3b.cpp) | 新增 | +77 | −0 | 按真实时间累计故障并控制退出和恢复权重，使两种慢周期保持等效的保护时长。 |
| [`src/modules/rsls_dualrate_ctrl/module.yaml`](src/modules/rsls_dualrate_ctrl/module.yaml) | 新增 | +28 | −0 | 按板号向配置工具描述舵机和电机数量，避免把翼板当作双电机中心板。 |
| [`src/modules/rsls_dualrate_ctrl/rsls_dualrate_ctrl_params.c`](src/modules/rsls_dualrate_ctrl/rsls_dualrate_ctrl_params.c) | 新增 | +588 | −0 | 定义 64 个参数，含可审计的桨效系数、坡度上限和地面偏航速率。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_architecture.cpp`](src/modules/rsls_dualrate_ctrl/test/test_architecture.cpp) | 新增 | +94 | −0 | 检查非法模式回退、合法切换、快慢拍比和输入边界，防止旧架构重新进入。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_canfd.cpp`](src/modules/rsls_dualrate_ctrl/test/test_canfd.cpp) | 新增 | +171 | −0 | 分开验证 FD 编解码、时钟与 UDP 回环，便于区分载荷、时序和传输错误。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_flight_logic.cpp`](src/modules/rsls_dualrate_ctrl/test/test_flight_logic.cpp) | 新增 | +289 | −0 | 验证长力臂优先与前摆限幅，保持原有空中跟踪和失联约束。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_full_span.cpp`](src/modules/rsls_dualrate_ctrl/test/test_full_span.cpp) | 新增 | +102 | −0 | 核验 C0 架构位、成对帧和非中心源拒绝，以及量化与重复接收。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_hardening.cpp`](src/modules/rsls_dualrate_ctrl/test/test_hardening.cpp) | 新增 | +198 | −0 | 用九项无硬件测试锁定权限、时序、恢复、输入边界和实例隔离。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_hold.cpp`](src/modules/rsls_dualrate_ctrl/test/test_hold.cpp) | 新增 | +260 | −0 | 回放入场、低速、误触发和复飞条件，检验连续计时与积分保持。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_v3.cpp`](src/modules/rsls_dualrate_ctrl/test/test_v3.cpp) | 新增 | +168 | −0 | 用四组独立单测锁定原生跟随、低油门限速与制动、坡度余量、正斜率预算。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_zero_cal.cpp`](src/modules/rsls_dualrate_ctrl/test/test_zero_cal.cpp) | 新增 | +292 | −0 | 验证开关、静止采样和跨板校零状态机，阻止不完整或超时事务生效。 |
| [`src/modules/rsls_dualrate_ctrl/test/test_zero_cal_wire.cpp`](src/modules/rsls_dualrate_ctrl/test/test_zero_cal_wire.cpp) | 新增 | +96 | −0 | 验证校零命令与回执的编码和解码，防止与飞行字段混淆。 |
| [`src/modules/simulation/gz_bridge/GZBridge.cpp`](src/modules/simulation/gz_bridge/GZBridge.cpp) | 修改 | +142 | −11 | 按分段订阅传感器并直送执行器，加入时钟对齐和气压、空速故障注入以复核五板闭环接口。 |
| [`src/modules/simulation/gz_bridge/GZBridge.hpp`](src/modules/simulation/gz_bridge/GZBridge.hpp) | 修改 | +26 | −0 | 增加 Chainwing 专属的回调、样本与故障状态，避免不同实例混用桥接状态。 |
