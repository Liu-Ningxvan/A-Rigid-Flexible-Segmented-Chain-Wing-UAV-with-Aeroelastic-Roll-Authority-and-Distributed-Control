# Xin2 五板工程手册

> v2 实板未获放行。五板须同版。`RSLS_THR_MAX=0` 不再锁舵。`RSLS_GND_PIVOT` 默认关闭，CH6/CH7 仅为隔离地面试验的校零和转向开关分配。实板急停、撤销、舵向和失信号保护须分开验证。 详见[当前权限与硬件边界](../../CHAINWING_MODIFICATIONS.md)。

本页命令及仿真资源路径以 [Tools/simulation/chainwing](../../Tools/simulation/chainwing/) 为基准。可从仓库根目录执行 `cd Tools/simulation/chainwing`。飞控路径以 [PX4 根目录](../../) 为基准。

本工程在同一套 2 kg 载荷、15 m/s 标称空速的飞机模型上运行两种控制架构。要验证代码和数据能否复现，先按 [README](../../Tools/simulation/chainwing/README.md) 安装依赖。一次克隆已包含 [PX4 v1.16.0 定制源码](../../) 和 [全部 85 项改动原因](../../CHAINWING_MODIFICATIONS.md)。在仿真工具目录执行 `bash tools/build_xin1.sh` 完成仿真构建，单独检查控制器或 PWM 源码时可以跳过编译完整固件。

## 架构与板号

| 参数值 | 控制分工 | 快环 | 慢环 | 每个慢拍对应的快拍 |
|---|---|---:|---:|---:|
| 2，默认 | 分布式，五板交换新息 | 3 ms | 6 ms | 2 |
| 1 | 集中式，中央板计算全局慢环 | 3 ms | 15 ms | 5 |

`RSLS_BOARD_ID` 按 0 至 4 依次对应 C0、F1、F2、R1、R2。测量排序为 F2、F1、C0、R1、R2，不能直接拿板号作为测量列号。五板使用相同架构。建议结束一轮仿真后，通过对应入口重启全组。运行期间改参数，必须收到新鲜的上锁状态才应用。控制器切换会重置历史响应、外环积分和慢拍相位。

参数元数据只提供 1 和 2。遇到 0、负数、越界整数或可截断成 1 的 257，固件会告警并采用 2。`param show` 反映参数存储值，`rsls_dualrate_ctrl status` 反映实际控制架构。命令行显式指定非法 `--mode` 会被拒绝。`RSLS_CAN_MODE=0` 是双通道镜像设置，与控制架构相互独立。

## 从开机到检查

完成 SITL 与 Gazebo 构建后在仿真工具目录执行。第一个命令运行两次上锁冒烟并自动清理。第二个命令演示持续运行的五板仿真，按 Ctrl+C 停止。

```bash
python3 tools/smoke_xin2.py --seconds 3
./scripts/run_xin2_mode2.sh --speed 0.8
```

启动脚本默认把测试机 C0 限定在回环 UDP 18670 → 14650。`./scripts/run_xin2_mode1.sh` 使用相同的隔离方式。GUI 手飞请使用下列入口，默认 C0 端口为 18570 → 14550。WSL2 使用自动识别的网关地址，网络拓扑不同时可用 `--qgc-ip` 指定本机 QGC 所在的 IPv4 地址。

```bash
./run_chainwing_handflight.sh --mode 2 --gui
# 在同一工程的第二个终端执行
./run_chainwing_handflight.sh --status
python3 tools/sim_switch.py status
```

看到五个相同的 MODE 值、CAN 掩码 31、起飞阶段 GroundRoll 后，再分开核实传感器、零位和上锁状态。掩码 31 只说明五板心跳齐全，不能代替零位校验。首次启动显示零位 0/5 可以与心跳 5/5 同时出现。

需要在仿真中校零时，先保持飞机静止、上锁、油门归零，确认当前会话属于本工程。然后运行 `python3 tools/sim_switch.py zero`。该命令仅发送 C0 通道 6 的低、高、低脉冲，固件仍负责资格判断。用状态命令确认五板实际应用结果。显式指定了启动目录时，状态和校零命令都可以追加 `--run 目录`。脚本会拒绝失效的会话和不匹配的程序路径。

## 地面与飞行边界

- `scripts/launch.sh` 先设 `RSLS_THR_CMD_MAX=0.20`，再加载通用参数。`scripts/faithful-params.sh` 中的 1.0 仅在变量未设置时生效。测试夹具专用变量 `XIN0_TEST_THR_CAP` 保持优先，取值检查为有限且在 0 到 1 之间。默认保护覆盖整次会话，包括延迟空投。`RSLS_THR_MAX` 另行限制电机输出。零油门转向一旦得到专门许可，机架 40099 的 `RSLS_GND_MAX` 允许单侧最高 0.32。零杆量不等于停桨，不能用软件地面锁代替急停。
- `--air-spawn` 只准备空中初值。飞机仍在跑道，GUI 仪表板要先通过五板健康、对准、位置、姿态、解锁、低油门和稳定时间检查。无头冒烟不释放模型。
- [起降门控和 Hold](XIN2_HOLD_LOGIC_REPORT.md)、ZeroCal、WatchdogV3b、地面锁和舵面限幅仍参与运行。测试脚本不会替代 Commander 的解锁检查。
- 仿真慢拍由相应架构决定。实板 CAN 总线负载、时延、PWM 波形和机械安装需要另外验收。[PWM 核对](XIN2_PWM333_REPORT.md) 和 [CAN 说明](XIN2_MODE2_6MS_CANFD_REPORT.md) 列出检查范围。

## 文件定位

| 内容 | 位置 |
|---|---|
| 运行身份、模型与程序哈希、端口、速度、参数覆盖 | `runs/<本次目录>/session.json` |
| 100 列常规真值、包线、轮胎和擦地 | `xin0_truth.csv`、`envelope.csv`、`wheel_contacts.csv`、`scrapes.csv` |
| 板端记录 | `board0` 至 `board4` 下的 `px4.log` 和 `log/` |
| 仿真侧手飞遥测 | `modules-sim/src/rsls_manual_tools/` |
| 实时工具 | `external_deps/scripts/`、`external_deps/ground_takeoff_sim/record_contacts.py` |
| 整机及控制器数据 | [数据替换说明](DATA_SWAP_README.md) |

`Xin1Control` 保存共用的 YawFreeDecoder，`Xin1SitlBus` 保存采样总线，`rsls_xin1_status` 保留日志兼容性。`xin0` 命名用于现役的 18 自由度模型、插件、SDF 和真值路径。保留这些名称可让现有数据读取工具继续工作。

[验证记录与历史边界](XIN2_GAZEBO_ACCEPTANCE_REPORT.md) 单独说明哪些场景在本轮实际执行。
