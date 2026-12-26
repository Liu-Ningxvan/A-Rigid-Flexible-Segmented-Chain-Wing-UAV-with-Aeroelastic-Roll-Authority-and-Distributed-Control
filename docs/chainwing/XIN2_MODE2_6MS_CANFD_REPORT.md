# Xin2 双架构时钟与 CAN FD 核对

> v2 须使用同版五板。`MotorReady=4` 与 `MotorPermit=32` 分别是观测健康位和参考标志位，地面先收齐四翼 24 ms 内的有效回执再给动力。主路从未可用时，模式 1 路由在等待 100 ms 且副路连续有三次有效进展后切换。此处的路由设置与控制架构独立。 详见[当前权限与硬件边界](../../CHAINWING_MODIFICATIONS.md)。

本页命令及仿真资源路径以 [Tools/simulation/chainwing](../../Tools/simulation/chainwing/) 为基准。可从仓库根目录执行 `cd Tools/simulation/chainwing`。飞控路径以 [PX4 根目录](../../) 为基准。

| 项目 | MODE 1 | MODE 2 |
|---|---:|---:|
| `RSLS_ARCH_MODE` | 1 | 2，默认 |
| 计算 | 集中式 | 分布式 |
| 慢拍间隔 | 15 ms | 6 ms |
| 快拍间隔 | 3 ms | 3 ms |
| 观测与输出 | 27 维、16 路 | 27 维、16 路 |
| 控制响应 | X 与 U 各 20 个抽头 | D 为 2 个抽头 |

控制器先按完整有符号整数选择架构，再进入枚举和调度逻辑。飞行中收到的变更推迟到确认上锁。跨模式切换重置慢拍、积分与响应历史，避免把前一个控制器的延迟样本用于下一架构。无效参数回退与 1、2 往返切换由 `architecture_mode12` 测试覆盖。

## 双路数据

两条 CAN FD 镜像链路共用板号与时序规则。每个完整慢拍六条物理记录，其中 C0 两条各 64 字节，F1、F2、R1、R2 各一条 48 字节。仿真使用 72 字节 UDP 封装，含扩展标识、长度、BRS 和数据区。记录末尾为 CRC。封装层与板内兼容字段保持分工。`RSLS_CAN_MODE=0` 表示双路镜像。

- 分布式模式的当前拍使用本地新息，前一拍仅接纳完整的五板集合。每个集合的板掩码是 31。时序异常和丢板有专门测试。
- WatchdogV3b 的 `RSLS_WD_TRIP` 按 15 ms 单位计数，默认 4 对应 60 ms。默认淡出 75 ms，恢复要求连续健康 3 s，淡入 225 ms。快拍或慢拍频率不应改变这些物理时间。
- `rsls_can_status` 记录心跳、接收丢弃和双路状态。板端与日志中的历史主题 `rsls_xin1_status` 继续供两个架构使用。

## 可重复检查

```bash
bash tests/xin2_m2/check.sh
python3 tools/smoke_xin2.py --mode 2 --seconds 3 --check-switches
python3 tools/smoke_xin2.py --mode 1 --seconds 3 --check-switches
```

第一项包含主机测试和 6 组 200 × 16 对拍。两种架构的核心误差均为零。MODE 1 的单拍和双速路径最大绝对误差均为 9.53674 × 10⁻⁷，MODE 2 分别为 2.38419 × 10⁻⁷ 和 4.76837 × 10⁻⁷。门槛为每组均小于 10⁻⁵。`D.bin` 共 3456 字节，与固件 D 数据逐字节一致。

另两项在临时的上锁 SITL 实例内依次写入正常值与非法值。工具读取各板实际控制架构和告警，并在退出前恢复初始架构。默认测试不写入任何物理飞控。

## 可选的回环抓包

已编译完整 SITL 且允许非特权 Linux 用户命名空间时，可运行下列被动场景。每次使用新标签，避免覆盖原始记录。

```bash
bash tools/xin2_isolated.sh x2-2sample 2 passive
python3 tools/xin2_fd_audit.py x2-2sample
```

`passive` 不发送遥控或解锁命令。原始数据在 `runs/<标签>/`，抓包与计分在 `runs/captures/<标签>/`。`tools/score_xin2.py` 读取同名 ULog 和真值。操作系统拒绝创建独立命名空间时，工具会停止。其他试验场景可能产生模拟遥控和解锁输入，只能在隔离的 SITL 中运行。被动检查不覆盖故障注入恢复，也不能测出真实 CAN FD 电气时延。
