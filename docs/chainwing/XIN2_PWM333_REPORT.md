# CUAV 7-Nano 的 PWM 软件检查

本页命令及仿真资源路径以 [Tools/simulation/chainwing](../../Tools/simulation/chainwing/) 为基准。可从仓库根目录执行 `cd Tools/simulation/chainwing`。飞控路径以 [PX4 根目录](../../) 为基准。

`SYS_AUTOSTART=40099` 的机架专用设置由 `boards/cuav/7-nano/init/rc.board_defaults` 提供。定时器实际引脚表来自上游 `boards/cuav/7-nano/src/timer_config.cpp`。

| 引脚 | 定时器 | 默认分工 |
|---|---|---|
| M1、M2 | TIM5 CH4、CH3 | 两路舵机，功能 201 和 202，333 Hz |
| M3、M4 | TIM5 CH2、CH1 | 当前机架未分配 |
| M5 | TIM4 CH2 | 各板电机，功能 101，400 Hz |
| M6 | TIM4 CH3 | C0 第二电机，功能 102，400 Hz。其余四板未分配 |

`PWM_LEVEL_CONT` 默认 1。未设置的 `PWM_MAIN_TIM0` 采用 333 Hz，已存的 50 Hz 迁移到 333 Hz，其他明确保存的频率保留。上述设置仅作用于指定机架。仿真执行器仍按 3 ms 更新，舵面幅度限制为 ±20°，每拍最多变化 0.6°，保留 5 拍机械延迟。

## 复核

```bash
python3 tools/test_chainwing_pwm.py
```

每份启动文件执行 5 块板 × 2 种 HITL 标志 × 4 种已保存频率状态，加 1 个其他机架隔离场景，共 41 项。始终检查[板级默认脚本](../../boards/cuav/7-nano/init/rc.board_defaults)和[定时器映射](../../boards/cuav/7-nano/src/timer_config.cpp)。完成交叉编译后，自动对 `build-7-nano/etc/init.d/rc.board_defaults` 再执行同样的 41 项。定时器映射沿用官方版本，改动集中在 40099 的输出频率、功能和电平。

这些结果只验证软件配置。真实 PWM 周期、逻辑电平、舵机中立脉宽和行程仍需单独测量。不能从 333 Hz 推断具体舵机的中立点。
