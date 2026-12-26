# Xin2 数据替换与核对

本页命令及仿真资源路径以 [Tools/simulation/chainwing](../../Tools/simulation/chainwing/) 为基准。可从仓库根目录执行 `cd Tools/simulation/chainwing`。飞控路径以 [PX4 根目录](../../) 为基准。

适用范围为 2 kg 载荷、6S 动力、15 m/s 标称空速、十个舵面和六个动力通道的五板模型。`plant.json` 是核对清单。启动脚本读取的是实际 SDF、编译后的表和参数环境，单独改清单不会更新仿真。

## 先定位数据

| 数据 | 维护位置 | 需要同步检查的对象 |
|---|---|---|
| 质量、惯量、气动作用点、力臂、柔性刚度和阻尼 | `plant/generated/NominalPlantData.hpp` | `assets/models/xin0_legacy_payload_2/model.sdf` 的各刚体、关节及惯性参数 |
| 主气动表、内舵增量和尺度 | `plant/generated/AeroProfileNewRearWing.hpp` | `plant/src/Aero.cpp`、`AeroGrid.cpp`、`plant.json` 的表哈希 |
| 动力、延迟、重启和旋向 | `plant/generated/propulsion_6s.json` | `plant/src/Propulsion.cpp`、`plant/src/Actuators.hpp` |
| 起落架、跑道初始姿态 | `runway-stance.json`、`assets/worlds/xin0_payload_2.sdf` | 5 个刚段、4 个连接段、15 个轮子、7 个轮胎观测点以及 9 个擦地观测点 |
| 控制响应、尺度、配平和前馈 | `core/data_profiles/ProfileNewRearWing.hpp` | `RslsCommonConfig.hpp`、`core/FlightLogic.cpp` 和 `tests/xin2_m2/data/` |
| 参数定义和运行覆盖 | `rsls_dualrate_ctrl_params.c`、`scripts/faithful-params.sh`、`scripts/launch.sh` | 两种构建的 `parameters.json`、`session.json` 和五板实际参数回读 |

表中控制器文件相对 [src/modules/rsls_dualrate_ctrl/](../../src/modules/rsls_dualrate_ctrl/)。请在这一份源码上维护。发布新机型时，基于相同的官方版本独立复核固件差异，并同步更新[版本锁](../../Tools/simulation/chainwing/vendor/px4_sources.json)、[审阅补丁](px4_v1.16_chainwing.patch)和[逐文件说明](../../CHAINWING_MODIFICATIONS.md)。不要把单仓库的子模块展开、文档或构建目录混入纯固件补丁。

## 数组与坐标

- 控制器有 27 维归一化观测，16 路执行器。板号与测量顺序见[工程手册](Chainwing_Final_Engineering_Manual.md)。板号 0 拥有 7 个分量，其余各 5 个。C0 最后一个本地量对应全局第 26 列，列号从零起算。
- MODE 1 的 `Xin2X` 为 20 × 27 × 27，`Xin2U` 为 20 × 16 × 27。MODE 2 的 `Xin2D` 为 2 × 16 × 27。最外维为抽头，最内维为连续观测列。保持时钟、尺度、板序、舵向和物理量单位一致。
- `RearWing.trim` 中六路电机均为 0.3581506312，舵面配平约为 −3.18644°。这组值属于标称空中配平。仿真起始姿态由跑道和轮胎几何决定，五个刚段与四个连接段的初始滚转、俯仰均为零。
- 气动主表有 10 个区，速度、迎角、侧滑角、舵角分别有 5、14、9、7 个节点，合计 44,100 个单元。查询角度使用弧度。读取日志时注意 °、rad、机体 FRD 与仿真世界坐标的差异。常规真值有 100 列。验收跟踪会追加真侧滑、迎角和三轴风速，计算时优先按字段名定位。

## 替换后的验证顺序

1. 对照质量、重心、惯量及左右对称关系。`GeometryAudit.json` 与 `Xin2_UncertaintyBudget.json` 记录来源与不确定性。原始 CAD、CFD 求解工程及其导入登记表不属于运行时依赖。
2. 用 `sha256sum plant/generated/AeroProfileNewRearWing.hpp` 核实气动表哈希。换表后同步核对 `plant.json`、SDF、控制器标称值和单位。保持主表与内舵表配套。
3. 在有独立参考数据的前提下运行 `bash tests/xin2_m2/check.sh`。`D.bin`、`stimulus.bin`、`golden1.bin` 和 `golden2.bin` 是 MATLAB 参考输入，按原字节和校验清单保留。参考包内说明提到的 MATLAB 生成脚本属于原始设计工程，独立回放不调用这些脚本。不能用待验证的 C++ 输出替换参考值。
4. 依照 [README](../../Tools/simulation/chainwing/README.md) 重新构建 Plant、Gazebo、SITL 和 7-Nano。运行 `ctest`、PWM 校验、固件审计和两种模式的五板冒烟。对涉及配平、模型域或控制律的变更，另外安排离地、转弯、高速、异常来流和断链试验。

## 独立模型回归

`AeroData.hpp` 和 `GateData.hpp` 仍用于 `gate1_matlab_ref` 的历史多体动力学检查，其中保留了 20 m/s 参考点。该检查用于验证力、力矩和状态导数。正常启动只选择 `new-rear-wing`。HITL 五节点回环采用 15 m/s 平姿、零柔性偏转的合成初值，检查传感器、执行器与时钟接口，不能据此推断闭环配平效果。
