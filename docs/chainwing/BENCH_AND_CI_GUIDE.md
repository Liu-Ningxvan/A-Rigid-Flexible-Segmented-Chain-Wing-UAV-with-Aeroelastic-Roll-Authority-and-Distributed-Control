# Chainwing Xin2 五板台架验收和持续集成

适用对象为 5 块 CUAV 7-Nano、机架 40099、RSLS MODE 1 或 MODE 2。发布前先区分以下三类证据。

| 记录 | 能证明什么 | 不能替代什么 |
|---|---|---|
| mock、JSON 回放、本机 UDP 自测 | 采集协议、解析和判据可重复执行 | 实物接线、实板时序、供电和示波器数据 |
| 实机体检和逐口签收 | 指定时刻的五板运行状态与人工测量记录 | 飞行许可、长时负载评估和适航结论 |
| GitHub Actions | 版本锁、PWM 配置、主机控制律回归和工具自测 | 交叉编译、Gazebo、MATLAB 实时执行或实板测试 |

## 第一步　离线核对

从 PX4 根目录执行。示例将所有报告写入新的临时目录，归档时保留原始 JSON 和同名 Markdown。离线模拟、回放、PWM 表和接线校验只使用标准库。真实 MAVLink 和 UDP 自测需要 [requirements.txt](../../Tools/simulation/chainwing/requirements.txt) 指定的 `pymavlink==2.4.49`，物理串口再安装 `pyserial`。建议在独立 Python 环境中安装。

```bash
B=Tools/simulation/chainwing/bench
OUT=$(mktemp -d)
python3 -m pip install pymavlink==2.4.49 pyserial
python3 -m unittest discover -s "$B" -p 'test_*.py' -v
python3 "$B/bench_audit_5boards.py" --mock --out "$OUT/mock"
python3 "$B/bench_audit_5boards.py" --replay "$OUT"/mock/*.json --out "$OUT/replay"
```

完整示例见[离线测试](../../Tools/simulation/chainwing/bench/test_bench_suite.py)。回放重新处理原始参数与 NSH 文本，忽略历史结论。回放及模拟均不能作为实机签收。工具返回 0 表示相应检查通过或模板生成成功，2 表示未通过或输入有误。

## 第二步　五板只读体检

先完成[物理隔离](../../Tools/simulation/chainwing/bench/HITL_TRANSPORT_GUIDE.md)，全程保持未解锁。确认台架稳定供电、两条 CAN 总线接线和终端正确。每块板为一条独立物理链路或独立 UDP 监听口。退出已占用串口或 MAVLink Shell 的其他客户端。不得在共享转发网段上运行 Shell。设备节点按 UID 核对后再填写，以下仅为示例。

```bash
python3 "$B/bench_audit_5boards.py" --out "$OUT/real" --endpoints \
  /dev/ttyACM0:115200 /dev/ttyACM1:115200 /dev/ttyACM2:115200 \
  /dev/ttyACM3:115200 /dev/ttyACM4:115200
# 单板排查示例，由对端先向本机 14550 发送心跳
python3 "$B/bench_audit_5boards.py" --endpoints udp:127.0.0.1:14550 --out "$OUT/partial"
```

[采集端](../../Tools/simulation/chainwing/bench/bench_link.py)等候 PX4 飞控心跳，固定系统号、组件号和 UDP 对端。发现已解锁心跳即中止该板读取。仅请求 `AUTOPILOT_VERSION`、读取参数并通过 `SERIAL_CONTROL` 执行固定查询，最后释放 Shell。一个飞控独占一个端点。`--timeout 4` 控制单项读取超时，NSH 可用两倍时长。`--interval 1` 为两次 CAN 采样间隔，单位秒。信号断续时保留失败快照，不用重复采样挑选好结果。

[体检脚本](../../Tools/simulation/chainwing/bench/bench_audit_5boards.py)按以下证据判断。

- UID、端点和 MAV_SYS_ID 不得重复，系统号必须匹配心跳。五块板号必须恰为 0–4，不从串口顺序推断。1–4 块也能出报告，但整机状态未通过。普通台架不强制系统号等于板号加一，HITL 另作强制校验。
- [MAVLink 参数](https://mavlink.io/en/services/parameter.html)中 PX4 的 INT32 使用逐字节编码。依据 [PX4 发送端](../../src/modules/mavlink/mavlink_main.cpp) 的小端布局，从 flight_custom_version 还原 5 字节 Git 前缀，交叉核对 `ver git` 的 40 位哈希。五板完整哈希及版本字段必须一致。该哈希是编译时报告的固件身份，不等于仓库最新分支名。
- `SYS_AUTOSTART=40099`，有效模式与所读 `RSLS_ARCH_MODE` 相同且五板统一为 1 或 2，CAN 路由模式一致。C0 的 `EKF2_ATT_LOCK=3`，其余为 7。检查 TIM0/1、PWM_LEVEL_CONT、FUNC1–6、油门限制、滑翔值、地面原地转向和校零偏置。未校零会提示人工复核。
- `work_queue status` 确认队列运行。NuttX `ps` 才包含 STACK、USED 和 FILLED，HPWORK 是内核工作线程。三个栈逐一用字节数判断 `2 × (STACK − USED) ≥ STACK`，不使用舍入百分比。记录 `free` 的总堆、空闲堆、最大块。未着色、未运行或无数据均不得按安全余量处理。静态通过后还需在预期负载下再次采样。
- [控制器状态](../../src/modules/rsls_dualrate_ctrl/RslsDualRateCtrl.cpp)报告活动模式、IO、TX drops、deny、供电、输出序号、超时及停发锁存。结合 `listener rsls_can_status` 的[双路 CAN 计数](../../msg/RslsCanStatus.msg)，两次时间戳须推进，掩码均为 31，传输、重组、丢帧、TX 错误及超时计数不得增长或回退，连续漏帧不能持续两个采样点。依据 [CAN 路由](../../src/modules/rsls_dualrate_ctrl/can/DualCanTransport.hpp)，镜像要求双路在线，主备模式只判活动链路，五板活动通道必须一致。切换中须重新采样，备用线路须另行验证。历史非零累计量与窗口内增量分开处理。电池无效、停发锁存或 PublicationLost 阻止通过。拒绝位按 [ControlGuard.hpp](../../src/modules/rsls_dualrate_ctrl/core/ControlGuard.hpp) 解码，未解锁时 Disarmed 属于预期，其他拒绝位须人工复核。
- 无心跳、指令不支持、截断、参数缺失或未知数据不得当成 0。先查板号、镜像版本、NSH 和端口独占，再复核故障。台架签字前另查原始日志及警告项。

## 第三步　10 舵 6 电机示波器签收

[记录工具](../../Tools/simulation/chainwing/bench/bench_pwm_checklist.py)只有人工记录模式，没有串口、MAVLink 或下发激励的接口。即使提供确认标志也不会发送命令。先按 [PX4 无桨测试要求](https://docs.px4.io/v1.16/en/config/actuators) 全部拆桨并复核，电机口只接示波器。断电后调整探头和线束。舵机机械检查应独立于 HITL，在受控、限流、可急停的工位执行。

```bash
python3 "$B/bench_pwm_checklist.py" --dry-run --out "$OUT/pwm"
python3 "$B/bench_pwm_checklist.py" --board-id 0 --out "$OUT/single"
# 实机已有一次体检时，按所选原始快照的实际板号及 UID 生成专用表
python3 "$B/bench_pwm_checklist.py" --audit "$OUT"/real/*.json --out "$OUT/bound"
cp "$OUT/pwm/pwm_template.json" "$OUT/measured.json"
# 完成逐项测量并填妥 measured.json 后才执行
python3 "$B/bench_pwm_checklist.py" --measurements "$OUT/measured.json" \
  --confirm-props-removed --out "$OUT/signed"
```

| 插口 | MCU 引脚 | 定时器 | 功能 | 目标 |
|---|---|---|---|---|
| M1 / M2 | PI0 / PH12 | TIM5 CH4 / CH3 | 201 / 202 | 舵机 333 Hz |
| M3 / M4 | PH11 / PH10 | TIM5 CH2 / CH1 | 0 / 0 | 必须无脉冲 |
| M5 | PD13 | TIM4 CH2 | 101 | 电机口 400 Hz |
| M6 | PD14 | TIM4 CH3 | C0 为 102，翼板为 0 | C0 为 400 Hz，其余无脉冲 |

以 [板级默认值](../../boards/cuav/7-nano/init/rc.board_defaults) 和 [引脚表](../../boards/cuav/7-nano/src/timer_config.cpp) 为准。5 V 为信号电平，不能作为供电规格。五板共检查 16 路已用口和 14 路禁用口。

1. 填写 `operator`、`witness`、`instrument`、`date`。双人确认后才可将 `props_removed` 和 `independent_check` 设为 true。板号、引脚及顺序保持原样。使用 --audit 时选取单份 live 快照，改用 bound 目录的模板，逐板核对 UID。关联只提供设备识别，不继承体检通过结论。禁用口填 `silent`。
2. `reference` 填经批准的逐口 DIS / MIN / MAX / FAIL 脉宽和 REV。禁止将实测值反填为参考。`measured` 填示波器读数，脉宽单位 μs，0 表示无脉冲。REV 为布尔值。另填 `hz`、`level_v` 和急停、掉电安全态证据。舵机记录机械零位、正负小行程及方向，电机口确认 ESC 未连接。
3. 工具采用记录筛查容差 ±5 μs、±1% 频率、5 V ±0.25 V。这些是本套件的复核标准，不代表厂商保证或固件安全阈值。未测保留 null 并判未通过。只有完整五板且校验成功的报告才有签字栏。重复测量请另选空目录。

## 第四步　选择 HITL 传输

优先使用五路独立 USB/UART 和本地串口桥。恢复以太网需新的板型构建及实测。详见[带宽、端口矩阵、硬隔离及桥接步骤](../../Tools/simulation/chainwing/bench/HITL_TRANSPORT_GUIDE.md) 和[离线配置校验器](../../Tools/simulation/chainwing/bench/verify_hitl_wiring.py)。禁止把主机假板与实板混用。

## CI 策略和本地复现

唯一活动入口是 [chainwing-ci.yml](../../.github/workflows/chainwing-ci.yml)。在推送到 main 或 feat/**、拉取请求及手动调度时启动 Ubuntu 24.04 作业。权限仅为 contents: read，checkout 使用固定提交且不保留凭据，不递归初始化依赖。不使用私有 runner、Secrets、部署凭证、Gazebo 或 MATLAB 许可证。Hosted runner 已提供 Python 3、pip、CMake、Ninja、G++ 和 ShellCheck，缺少任何一个工具都会报错。只向临时目录安装固定版 pymavlink 及其轮子依赖。既有提交的历史检查结果不会被改写，合并后应在新提交实际观察 Actions 状态和分支保护的 required checks。

**为什么有独立的版本锁视图**　当前锁把上游 `.github/workflows` 计入 PX4 主树。直接在归档后的目录运行旧校验器会得到主树差异。CI 在仓库外创建一次性副本，仅将归档映射回原路径，排除替代的单个活动工作流，保留其他 .github 文件。原始校验器、锁、补丁和上游工作流内容都没有改写。活动目录出现额外入口、归档缺件或内容漂移都应失败。合并固件时需约定同一版本锁布局，若将来对活动布局重新锁定则同步调整校验入口。禁止用跳过失败或重写期望哈希取得绿勾。

在临时、干净的完整克隆根目录按以下步骤复现。实际文件以工作流为准。`check.sh` 会在该克隆的工具目录生成 `build-control`，不要在并行开发者的工作区运行。

```bash
set -euo pipefail
export RUNNER_TEMP="$(mktemp -d)"
export PYTHONDONTWRITEBYTECODE=1 CMAKE_GENERATOR=Ninja
B=Tools/simulation/chainwing/bench
for tool in cmake ninja g++ shellcheck python3; do command -v "$tool"; done
python3 -m pip install --disable-pip-version-check --only-binary=:all: --target "$RUNNER_TEMP/bench-deps" pymavlink==2.4.49
python3 "$B/ci_checks.py" --source-view "$RUNNER_TEMP/px4-locked"
(cd "$RUNNER_TEMP/px4-locked" && python3 Tools/simulation/chainwing/tools/verify_px4_sources.py)
python3 Tools/simulation/chainwing/tools/test_chainwing_pwm.py
bash Tools/simulation/chainwing/tests/xin2_m2/check.sh
PYTHONPATH="$RUNNER_TEMP/bench-deps" python3 -m unittest discover -s "$B" -p 'test_*.py' -v
(cd Tools/simulation/chainwing && find . -type f -name '*.sh' -print0 | xargs -0 -r shellcheck -x)
python3 "$B/ci_checks.py"
```

[静态检查入口](../../Tools/simulation/chainwing/bench/ci_checks.py) 对工具树全部 Python 文件运行 py_compile，字节码写入临时目录。内链覆盖根 README、改动索引、控制器文档、工程文档和仿真工具自有 Markdown，检查相对路径及 Markdown 标题锚点，不联网抓取外链，不替第三方 vendor 文档背书。ShellCheck 在工具根目录解析 source 文件，无屏蔽规则。Host CTest 和六组 200×16 对拍使用仓库内的 MATLAB 导出基准，每组最大绝对误差必须小于 1e-5。

## 上游自动任务归档

[上游归档](../../.github/upstream-workflows-disabled/)保留版本基线的 24 份工作流原文，含定时、PR target 和后继事件。下表按原始 on 配置列出。归档原因是它们面向 PX4 上游的发布、基础设施或全平台矩阵，不能据此断定每个旧任务都曾失败。恢复前应逐项审核触发范围、成本、凭据、授权与分支保护，并同步版本锁视图。参阅 [GitHub 工作流语法](https://docs.github.com/en/actions/reference/workflows-and-actions/workflow-syntax)。

| 原文件 | 原触发器 | 移出原因 |
|---|---|---|
| [`build_all_targets.yml`](../../.github/upstream-workflows-disabled/build_all_targets.yml) | `push, pull_request` | 全板构建矩阵 |
| [`cflite_batch.yml`](../../.github/upstream-workflows-disabled/cflite_batch.yml) | `schedule` | ClusterFuzzLite 定时资源 |
| [`checks.yml`](../../.github/upstream-workflows-disabled/checks.yml) | `push, pull_request` | 上游仓库约定和工具链 |
| [`clang-tidy.yml`](../../.github/upstream-workflows-disabled/clang-tidy.yml) | `push, pull_request` | 全树 clang-tidy 工具链 |
| [`compile_macos.yml`](../../.github/upstream-workflows-disabled/compile_macos.yml) | `push, pull_request` | macOS 构建矩阵 |
| [`compile_ubuntu.yml`](../../.github/upstream-workflows-disabled/compile_ubuntu.yml) | `push, pull_request` | PX4 完整 Ubuntu 构建 |
| [`dev_container.yml`](../../.github/upstream-workflows-disabled/dev_container.yml) | `push, pull_request` | 上游开发镜像流水线 |
| [`docs_crowdin_download.yml`](../../.github/upstream-workflows-disabled/docs_crowdin_download.yml) | `schedule, workflow_dispatch` | Crowdin 翻译同步及凭据 |
| [`docs_crowdin_upload.yml`](../../.github/upstream-workflows-disabled/docs_crowdin_upload.yml) | `push, workflow_dispatch` | Crowdin 翻译上传及凭据 |
| [`docs_deploy.yml`](../../.github/upstream-workflows-disabled/docs_deploy.yml) | `push, pull_request, workflow_dispatch` | 文档站部署权限 |
| [`docs_flaw_checker.yml`](../../.github/upstream-workflows-disabled/docs_flaw_checker.yml) | `pull_request_target` | 跨分支文档检查权限 |
| [`docs_pr_comment.yml`](../../.github/upstream-workflows-disabled/docs_pr_comment.yml) | `workflow_run` | 文档 PR 后继评论权限 |
| [`ekf_functional_change_indicator.yml`](../../.github/upstream-workflows-disabled/ekf_functional_change_indicator.yml) | `pull_request` | EKF 专项变更指示 |
| [`ekf_update_change_indicator.yml`](../../.github/upstream-workflows-disabled/ekf_update_change_indicator.yml) | `push` | 上游 EKF 变更通知 |
| [`failsafe_sim.yml`](../../.github/upstream-workflows-disabled/failsafe_sim.yml) | `push, pull_request` | 独立 failsafe 仿真环境 |
| [`flash_analysis.yml`](../../.github/upstream-workflows-disabled/flash_analysis.yml) | `push, pull_request` | 全固件 Flash 统计 |
| [`mavros_mission_tests.yml`](../../.github/upstream-workflows-disabled/mavros_mission_tests.yml) | `push, pull_request` | ROS 与 MAVROS 任务环境 |
| [`mavros_offboard_tests.yml`](../../.github/upstream-workflows-disabled/mavros_offboard_tests.yml) | `push, pull_request` | ROS 外部控制环境 |
| [`nuttx_env_config.yml`](../../.github/upstream-workflows-disabled/nuttx_env_config.yml) | `push, pull_request` | NuttX 环境镜像 |
| [`python_checks.yml`](../../.github/upstream-workflows-disabled/python_checks.yml) | `push, pull_request` | 全仓上游 Python 检查 |
| [`ros_integration_tests.yml`](../../.github/upstream-workflows-disabled/ros_integration_tests.yml) | `push, pull_request` | ROS 集成环境 |
| [`ros_translation_node.yml`](../../.github/upstream-workflows-disabled/ros_translation_node.yml) | `push, pull_request` | ROS 消息翻译环境 |
| [`sitl_tests.yml`](../../.github/upstream-workflows-disabled/sitl_tests.yml) | `push, pull_request` | 完整 SITL 仿真矩阵 |
| [`stale.yml`](../../.github/upstream-workflows-disabled/stale.yml) | `schedule` | 上游 issue 自动治理 |
