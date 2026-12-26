# Chainwing Xin2 构建与五板仿真

[返回 PX4 根目录](../../../README.md) · [控制器](../../../src/modules/rsls_dualrate_ctrl/) · [仿真模块](modules-sim/src/rsls_manual_tools/) · [Plant](plant/) · [Gazebo 插件](gazebo/)

从仓库根目录执行 `cd Tools/simulation/chainwing` 后，可直接使用本页的相对路径。第 2 节的首次克隆命令已包含这一步。

**一次普通 `git clone` 就能获得已合入 Xin2 的完整 PX4 v1.16.0 主源码、所有已初始化子模块源码，以及两个目标所需的构建依赖源码。** 安装工具链后即可编译 CUAV 7-Nano 和 PX4 SITL，运行五板 Gazebo Harmonic 仿真。无需另行下载 PX4、更新子模块或应用固件补丁。

> **[PX4 改了什么，为什么改](../../../CHAINWING_MODIFICATIONS.md)** · [控制器内部结构](../../../src/modules/rsls_dualrate_ctrl/README.md) · [91 个文件的代码差异](../../../docs/chainwing/px4_v1.16_chainwing.patch) · [源码来源与范围](../../../docs/chainwing/VENDORED_SOURCES.md)

中心板 C0 及四块翼板 F1、F2、R1、R2 各自测量本段运动，协同控制 10 个舵面和 6 个电机。随附的 18 自由度模型使用 2 kg 载荷，标称空速为 15 m/s。五板使用同一个固件，按 `RSLS_BOARD_ID` 分工。

| `RSLS_ARCH_MODE` | 慢环 | 本段快环 | 协同方式 |
|---|---:|---:|---|
| **2，默认** | 6 ms | 3 ms | 分布式计算，双路 CAN FD |
| 1 | 15 ms | 3 ms | C0 集中计算，分段执行本地反馈 |

五板须选同一架构。待处理的参数更新在确认上锁时生效。非法值告警并使用 2，原存储值不自动改写。`RSLS_CAN_MODE=0` 另指双路镜像传输。

[工程手册](../../../docs/chainwing/Chainwing_Final_Engineering_Manual.md) · [数据替换](../../../docs/chainwing/DATA_SWAP_README.md) · [仿真验收](../../../docs/chainwing/XIN2_GAZEBO_ACCEPTANCE_REPORT.md) · [起降与 Hold](../../../docs/chainwing/XIN2_HOLD_LOGIC_REPORT.md) · [CAN](../../../docs/chainwing/XIN2_MODE2_6MS_CANFD_REPORT.md) · [PWM](../../../docs/chainwing/XIN2_PWM333_REPORT.md)

## 1. 准备 Ubuntu 24.04 或 WSL2

在 x86-64 Ubuntu 24.04 的 Bash 中操作。WSL2 建议将仓库放在 Linux 主目录中，选择较短且无空格的路径，以保留符号链接和执行权限。无头测试无需显示器、遥控器、QGroundControl 或 MATLAB。GUI 需要 Linux 桌面或 WSLg 及可用的 OpenGL。

工具链可参考 [Gazebo Harmonic 官方安装说明](https://gazebosim.org/docs/harmonic/install_ubuntu/)、[PX4 v1.16 Ubuntu 环境](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu) 和 [PX4 的 WSL2 说明](https://docs.px4.io/v1.16/en/dev_setup/dev_env_windows_wsl)。系统软件包及 Python 环境需要联网或本地镜像。以下为首次安装命令。

```bash
sudo apt-get update
sudo apt-get install -y ca-certificates curl gnupg lsb-release software-properties-common git
sudo add-apt-repository -y universe
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
sudo apt-get update
sudo apt-get install -y \
  gz-harmonic libgz-sim8-dev libgz-plugin2-dev libgz-transport13-dev libgz-msgs10-dev \
  python3-gz-transport13 python3-gz-msgs10 libeigen3-dev libjsoncpp-dev \
  libopencv-dev protobuf-compiler libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \
  gstreamer1.0-plugins-ugly gstreamer1.0-libav libimage-exiftool-perl dmidecode \
  build-essential gcc g++ cmake ninja-build make ccache git rsync file \
  pkg-config libssl-dev libxml2-dev libxml2-utils libunwind-dev \
  python3 python3-dev python3-venv python3-pip python3-setuptools python3-wheel \
  zip unzip xz-utils iproute2 procps util-linux coreutils shellcheck \
  astyle cppcheck gdb lcov
```

编译 CUAV 7-Nano 还需 Arm 交叉工具链和 NuttX 构建工具。

```bash
sudo apt-get install -y \
  gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi \
  libstdc++-arm-none-eabi-newlib gcc-multilib g++-multilib \
  autoconf automake binutils-dev bison flex gdb-multiarch genromfs gettext \
  gperf kconfig-frontends libelf-dev libexpat-dev libgmp-dev libisl-dev \
  libmpc-dev libmpfr-dev libncurses-dev libtool screen texinfo u-boot-tools vim-common
arm-none-eabi-gcc --version
```

## 2. 克隆与 Python 环境

```bash
cd ~
git clone https://github.com/Liu-Ningxvan/A-Rigid-Flexible-Segmented-Chain-Wing-UAV-with-Aeroelastic-Roll-Authority-and-Distributed-Control.git chainwing-xin2
cd chainwing-xin2/Tools/simulation/chainwing
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
export PYTHONDONTWRITEBYTECODE=1
python3 -m pip install -r requirements.txt
python3 -c 'import em, kconfiglib, pymavlink, pyulog, gz.transport13, gz.msgs10.contacts_pb2'
```

`--system-site-packages` 使虚拟环境能够使用 Ubuntu 安装的 Gazebo Python 绑定。每次新开终端，在本工具目录执行 `source .venv/bin/activate`，并保持 `PYTHONDONTWRITEBYTECODE=1` 可减少源码旁的 Python 缓存。源码完整性检查可在离线状态下运行。

```bash
python3 tools/verify_px4_sources.py
```

应看到 30 棵来源树通过校验。其中一棵是 PX4 主树，26 棵是原已初始化子模块，另有 Micro-CDR、PX4-OpticalFlow 和 KLT。上游基准 `6ea3539157ca358c70a515878b77077af7d4611d`，定制源码 `a693d580e607e2f00616149785d039e47711d51c`。未初始化的八个其他仿真器可选依赖列在[范围表](../../../docs/chainwing/VENDORED_SOURCES.md)，与下述目标无关。

## 3. 编译硬件固件或仿真

两条入口可以分别使用。请在 `Tools/simulation/chainwing` 运行以下命令。[配置脚本](tools/configure_px4.py) 从自身位置定位 PX4 根目录，使用[版本清单](vendor/px4_sources.json)生成独立构建视图。固件版本从清单读取，真实仓库的 `.git`、IDE 设置和受跟踪源码均保持原样。直接在根目录运行时请使用[快速开始](../../../README.md)中的路径。

### CUAV 7-Nano

```bash
python3 tools/configure_px4.py --config cuav_7-nano_default -B build-7-nano
cmake --build build-7-nano --parallel 8
arm-none-eabi-size build-7-nano/cuav_7-nano_default.elf
python3 tools/check_xin2_firmware.py
python3 tools/test_chainwing_pwm.py
```

产物为 `build-7-nano/cuav_7-nano_default.px4`。这些命令仅编译和检查，不会向飞控刷写。验收版本的 Flash 约为 72.13%。校验器检查包内版本、ELF 符号、响应尺寸和参数表。PWM 测试核对 TIM5/TIM4，分别对源码与打包后的板级配置运行 41 个场景。

### PX4 SITL、Gazebo 与控制器回归

```bash
bash tools/build_xin1.sh
python3 tools/smoke_xin2.py --seconds 3
```

`build_xin1.sh` 保留旧入口名称，构建当前 Xin2 的 `px4_sitl_default` 全目标、Gazebo 插件并执行 Gazebo CTest、Host CTest 和六组数值对拍。默认并行度为 8，内存紧张时可用 `bash tools/build_xin1.sh 4`。Micro-CDR、光流与 KLT 均从本仓库读取。构建输出在 `build-sitl/`、`build-gazebo/` 与 `build-control/`。

冒烟测试先运行 MODE 2，再运行 MODE 1，各启动一个 Gazebo 服务及五个 PX4 实例，检查模式、心跳、油门保护、上锁状态和真值 CSV，退出后自动清理临时会话。成功时每组应看到五个相同的模式号、五个 31 和 `children_left=0`。如需留下原始数据，可加 `--save-dir "$HOME/chainwing-results"`。附加的 `--check-switches` 只在临时上锁实例中检查合法切换和非法值回退。

## 4. 持续运行五板或连接 GUI

同一时刻只运行一组。以下命令任选一条，切换之前按 Ctrl+C 并等待退出。测试脚本默认无头、关闭仪表板，C0 的地面站测试端口限制在回环地址 18670 → 14650。

```bash
./scripts/run_xin2_mode2.sh
./scripts/run_xin2_mode1.sh
./scripts/run_xin2_mode2.sh --gui --speed 0.8 --air-spawn --dashboard
```

普通虚拟手飞可先打开桌面 QGroundControl，再运行下列命令。C0 使用 UDP 18570 → 14550。默认目的地址取 IPv4 网关或回环地址，同机 Linux 可加 `--qgc-ip 127.0.0.1`，WSL2 NAT 可明确指定 Windows 宿主机可达地址。请将本地仿真与实物飞控链路隔离。

```bash
./run_chainwing_handflight.sh --mode 2 --gui --speed 0.5
```

换成 `--mode 1` 可选择集中式。`run_xin1_handflight.sh` 转发到同一入口。WSLg 出现窗口渲染问题时可用 `QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ./run_chainwing_handflight.sh --mode 2 --gui`。在同一工具目录另开终端可查看状态。

```bash
./run_chainwing_handflight.sh --status
python3 tools/sim_switch.py status
```

普通运行会在 `runs/` 保留 `session.json`、`xin0_truth.csv`、各板日志和停止标记。自定义 `--run-dir` 时请指定已有父目录下的新目录，并在查询状态时传 `--run <目录>`。

**跑道会话默认保留 0.20 油门指令上限。** 它和电机占空比上限各自生效。默认启动用于地面检查，不保证离地。`--air-spawn` 只准备延迟释放的空中初值，仪表板会检查五板状态、零位、姿态、位置、总线和低油门等条件。冒烟测试不发解锁命令、不释放模型。

## 5. 分项验证与边界

```bash
bash tests/xin2_m2/check.sh
python3 tools/test_chainwing_pwm.py
cmake -S plant -B build-hitl -G Ninja -DCMAKE_BUILD_TYPE=Release -DCHAINWING_HITL=ON
cmake --build build-hitl --parallel 4
ctest --test-dir build-hitl --output-on-failure
cmake -S gazebo -B build-gazebo -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-gazebo --parallel 4
ctest --test-dir build-gazebo --output-on-failure
```

控制器主机测试为 18 项。对拍使用已导出的 MATLAB 基准文件，每种架构的 `core`、`update`、`dual` 分别比较 200 行 × 16 通道，最大绝对误差应小于 10⁻⁵。Plant/HITL 的 6 项包含五个软件 UDP 对端，Gazebo 的 7 项含同一组六项及一项插件、模型和资源检查。控制器与模型接口中的 `Xin1`、`xin0` 是兼容名称。

7-Nano 默认构建无 NETMAN 和以太网驱动，启动脚本已移除相应网络命令。HIL 保留系统号、虚拟映射和硬锁。五端 UDP 回环无法证明实板 HIL 已可用。恢复网口所需板级选项和本地跟随的 Commander 方案见[实板边界](../../../CHAINWING_MODIFICATIONS.md)。

### v2 地面试验

普通会话 `RSLS_GND_PIVOT=0`。零总油门时偏航杆不应起转。有油门时只允许减推力差动。许可后的原地转向仍会产生平移，受 `RSLS_GND_MAX` 与电机上限约束。机架 40099 中可达 0.32，高于杆量缩放值 0.20。软件 `RSLS_GND_LOCK` 在已解锁 Active 无法强制回地面。`RSLS_THR_MAX=0` 只限制动力，仍可能有舵面运动，不能代替物理安全开关或急停。

仅在本机隔离命名空间运行 `bash tools/xin2_isolated.sh test_ground 2 ground`，每次换新标签。脚本检查回环、五板状态和校零，再由仿真驾驶员发送模拟输入。该场景显式启用原地转向，CH6 校零与 CH7 地面开关各自消费独立的 RC 订阅。先低位满偏航，随后在零油门转向段将 CH7 置高，再撤销。观察 `pivot_inhibited` 和 `ground_0_*` 的六路实际输出，同时查 `target_*` 或 `missed_*`，不能仅据程序退出码认定转角达到目标。运行 `python3 tools/score_xin2.py test_ground` 后查看 `runs/captures/test_ground/score.json` 的 `ground.turns` 和 `ground.inhibited_motor_peak`。任一转角未到时记录 `target_missed`，禁转段有非零电机命令为 `inhibit_failed`，证据缺失为 `incomplete`，原始运行异常优先。实板保持独立硬锁、急停和本地 Commander 否决，禁止照搬模拟输入。

代码许可见 [PX4 原许可](../../../docs/chainwing/PX4-LICENSE) 和各第三方目录内的版权文件。审阅补丁或给独立的上游检出应用改动时请参阅[对照步骤](../../../CHAINWING_MODIFICATIONS.md)。
