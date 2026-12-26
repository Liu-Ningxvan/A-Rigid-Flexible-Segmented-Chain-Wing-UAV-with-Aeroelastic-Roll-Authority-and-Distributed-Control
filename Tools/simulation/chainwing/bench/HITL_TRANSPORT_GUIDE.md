# 五块 CUAV 7-Nano 的 HITL 链路与硬隔离

本指南对应 P0-01。优先采用 **A，五路独立串行链路**。现有镜像没有可用的 ETHMAC 与 NETMAN，B 需要单独构建和验收。现有 [Link.hpp](../plant/hitl_runner/Link.hpp) 只处理 UDP，不能直接打开串口。两条路线均不修改固件、不解除控制器硬锁。

## 接通电源之前

- [ ] 两人逐个确认六个电机全部拆桨，固定机体及舵面。断开动力电池至 ESC 的供电，防止 USB、BEC 等回灌。
- [ ] 从飞控物理拔除全部 PWM 与执行机构线束，隔离 ESC 信号、舵机电源及其他可能输出动力的总线设备。五板只留独立限流供电、必要的板间 CAN 和测试通信线。
- [ ] 核对各板的 `SYS_AUTOSTART=40099`、`SYS_HITL=1`、板号、MAVLink 系统号、虚拟输出映射。重启后独立读回。验证急停可切断动力，示波器确认隔离侧无驱动脉冲。逻辑硬锁和软件配置不替代物理隔离。
- [ ] 机上真实传感器与 HITL 流分开，确认没有旁路发送者、自动解锁脚本或共享地面站路由。完成隔离才可使用仿真输入。退出时先停仿真源，断电后再改接线。

本工具不发解锁命令。`Link::armed()` 还检查执行器帧的标志及新鲜度。接收到帧、识别出心跳或主机回环成功均不能证明实板产生了有效控制量。禁止为拿到输出而移除 `hardLock()`。参阅 [PX4 v1.16 HITL](https://docs.px4.io/v1.16/en/simulation/hitl) 和 [执行器测试安全说明](https://docs.px4.io/v1.16/en/config/actuators)。

## 端口矩阵

| RSLS_BOARD_ID | MAV_SYS_ID | A 建议稳定绑定 | runner 本地端口 | A 本机桥源端口 | B 板载静态 IPv4 及端口 |
|---:|---:|---|---:|---:|---|
| 0 | 1 | USB0 | 14561 | 14661 | 192.168.10.11:14561 |
| 1 | 2 | USB1 | 14562 | 14662 | 192.168.10.12:14562 |
| 2 | 3 | USB2 | 14563 | 14663 | 192.168.10.13:14563 |
| 3 | 4 | USB3 | 14564 | 14664 | 192.168.10.14:14564 |
| 4 | 5 | USB4 | 14565 | 14665 | 192.168.10.15:14565 |

实际用 `/dev/serial/by-id/` 固定设备到 UID，不能仅凭插入顺序。两条路线都要求飞控组件号 1。runner 采用 connected UDP，回包的 IP 和**源端口**必须与设置的对端完全一致。保持默认 `--port 14561`。停止体检程序后再启动桥，禁止抢占同一串口。

## A · USB CDC 或独立高速 UART

UART 用 8N1 全双工，收发交叉、共参考地，先根据硬件资料核实逻辑电压和流控，不从适配器向飞控供电。PWM 的 5 V 设置不表示 UART 能接 5 V。优先验证 921600，双方均支持且实测无丢包后可选 2000000。USB CDC 波特率可能只是线路编码请求，应实测端到端间隔和 USB 集线器负载。

按 [MAVLink 2 帧格式](https://mavlink.io/en/guide/serialization.html) 和 [common 消息](https://mavlink.io/en/messages/common.html) 取满载上界。每帧固定开销 12 B，签名再加 13 B。`HIL_SENSOR` 最大负载 65 B，含扩展 id。`HIL_ACTUATOR_CONTROLS` 为 81 B。实际尾零截断可能节省字节。每字节按起始 1、数据 8、停止 1 共 10 bit 计算。

| 每板链路 | 主机 → 板，333 Hz | 板 → 主机，200 Hz | 921600 占用率，双向分列 | 2 Mbit/s 占用率，双向分列 |
|---|---:|---:|---:|---:|
| 无签名 | 77 × 333 × 10 = 256410 bit/s | 93 × 200 × 10 = 186000 bit/s | 27.82% / 20.18% | 12.82% / 9.30% |
| 含签名的预算 | 299700 bit/s | 212000 bit/s | 32.52% / 23.00% | 14.99% / 10.60% |

无签名五路合计 1282050 / 930000 bit/s。全双工分别看两个方向，共享半双工则每板合计 442410 bit/s，921600 下约 48.00%。[主循环](../plant/hitl_runner/main.cpp) 实际每 24 × 125 μs 发一次传感器帧，即 333⅓ Hz，无签名满载为 256666.67 bit/s。200 Hz 是回传设计目标，需要实测，并非 runner 自动配置的速率。另留出 HEARTBEAT、TIMESYNC、其他遥测、调度抖动和重传预算。签名一行仅用于容量估算，不代表固件或桥已启用签名。

### 桥接实施

1. 确认五个独立 PX4 MAVLink 2 实例和上述 SYSID 对应，关闭不必要的日志流。操作系统上给每路建立固定的设备别名。先只做板到主机的收包检查，串口不能同时交给 QGC 和桥。
2. 在同一隔离主机上，每路桥**绑定** `127.0.0.1:14661+i` 并且只与 `127.0.0.1:14561+i` 双向通讯。串口到 UDP 保持帧字节和顺序，不做文本换行转换，不混发到其他板。runner 使用 `--loopback`，不要同时启动回环测试的假板。
3. Linux 可用已有的二进制透明桥，或在测试主机另装 `socat`。下例为一块板的独立前台进程。仅当人工完成上述隔离后，在五个终端以对应的 `i` 和真实设备名分别运行。`socat` 不在 CI 和体检程序依赖中。

```bash
i=0
dev=/dev/serial/by-id/REPLACE_WITH_VERIFIED_DEVICE
socat -b 512 "FILE:$dev,rawer,b921600,echo=0" \
  "UDP4:127.0.0.1:$((14561+i)),bind=127.0.0.1:$((14661+i))"
```

4. 使用已构建的 `hitl_realtime_runner --loopback --seconds 10 --port 14561`，按现有 Plant 配置提供模型资源。先观察五路 `sensor_tx`、`actuator_rx`、来源 SYSID、时间同步、最大接收间隔和超期。若对端尚未就绪导致 UDP 端口拒绝、桥退出、队列增长、丢帧或串板，立即停止并核查。禁用自动重连后回放旧数据。短测通过再延长观察。不要在飞行器上做接通动力的桥接试验。

## B · 专用以太网镜像

在隔离的板型变体上评估。下列是配置复核清单，本分支没有更改这些文件。对照 [板型配置](../../../../boards/cuav/7-nano/default.px4board)、[NuttX 配置](../../../../boards/cuav/7-nano/nuttx-config/nsh/defconfig) 和 [板级 MAVLink 初始化](../../../../boards/cuav/7-nano/init/rc.board_mavlink)。

```ini
# default.px4board
CONFIG_BOARD_ETHERNET=y
CONFIG_SYSTEMCMDS_NETMAN=y

# nuttx-config/nsh/defconfig，部分 PHY 常量在当前镜像中已保留
CONFIG_NET=y
CONFIG_NET_UDP=y
CONFIG_STM32H7_ETHMAC=y
CONFIG_ETH0_PHY_LAN8742A=y
CONFIG_NETDEV_PHY_IOCTL=y
CONFIG_NET_ETH_PKTSIZE=1518
CONFIG_STM32H7_PHY_POLLING=y
CONFIG_STM32H7_PHYSR=31
CONFIG_STM32H7_PHYSR_100MBPS=0x8
CONFIG_STM32H7_PHYSR_SPEED=0x8
CONFIG_STM32H7_PHYSR_FULLDUPLEX=0x10
CONFIG_STM32H7_PHYSR_MODE=0x10
```

复查最终生成的 `.config` 是否具备 IPv4、RMII 时钟、PHY 地址及驱动支持，核实载板引脚、供电、复位和链路灯。先启动网口与 netman，再由板型维护者在网络就绪后配置 MAVLink UDP 实例。主机专用网卡静态 `192.168.10.1/24`，交换机隔离，关闭 DHCP 和转发。各板按表绑定本地端口，目标为 `192.168.10.1` 同号端口。确认五个来源后主机改用 `hitl_realtime_runner --connect --seconds 10 --port 14561`，不用本机桥。默认镜像不支持此路线。

**预算而非构建测量**。为 MAC、PHY、netman、IPv4 与 UDP 相关增量先预留 32–96 KiB Flash 和约 24–48 KiB RAM，具体取决于已链接的网络功能。按 [驱动](../../../../platforms/nuttx/NuttX/nuttx/arch/arm/src/stm32h7/stm32_ethernet.c) 与 [默认描述符数](../../../../platforms/nuttx/NuttX/nuttx/arch/arm/src/stm32h7/Kconfig)，单网口约需 (8 RX + 4 TX + 1) × 1536 = 19968 B 数据缓冲，另计描述符、网络池、线程栈与堆。必须用相同工具链比较两版 `arm-none-eabi-size` 的 text + data 及 data + bss，核对链接映射、`free`、最大块、栈高水位和 CAN 压力测试，不能依据预算决定上板。

## 离线校验

在 bench 目录执行 `python3 verify_hitl_wiring.py --bandwidth`，或用 `python3 verify_hitl_wiring.py --template A > /tmp/bench-a.json` 导出记录，B 同理。模板中隔离项和网口编译证据默认均未确认。按实物核实后填写，运行 `python3 verify_hitl_wiring.py --check /tmp/bench-a.json`。工具只校验填写值，不探测物理电路、设备存在性或链路吞吐。签字前仍需逐项实测。
