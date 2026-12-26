# MODE 2  |  6 ms 与 3 ms 双速离线对拍

所有二进制均为小端 IEEE 754 float32，无头、无补齐。用 sha256sum -c SHA256SUMS 校验。仅用于软件回放。

- D.bin 与 D.hpp 的顺序均为 [抽头 2][执行器 16][标准化观测 27]，最后一维连续。用原 profile 的观测和执行器尺度。L0 只使用本板输入，L1 取上一完整慢拍新息，首拍历史清零。
- stimulus.bin 为 200 行 × 39。前 27 列为核心独立激励，余下 12 列依次为 roll、pitch、p、q、r、w、fy_norm、保留、pitch_ref、p_ref、q_ref、r_ref。姿态与角速度采用 rad 和 rad/s，w 为 m/s。fy_norm 为预滤后的观测。
- golden2.bin 和 golden1.bin 均为 200 行 × 48。每行依次是 core、update、dual 各 16 路，按 profile 端口顺序。core 为独立卷积输出。update 为每慢拍调用一次的独立测试。dual 为每慢拍调用 2 次或 5 次、仅首拍更新慢环的末次输出。update 和 dual 返回舵角及六电机去均值差动。
- 黄金值由上级目录的 fx_export.m 与 fx_parity.m 直接生成，不读取 C++ 运行结果。对拍时应比较 200 行全量最大绝对误差。
