# [Chainwing Xin2] 诊断接口｜汇报板号、执行时长和看门狗状态，供日志重建控制周期。
uint64 timestamp
uint64 timestamp_sample
uint32 exec_time_us
uint8 board_id
uint8 nav_mode
uint8 wd_state
bool saturated
bool armed
float32 outer_fade_alpha
float32 s_aero
float32 s_thr # [Chainwing Xin2] 兼容常数 1，非实测补偿系数
float32[4] u_fast
float32[4] u_rsls
float32[3] eta # C0 augmented integral state in normalized seconds, third entry reserved
float32[2] integral_innovation # [Chainwing Xin2] 预留，当前未写入
uint8 integral_hold_mask # C0 bit 0 roll, bit 1 pitch
float32 yaw_ekf_rad
float32 yaw_common_rad
# [Chainwing Xin2] 预留计数，当前无写入，零不代表未裁剪。实测限幅见 saturated 与 sat_mask。
uint8 can_innovation_clip_count
float32 differential_scale
float32 velocity_yaw_offset_rad
float32[3] velocity_frd
bool velocity_observation_valid # Physical forward and body-down channels both usable
uint8 velocity_observation_valid_mask # Bit 0 pitot u, bit 2 reconstructed w, v is unavailable
float32 schedule_airspeed_m_s
float32 schedule_bank_rad
float32 schedule_pitch_rad
float32 effective_throttle
uint8 schedule_seq
uint8 reference_seq # C0 CAN sequence supplying the local stabilized reference
bool reference_valid # Stab reference with current C0 heading and valid local sensors
float32 roll_reference_rad
float32 pitch_reference_rad
float32 common_heading_reference_rad
float32 roll_error_rad # Local ZYX roll error used by the 15 ms controller
float32[3] rate_ref_body_c0 # Quantized C0 FRD p/q/r reference in rad/s
float32 yaw_heading_age_s # Wing-local time from completed C0 reception to consumption
float32 yaw_heading_rate_c0_rad_s # C0 measured ZYX yaw rate encoded on CAN
float32 yaw_heading_extrap_rad # C0 heading extrapolated to wing consumption
float32 yaw_relative_error_rad # Wing yaw innovation before filtering
float32[3] yaw_gyro_rad_s # Local FRD gyro used specifically for yaw propagation
float32 heading_common_observed_rad # C0 reconstructed common wing yaw error after alignment
float32 heading_common_alignment_rad # Shared C0 heading alignment correction

# Both Xin2 modes retain these field names for existing log readers.
# Tail scale is unity and xin1_exec_us is reserved. Use exec_time_us for timing.
bool xin1_active
float32 xin1_tail_scale
uint32 xin1_exec_us
uint32 xin1_sample_age_us
uint32 xin1_missed_samples
