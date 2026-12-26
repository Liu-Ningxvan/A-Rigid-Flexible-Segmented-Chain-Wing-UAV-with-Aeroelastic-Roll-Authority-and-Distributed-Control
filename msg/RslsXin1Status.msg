# [Chainwing Xin2] 兼容接口｜沿用历史 uORB 主题名，向日志输出两种 Xin2 架构共用的中心板诊断。
# C0 diagnostics for both Xin2 architectures. Preserve the original uORB name.
# t2_scale is unity. inner_servo_limit_mask and recovery_weight are reserved.
uint64 timestamp
uint64 timestamp_sample
float32 body_down_airspeed_m_s
float32 true_airspeed_m_s
float32[2] eta
float32 q_scale
float32 t2_scale
float32 pitch_reference_rad
float32 runway_pitch_weight
uint16 inner_servo_limit_mask
uint16 sample_age_us
uint8 integral_hold_mask
uint8 takeoff_phase
bool active
bool air_observation_valid
bool slow_tick
float32 fy_norm
float32 q_slow
float32 du_sat_max
uint16 sat_mask
float32 airmode_lift
float32 decoder_wg
float32 est_bus_current
bool ground_mode
bool air_idle_active
bool sw_gnd_lock
bool pitot_fallback
uint8 can_fault_mask
# SITL forensic fields, in board order F1 F2 R1 R2 (servo bases also include C0).
float32 recovery_weight
bool ground_diag_valid
float32[4] ground_rate
float32[4] ground_angle
float32[4] ground_scale
float32[10] slow_servo_deg
