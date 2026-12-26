# [Chainwing Xin2] 诊断接口｜记录起降积分门控状态与恢复时刻，供对照飞行阶段检查积分切换。
uint64 timestamp
uint64 timestamp_sample
uint64 last_resume_timestamp # system time in microseconds, 0 until a go-around resumes ACTIVE
float32 ground_altitude_m
float32 relative_altitude_m
float32 true_airspeed_m_s
float32 throttle # normalized C0 stick, NaN if invalid
float32 debounce_s # continuous takeoff or go-around qualification
uint16 resume_count # successful go-arounds since arm or the last MANUAL reset
uint8 state # 0 disabled, 1 disarmed, 2 pre-takeoff zero, 3 airborne active, 4 landing hold, 5 rotation and climb
uint8 landing_reason # Bit 0 low airspeed, bit 1 low stick throttle
bool baro_valid
bool pitot_valid
bool throttle_valid
bool armed
bool stabilized
bool reported_landed # observed land detector flag
uint8 board_id # C0=0, F1=1, F2=2, R1=3, R2=4
uint8 takeoff_phase # 0 disabled, 1 ground roll, 2 rotate/climb, 3 active, 4 hold
float32 slow_history_peak
float32 slow_tail_x_peak
float32 slow_tail_u_peak
float32 motor_history_peak
float32 motor_tail_peak
