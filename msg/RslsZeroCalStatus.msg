# [Chainwing Xin2] 诊断接口｜向日志发布多板静态校零状态，便于核对原始姿态与补偿结果。
# RSLS coordinated static zero calibration diagnostics, only where enabled or provisioned
uint64 timestamp
uint64 timestamp_sample
float32[3] raw_attitude_deg
float32[3] effective_attitude_deg
float32[3] offset_deg
uint16 switch_pwm
uint8 board
uint8 state
uint8 sequence
uint8 failure
uint8 switch_position
uint8 online_mask
uint8 disarmed_mask
uint8 static_mask
uint8 staged_mask
uint8 saved_mask
uint8 applied_mask
uint8 local_report
bool cal_valid
bool worker_busy
bool local_persisted
bool rollback_failed
