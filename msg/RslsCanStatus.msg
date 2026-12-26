# [Chainwing Xin2] 诊断接口｜将双路总线收发、丢帧和链路状态送往日志，供五板通信排查。
uint64 timestamp
uint32 can_miss_count
uint32 can_ok_count
uint32 rx_drop_count
uint32 rx_transport_error_count # Receive format and system-call errors
uint32 rx_reassembly_drop_count # Expired, overwritten or inconsistent fragment bundles
uint32 rx_duplicate_count
uint32 tx_drop_count
uint8 board_id
uint8 seq
uint8 heartbeat_mask
bool can1_lost
bool can2_lost

bool primary_failover # Mode 1 has moved critical traffic to the second lane
