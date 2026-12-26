// [Chainwing Xin2] 参数接口｜向 PX4 注册 RSLS 参数和默认值，供双速率控制器读取。
#include <px4_platform_common/param.h>

/**
 * Airborne motor idle duty.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_AIR_IDLE, .08f);

/**
 * Low speed Airmode lift cap.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_AIR_LIFT, .22f);

/**
 * Full airborne body yaw rate in degrees per second.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_AIR_YAW_R, 10.f);

/**
 * Xin2 slow-loop architecture
 *
 * Set the same value on all five boards while disarmed. Changes made
 * while armed are deferred until disarm. Unsupported values select MODE 2.
 *
 * @value 1 Centralized 15 ms (MODE 1)
 * @value 2 Distributed 6 ms CAN FD (MODE 2)
 * @min 1
 * @max 2
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_ARCH_MODE, 2);

/**
 * Enable flight-controller duty voltage compensation.
 *
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_BAT_COMP_EN, 1);

/**
 * Use C0 shared voltage instead of each board voltage.
 *
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_BAT_C_MODE, 0);

/**
 * Wire board ID (0 C0, 1 F1, 2 F2, 3 R1, 4 R2)
 *
 * @min 0
 * @max 4
 * @reboot_required true
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_BOARD_ID, 0);

/**
 * RC switch channel for cooperative zero calibration
 *
 * 0 disables the trigger. 1 through 18 selects an input_rc channel on C0.
 *
 * @min 0
 * @max 18
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_CAL_CH, 0);

/**
 * Active cooperative zero calibration switch PWM
 *
 * @unit us
 * @min 800
 * @max 2200
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_CAL_PWM, 1900);

/**
 * Cooperative zero calibration switch PWM tolerance
 *
 * @unit us
 * @min 0
 * @max 500
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_CAL_TOL, 150);

/**
 * Maximum controller motor differential.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_CTRL_D_MAX, .22f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Optional ground-lock RC channel.
 *
 * @min 0
 * @max 18
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_GND_LK_CH, 0);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Software ground-lock request. Refused in flight.
 *
 * @min 0
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_GND_LOCK, 0);

// [Chainwing Xin2] 仅凭软件地面锁不能允许零油门起转；必须另有新鲜有效的 RC 高位。
/**
 * Permit zero-collective steering with the RC ground channel high.
 *
 * Requires valid ground state, armed peers and positive command cap.
 * Changes apply only while disarmed.
 *
 * @min 0
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_GND_PIVOT, 0);

/**
 * Low-throttle steering boost ceiling, also capped at 0.24.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_GND_MAX, .24f);

/**
 * Ground damping on the four wing panels.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_GND_O_DAMP, 0.f);

/**
 * C0 ground turn weight.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_GND_W_C0, 1.f);

/**
 * Inner panel ground turn weight.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_GND_W_IN, .65f);

/**
 * Outer panel ground turn weight.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_GND_W_OUT, .45f);

/**
 * Ground yaw stick deadzone.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_GND_YAW_DZ, .18f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Gate C0 outer integrals only. Flight phases remain active.
 *
 * @min 0
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_INT_GATE_EN, 1);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Speed above which Airmode lift is disabled.
 *
 * @min 9
 * @max 35
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_LIFT_V_HI, 24.5f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Speed below which full Airmode lift is available.
 *
 * @min 8
 * @max 34
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_LIFT_V_LO, 15.f);

/**
 * Fast airspeed filter cutoff.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_Q_FAST_HZ, 2.25f);

/**
 * Maximum dynamic pressure scale.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_Q_MAX_NEW, 1.85f);

/**
 * Minimum dynamic pressure scale.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_Q_MIN_NEW, .35f);

/**
 * Slow airspeed filter cutoff.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_Q_SLOW_HZ, .65f);

/**
 * Collective throttle travel
 *
 * Maximum stick command before motor mixing. The SITL launcher limits
 * this separately from RSLS_THR_MAX, which bounds output duty.
 *
 * @min 0
 * @max 1
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_THR_CMD_MAX, 1.f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Maximum motor duty. Zero inhibits motors only.
 *
 * @min 0
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_THR_MAX, 1.f);

/**
 * Low altitude takeoff reference bank limit.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_TKF_BANK, 12.f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Xin2 staged takeoff integral release airspeed
 *
 * @unit m/s
 * @decimal 1
 * @min 10
 * @max 35
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_TO_ACT_MS, 14.8f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Ground detection speed threshold.
 *
 * @min 1
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_TO_GND_MS, 13.5f);

/**
 * Xin2 landing Hold threshold.
 *
 * @unit m/s
 * @min 5
 * @max 25
 * @decimal 1
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_TO_HOLD_MS, 10.f);

/**
 * Xin2 maximum absolute roll for landing Hold entry.
 *
 * @unit deg
 * @min 0
 * @max 90
 * @decimal 1
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_HOLD_PHI, 15.f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Duration of low speed before landing hold.
 *
 * @min 0.05
 * @max 3
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_TO_HOLD_S, .45f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Rotation speed threshold.
 *
 * @min 5
 * @max 35
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_TO_ROT_MS, 14.f);

/**
 * Permit the SITL independent air observation slot.
 *
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_USE_AIRSLT, 1);

/**
 * C0 failsafe return limit in degrees
 *
 * @min 0
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_C0_LIM, 8.0f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * C0 failsafe pitch return gain (deg/rad)
 *
 * @min 0
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_C0_PITCH, 10.0f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * C0 failsafe roll return gain (deg/rad)
 *
 * @min 0
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_C0_ROLL, 10.0f);

/**
 * Enable CAN watchdog
 *
 * @min 0
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_WD_EN, 1);

/**
 * Outer-loop failsafe fade in milliseconds
 *
 * @min 15
 * @max 1000
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_WD_FADE_MS, 75);

/**
 * Wing glide duty. Negative selects 0.045 (bench validation pending).
 *
 * @min -1
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_GLIDE, -1.0f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Time to hold wing throttle after loss before glide
 *
 * @min 0
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_HOLD_S, 4.0f);

/**
 * Accept a fresh peer failsafe request
 *
 * @min 0
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_WD_PARTIAL, 1);

/**
 * Permit cold restart after CAN recovery
 *
 * @min 0
 * @max 1
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_WD_REC_EN, 1);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Time with complete peer data before recovery
 *
 * @min 0.1
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_REC_S, 3.0f);

/**
 * Outer-loop recovery fade in milliseconds
 *
 * @min 15
 * @max 3000
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_WD_RFADE_MS, 225);

/**
 * C0 local damping multiplier during failsafe
 *
 * @min 0
 * @max 3
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_SAS_C0, 1.5f);

/**
 * Wing local damping multiplier during failsafe
 *
 * @min 0
 * @max 3
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_SAS_W, 1.5f);

/**
 * Watchdog budget in 15 ms units, independent of architecture
 *
 * @min 1
 * @max 60
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_WD_TRIP, 4);

/**
 * Wing failsafe return limit in degrees
 *
 * @min 0
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_W_LIM, 3.0f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Wing failsafe pitch return gain (deg/rad)
 *
 * @min 0
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_W_PITCH, 4.0f);

// [Chainwing Xin2] 元数据与运行边界对齐，联动下界在控制器中检查。
/**
 * Wing failsafe roll return gain (deg/rad)
 *
 * @min 0
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_WD_W_ROLL, 0.0f);

/**
 * Roll coupling at full yaw stick in degrees.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_YAW_R_MIX, 0.f);

/**
 * Nominal airspeed in m/s.
 *
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_V_NOM_NEW, 15.f);

/**
 * Persisted cooperative zero calibration roll offset
 *
 * @unit deg
 * @min -15
 * @max 15
 * @decimal 3
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_CAL_R_DEG, 0.0f);

/**
 * Persisted cooperative zero calibration pitch offset
 *
 * @unit deg
 * @min -15
 * @max 15
 * @decimal 3
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_CAL_P_DEG, 0.0f);

/**
 * Persisted cooperative zero calibration yaw offset
 *
 * @unit deg
 * @min -180
 * @max 180
 * @decimal 3
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_CAL_Y_DEG, 0.0f);

/**
 * Persisted cooperative zero calibration is valid
 *
 * @boolean
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_CAL_VALID, 0);

/**
 * Full-span CAN routing.
 *
 * @value 0 Mirror real-time traffic over both lanes
 * @value 1 Prefer CAN1 and fail over to CAN2 after 30 ms
 * @group RSLS
 */
PARAM_DEFINE_INT32(RSLS_CAN_MODE, 0);

// [Chainwing Xin2] 首飞参考坡度、桨效正斜率下界和地面转向目标，均在上锁状态加载。
/**
 * Stabilized bank limit, also bounded by enabled FD_FAIL_R minus 15 deg.
 *
 * @unit deg
 * @min 10
 * @max 45
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_BANK_MAX, 40.f);

/**
 * Minimum duty per m/s for positive incremental thrust in coordinated flight.
 *
 * Zero selects the legacy allocator. Does not bypass the Airmode lift budget.
 * @min 0
 * @max 0.02
 * @decimal 4
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_J_GUARD, .015f);

/**
 * Full-stick ground yaw rate demand.
 *
 * @unit deg/s
 * @min 5
 * @max 20
 * @group RSLS
 */
PARAM_DEFINE_FLOAT(RSLS_GND_RATE, 18.f);
