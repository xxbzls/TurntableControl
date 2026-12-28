#ifndef TURNTABLE_WIRE_H
#define TURNTABLE_WIRE_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* 串口多字节数值使用小端。32字节控制帧的P1/P2为INT32补码，单位1e-5。
 * D0～DF为本项目调试扩展，定义见Qt项目的协议说明。 */
#ifndef TT_BINARY_PROTOCOL
#define TT_BINARY_PROTOCOL 1
#endif
#define TT_CONTROL_SIZE 32u
#define TT_FEEDBACK_SIZE 44u
#define TT_DEBUG_SIZE 88u /* D0版本2：增加主板实际位置规划参数 */
#define TT_DEBUG_AXIS_SIZE 89u /* D0版本3：索引87为物理轴号，索引88校验 */
typedef struct { uint8_t opcode; float p1,p2; } TT_AxisCommand;
typedef struct {
    uint16_t boost_tenths, accel_tenths, brake_tenths, slew_tenths;
    uint8_t preview_ms;
    uint16_t engage_speed_tenths;
} TT_RollHoldTuning;
typedef struct {
    uint8_t kind, axis, selector, enabled, rate, attitude, roll_hold_protocol;
    uint16_t roll_hold_rate_tenths,roll_hold_kp_tenths;
    TT_RollHoldTuning roll_hold_tuning;
    TT_AxisCommand command[3];
    float value, pid[3];
    uint32_t storage_token,storage_revision;
    uint8_t storage_protocol;
    int32_t limit_lower,limit_upper; /* 有符号角度，单位1e-5度。 */
    uint32_t protection_threshold; /* 保护阈值，单位0.01。 */
    uint32_t filter_freq_hz; /* C5 滤波器频率，单位 Hz（0~10000，实机 1kHz 有效 1~450 Hz）。 */
    uint16_t zero_request_id,limit_request_id,protection_request_id;
    uint16_t direction_request_id,filter_request_id;
    uint32_t capture_id;uint16_t capture_index;uint8_t capture_mode;
} TT_Event;
typedef struct {
    uint8_t data[128]; uint16_t size;
    uint32_t valid, bad_checksum, discarded;
} TT_Parser;
typedef struct {
    uint8_t status[3]; uint32_t position[3];
    int32_t mean_velocity[3], auxiliary[3];
} TT_Feedback;
typedef struct {
    uint32_t tick, sequence, raw_position[3];
    float velocity[3], target, command, reference_position, reference_velocity, output;
    float vmax,acc,dec,jerk;
    uint8_t zone,busy,in_position,watchdog,enabled;
    uint8_t last_error,rejected_low_byte;
    uint16_t encoder_status,encoder_errors,sample_sequence;
} TT_Debug;
#define TT_PARAM_SIZE 88u
#define TT_CAPTURE_CAPACITY 2048u
#define TT_CAPTURE_RECORD_SIZE 52u
#define TT_CAPTURE_CHUNK_RECORDS 4u
#define TT_CAPTURE_MAX_FRAME 297u
enum { TT_CAPTURE_MANUAL, TT_CAPTURE_RATE_SETTLED, TT_CAPTURE_CH0_HOLD, TT_CAPTURE_INS };
enum { TT_CAPTURE_AXIS_SUBTYPE=3u, TT_CAPTURE_INS_SUBTYPE=4u };
typedef struct {
    uint32_t tick,revision,capture_id;
    float value[14];
    uint16_t capture_count;
    uint8_t axis,shape,capture_state,capture_axis,last_error,enabled;
} TT_Parameters;
typedef struct {
    uint32_t tick,raw_position;
    uint16_t sample_seq,flags;
    /* Normal: command,raw_velocity,filtered_velocity,P,I_candidate,D,unclamped,
     * output,command_acceleration,target_set.
     * flags bit7 direct-position: reference_velocity,raw_velocity,filtered_velocity,
     * positionP,accepted_positionI,velocity_error_D,unclamped,DA,reference_acc,
     * reference_position_deg. Frame length unchanged; host must check bit7. */
    float value[10];
} TT_CaptureSample;
typedef char TT_CaptureSampleSizeCheck[sizeof(TT_CaptureSample)==TT_CAPTURE_RECORD_SIZE?1:-1];
#define TT_STORAGE_SIZE 64u
/* D6 request v2 recognizes section 6; response format 3 adds its section bit. */
typedef struct {
    uint32_t token,generation,boot_generation,hal_error,revision;
    float pid[6];
    uint8_t axis,result,saved_mask,loaded_mask,busy,health,slot,operation,bad_slots;
    uint8_t format,saved_sections,loaded_sections;
} TT_StorageStatus;
void TT_EncodeStorage(uint8_t out[TT_STORAGE_SIZE],const TT_StorageStatus *s);
void TT_EncodeParameters(uint8_t out[TT_PARAM_SIZE],const TT_Parameters *p);
unsigned TT_EncodeCapture(uint8_t out[TT_CAPTURE_MAX_FRAME],const TT_Parameters *params,
    uint32_t capture_id,uint16_t first,uint16_t total,uint16_t trigger,
    const TT_CaptureSample *records,uint8_t count,uint8_t subtype);
void TT_ParserInit(TT_Parser *p);
/* 每字节增量处理；返回1表示产生一条经校验的事件；0表示尚无完整事件。 */
int TT_Feed(TT_Parser *p,uint8_t byte,TT_Event *event);
void TT_EncodeFeedback(uint8_t out[TT_FEEDBACK_SIZE],const TT_Feedback *data);
#define TT_ZERO_REQUEST_SIZE 20u
#define TT_ZERO_REPLY_SIZE 11u
enum {
    TT_ZERO_OK, TT_ZERO_INVALID_AXIS, TT_ZERO_NOT_STOPPED, TT_ZERO_INVALID_FEEDBACK,
    TT_ZERO_BUSY, TT_ZERO_LIMIT_ACTIVE
};
typedef struct {
    uint16_t request_id;
    uint8_t axis,result; /* Axis echoes the 1-based C7 address. */
} TT_ZeroReply;
void TT_EncodeZeroReply(uint8_t out[TT_ZERO_REPLY_SIZE],const TT_ZeroReply *reply);
#define TT_LIMIT_C3_SIZE 20u
#define TT_LIMIT_REQUEST_SIZE 20u
#define TT_LIMIT_REPLY_SIZE 24u
enum { TT_LIMIT_QUERY, TT_LIMIT_SET, TT_LIMIT_DISABLE };
enum { TT_LIMIT_LOWER = 1u, TT_LIMIT_UPPER = 2u };
enum { TT_LIMIT_C3_UPPER = 1u, TT_LIMIT_C3_LOWER = 2u };
enum { TT_LIMIT_NO_ALARM, TT_LIMIT_LOWER_ALARM, TT_LIMIT_UPPER_ALARM };
enum {
    TT_LIMIT_OK, TT_LIMIT_INVALID_AXIS, TT_LIMIT_INVALID_RANGE,
    TT_LIMIT_NOT_STOPPED, TT_LIMIT_INVALID_FEEDBACK, TT_LIMIT_BUSY
};
typedef struct {
    uint8_t axis,result,flags,alarm;
    int32_t limit_lower,limit_upper;
    uint16_t request_id;
} TT_LimitReply;
void TT_EncodeLimitReply(uint8_t out[TT_LIMIT_REPLY_SIZE],const TT_LimitReply *reply);
#define TT_PROTECTION_C4_SIZE 20u
#define TT_PROTECTION_QUERY_SIZE 12u
#define TT_PROTECTION_REPLY_SIZE 32u
#define TT_PROTECTION_THRESHOLD_MAX 100000u
enum {
    TT_PROTECTION_NO_ALARM, TT_PROTECTION_POSITION_ERROR, TT_PROTECTION_SPEED,
    TT_PROTECTION_ACCELERATION, TT_PROTECTION_FEEDBACK_ALARM
};
enum {
    TT_PROTECTION_POSITION_ERROR_ENABLED = 1u << 0,
    TT_PROTECTION_SPEED_ENABLED = 1u << 1,
    TT_PROTECTION_ACCELERATION_ENABLED = 1u << 2
};
enum {
    TT_PROTECTION_OK, TT_PROTECTION_INVALID_AXIS, TT_PROTECTION_INVALID_RANGE,
    TT_PROTECTION_NOT_STOPPED, TT_PROTECTION_INVALID_FEEDBACK, TT_PROTECTION_BUSY
};
typedef struct {
    uint8_t axis,result,flags,alarm;
    uint32_t threshold[3]; /* 位置误差、速度、加速度，单位0.01。 */
    uint16_t request_id;
    uint32_t trip_value; /* 触发时的实测值，单位0.01。无报警或反馈无效时为0。 */
} TT_ProtectionReply;
void TT_EncodeProtectionReply(uint8_t out[TT_PROTECTION_REPLY_SIZE],const TT_ProtectionReply *reply);
#define TT_DIRECTION_CONFIG_SIZE 20u
#define TT_DIRECTION_QUERY_SIZE 12u
#define TT_DIRECTION_REPLY_SIZE 16u
enum {
    TT_DIRECTION_OK, TT_DIRECTION_INVALID_AXIS, TT_DIRECTION_INVALID_VALUE,
    TT_DIRECTION_NOT_STOPPED, TT_DIRECTION_INVALID_FEEDBACK, TT_DIRECTION_BUSY,
    TT_DIRECTION_LIMITS_ACTIVE
};
typedef struct {
    uint8_t axis,result,operation,da,measurement,rearm_blocked;
    uint16_t request_id;
} TT_DirectionReply;
void TT_EncodeDirectionReply(uint8_t out[TT_DIRECTION_REPLY_SIZE],const TT_DirectionReply *reply);
#define TT_OVERSHOOT_REPORT_SIZE 24u
enum {
    TT_OVERSHOOT_NONE, TT_OVERSHOOT_TRACKING, TT_OVERSHOOT_COMPLETE,
    TT_OVERSHOOT_INTERRUPTED, TT_OVERSHOOT_FEEDBACK_GAP
};
typedef struct {
    uint8_t axis,state; /* Axis uses the 1-based document address. */
    uint32_t move_id,target_1e5,peak_1e7;
} TT_OvershootReport;
void TT_EncodeOvershootReport(uint8_t out[TT_OVERSHOOT_REPORT_SIZE],const TT_OvershootReport *report);
#define TT_ROLL_HOLD_REQUEST_SIZE 12u
#define TT_ROLL_HOLD_WIDE_REQUEST_SIZE 15u
#define TT_ROLL_HOLD_TUNING_REQUEST_SIZE 23u
#define TT_ROLL_HOLD_PREVIEW_REQUEST_SIZE 24u
#define TT_ROLL_HOLD_ENGAGE_REQUEST_SIZE 26u
#define TT_ROLL_HOLD_STATUS_SIZE 24u
#define TT_ROLL_HOLD_GAIN_STATUS_SIZE 25u
#define TT_ROLL_HOLD_EXTENDED_STATUS_SIZE 26u
#define TT_ROLL_HOLD_WIDE_STATUS_SIZE 28u
#define TT_ROLL_HOLD_TUNING_STATUS_SIZE 36u
#define TT_ROLL_HOLD_PREVIEW_STATUS_SIZE 37u
#define TT_ROLL_HOLD_ENGAGE_STATUS_SIZE 39u
/* E0 byte 8 is zero on a query. For start/stop/update, 0 is CH2 and 1 is CH0.
 * Bytes 9 and 10 select the measured angle and limit in 0.1 deg/s on start.
 * E0 v2/v3 START stores the attitude in byte 9 bit 0 and Kp in 0.1 s^-1 in bits 1..7.
 * E1 v3 reports direction, Kp and rate separately in bytes 22, 23 and 24.
 * E0 v4 stores attitude at byte 9, rate/Kp as u16 LE at 10/12.
 * E1 v4 stores direction at 22, Kp/rate as u16 LE at 23/25.
 * E0 v5 adds Boost/Accel/Brake/Slew as u16 LE in tenths at 14/16/18/20.
 * E1 v5 reports those fields at 27/29/31/33. E0 v5 UPDATE carries no attitude/direction.
 * E0/E1 v6 append the gyro preview in whole milliseconds at byte 22/35 (0 disables it).
 * E0/E1 v7 append the dynamic engage speed limit as u16 LE in 0.1 deg/s at 23..24/36..37
 * (0 selects strict standstill; default is 50 = +/-5.0 deg/s).
 * In v1-v4 a zero rate requests the default. E0 v5-v7 START/UPDATE require a nonzero rate and Kp.
 * All query settings must be zero. STOP remains an E0 v1 command. */
enum { TT_ROLL_HOLD_QUERY, TT_ROLL_HOLD_START, TT_ROLL_HOLD_STOP, TT_ROLL_HOLD_UPDATE };
enum { TT_ROLL_HOLD_ROLL, TT_ROLL_HOLD_PITCH };
enum { TT_ROLL_HOLD_RATE_DEFAULT_TENTHS = 10u, TT_ROLL_HOLD_RATE_LEGACY_MAX_TENTHS = 50u,
       TT_ROLL_HOLD_RATE_V3_MAX_TENTHS = 100u, TT_ROLL_HOLD_RATE_MAX_TENTHS = 2000u };
enum { TT_ROLL_HOLD_KP_DEFAULT_TENTHS = 10u, TT_ROLL_HOLD_KP_LEGACY_MAX_TENTHS = 20u,
       TT_ROLL_HOLD_KP_V3_MAX_TENTHS = 100u, TT_ROLL_HOLD_KP_MAX_TENTHS = 1000u };
enum { TT_ROLL_HOLD_TUNING_MAX_TENTHS = 5000u, TT_ROLL_HOLD_PREVIEW_MAX_MS = 20u,
       TT_ROLL_HOLD_ENGAGE_SPEED_DEFAULT_TENTHS = 50u,
       TT_ROLL_HOLD_ENGAGE_SPEED_MAX_TENTHS = 500u };
enum { TT_ROLL_HOLD_OFF, TT_ROLL_HOLD_ACTIVE, TT_ROLL_HOLD_FAULT };
enum {
    TT_ROLL_HOLD_NONE, TT_ROLL_HOLD_INS_NOT_READY, TT_ROLL_HOLD_CH2_NOT_READY,
    TT_ROLL_HOLD_LIMITS_OR_PROTECTION, TT_ROLL_HOLD_EXCESSIVE_ANGLE,
    TT_ROLL_HOLD_INS_LOST, TT_ROLL_HOLD_CH2_LOST, TT_ROLL_HOLD_UNSUPPORTED,
    TT_ROLL_HOLD_ATTITUDE_IN_USE,
    /* 9：投入时执行轴编码器角（修零位后）已超出 ±25° 工作区，拒绝投入，防止盲目回零甩飞。 */
    TT_ROLL_HOLD_ENCODER_OUT_OF_RANGE,
    /* 10：state=ACTIVE 时上报，表示稳台中超 ±25° 限位，正在编码器归零保持（可配置时间后自动恢复）。 */
    TT_ROLL_HOLD_LIMIT_CAGED,
    /* 11：机械锁紧信号有效（CH0 DIN1=0 / CH2 DIN5=0），禁止进入或强制退出稳台。 */
    TT_ROLL_HOLD_LOCKED
};
enum {
    TT_ROLL_HOLD_READY = 1u << 0,
    TT_ROLL_HOLD_HAS_SAMPLE = 1u << 1,
    TT_ROLL_HOLD_AXIS_CH0 = 1u << 2,
    TT_ROLL_HOLD_SELECTABLE_AXIS = 1u << 3,
    TT_ROLL_HOLD_DUAL_AXIS = 1u << 4,
    TT_ROLL_HOLD_MEASURE_PITCH = 1u << 5,
    TT_ROLL_HOLD_RATE_CONFIG = 1u << 6,
    TT_ROLL_HOLD_TUNING_REJECTED = 1u << 7, /* E1 v5/v6. */
    TT_ROLL_HOLD_MODE = 10u
};
typedef struct {
    uint32_t tick;
    float roll_deg,command_dps; /* With MEASURE_PITCH, roll_deg carries measured pitch. */
    uint8_t state,reason,nav_status,flags,direction,protocol;
    uint16_t rate_limit_tenths,kp_tenths;
    TT_RollHoldTuning tuning;
} TT_RollHoldStatus;
uint8_t TT_EncodeRollHoldStatus(uint8_t *out,const TT_RollHoldStatus *status);
#define TT_INS_ATTITUDE_STATUS_SIZE 22u
#define TT_INS_ATTITUDE_STATS_STATUS_SIZE 38u
/* E4 v1 (22B): two angles from the same received INS frame, for display only.
 * E4 v2 (38B): appends MCU RS422-3 INS receiver counters (frames/checksum/gaps/duplicates). */
typedef struct {
    uint32_t tick;
    float roll_deg,pitch_deg;
    uint8_t sequence,nav_status,valid,protocol;
    uint32_t rx_frames,checksum_errors,sequence_gaps,duplicates;
} TT_InsAttitudeStatus;
uint8_t TT_EncodeInsAttitudeStatus(uint8_t *out,const TT_InsAttitudeStatus *status);
#define TT_CONTROL_BOARD_STATUS_SIZE 15u
/* 2023.04.01 V2.0 控制板状态信息报文（AA AA DD，15字节）：
 *   RS422_3（460800 bps）100Hz 发往光纤惯导；RS422_1（115200 bps）1Hz 发往网口板。
 *   字节3/4：内框(CH0)/外框(CH2)稳台状态（bit0=1稳台运行中，0未稳台，其余位0）；
 *   字节5：bit0内上限、bit1内下限、bit2外上限、bit3外下限、bit4内锁紧、bit5外锁紧（1=未触发/未锁紧，0=触发/锁紧）；
 *   字节6~9/10~13：内/外框修零位后单圈 [0°, 360°) 角度×10000（INT32小端，范围0~3599999）；
 *   字节14：字节2~13累加和低8位。 */
enum {
    TT_CB_STATUS_INNER_UPPER_OK = 1u << 0,
    TT_CB_STATUS_INNER_LOWER_OK = 1u << 1,
    TT_CB_STATUS_OUTER_UPPER_OK = 1u << 2,
    TT_CB_STATUS_OUTER_LOWER_OK = 1u << 3,
    TT_CB_STATUS_INNER_UNLOCKED = 1u << 4,
    TT_CB_STATUS_OUTER_UNLOCKED = 1u << 5
};
typedef struct {
    uint8_t inner_enabled, outer_enabled, limit_lock_mask;
    int32_t inner_angle_1e4, outer_angle_1e4;
} TT_ControlBoardStatus;
void TT_EncodeControlBoardStatus(uint8_t out[TT_CONTROL_BOARD_STATUS_SIZE],
                                 const TT_ControlBoardStatus *status);
/* RS422_1（921600 bps）1000Hz 记录帧（EB 90 31，49字节，小端）：
 *   0~1 帧头 EB 90；2 帧类型 0x31；3 帧长 49；
 *   4 循环计数 0~255；5 惯导导航状态；6 惯导帧序号；
 *   7 标志：bit0 惯导数据有效，bit1 CH0 使能，bit2 CH2 使能；
 *   8~11 主板毫秒计数 u32；
 *   12/16/20 载体X/Y/Z轴角速度 float °/s（-600~600）；
 *   24/28 横滚/俯仰角 float °（-180~180）；
 *   32/36 CH0/CH2 修零位后单圈编码器角 u32，单位 1e-7°（0~3599999999）；
 *   40/44 CH0/CH2 实际 DA 输出 float V；
 *   48 校验：字节2~47累加和低8位。
 * 每秒一次在同一 DMA 包尾部追加 15 字节 AA AA DD 控制板状态帧。 */
#define TT_TELEMETRY_1K_SIZE 49u
#define TT_TELEMETRY_1K_TYPE 0x31u
enum {
    TT_TELEMETRY_INS_VALID = 1u << 0,
    TT_TELEMETRY_CH0_ENABLED = 1u << 1,
    TT_TELEMETRY_CH2_ENABLED = 1u << 2
};
typedef struct {
    uint32_t tick;
    float gyro_dps[3];
    float roll_deg,pitch_deg;
    uint32_t encoder_1e7[2]; /* [0]=CH0，[1]=CH2。 */
    float da_v[2];
    uint8_t counter,nav_status,ins_sequence,flags;
} TT_Telemetry1k;
void TT_EncodeTelemetry1k(uint8_t out[TT_TELEMETRY_1K_SIZE],const TT_Telemetry1k *t);
/* E9 v1（52字节）：调试口 RS422_2 100Hz 稳台数据记录帧（惯导姿态+三轴陀螺+编码器角+DA电压）。 */
#define TT_PLATFORM_100HZ_SIZE 52u
void TT_EncodePlatform100Hz(uint8_t out[TT_PLATFORM_100HZ_SIZE],const TT_Telemetry1k *t);
/* E5 v1（24字节）：稳台陀螺内环独立速度 PID 及软限位/自动稳台状态回读。 */
#define TT_STAB_PID_STATUS_SIZE 24u
enum {
    TT_STAB_PID_FLAG_CUSTOM          = 1u << 0,
    TT_STAB_PID_FLAG_AUTO_START      = 1u << 1,
    TT_STAB_PID_FLAG_AUTO_WAITING    = 1u << 2,
    TT_STAB_PID_FLAG_AXIS_LOCKED     = 1u << 3,
    TT_STAB_PID_FLAG_AUTO_SUPPRESSED = 1u << 4,
    TT_STAB_PID_FLAG_TELEMETRY_1K    = 1u << 5
};
typedef struct {
    uint8_t axis,custom,cage_limit_deg; /* axis: 0=CH0, 2=CH2; custom: 1=独立稳台PID; cage_limit_deg: 稳台软限位回零角(°)。 */
    uint16_t cage_recover_s; /* 稳台软限位自动恢复时间(s)，默认 60s。 */
    float kp,ki,kd;
    uint32_t revision;
} TT_StabPidStatus;
void TT_EncodeStabPidStatus(uint8_t out[TT_STAB_PID_STATUS_SIZE],const TT_StabPidStatus *s);
/* E6 v1：安全低电压方向自检请求（12B）与结果回读（24B）。 */
#define TT_DIR_PROBE_REQUEST_SIZE 12u
#define TT_DIR_PROBE_STATUS_SIZE 24u
typedef struct {
    uint8_t axis,state,da_dir,meas_dir,ins_dir;
    uint16_t elapsed_ms,request_id;
    float delta_deg,peak_v;
} TT_DirProbeStatus;
void TT_EncodeDirProbeStatus(uint8_t out[TT_DIR_PROBE_STATUS_SIZE],const TT_DirProbeStatus *s);
/* C5 v1（20B）：装订惯导陀螺滤波器数据；E7（12B）查询；E8（24B）状态回读。 */
#define TT_FILTER_C5_SIZE 20u
#define TT_FILTER_QUERY_SIZE 12u
#define TT_FILTER_REPLY_SIZE 24u
#define TT_FILTER_WIRE_MAX_HZ 10000u
#define TT_FILTER_ACTIVE_MAX_HZ 450u /* 1 kHz 控制周期下的奈奎斯特安全上限 */
enum { TT_FILTER_LPF = 1u, TT_FILTER_NOTCH = 2u };
enum {
    TT_FILTER_LPF_ENABLED   = 1u << 0,
    TT_FILTER_NOTCH_ENABLED = 1u << 1
};
enum {
    TT_FILTER_OK = 0u,
    TT_FILTER_INVALID_AXIS = 1u,
    TT_FILTER_INVALID_RANGE = 2u
};
typedef struct {
    uint8_t axis,result,flags; /* axis 为协议 1 基轴号 (1=CH0, 3=CH2)。 */
    uint32_t lpf_freq_hz,notch_freq_hz;
    uint16_t request_id;
} TT_FilterReply;
void TT_EncodeFilterReply(uint8_t out[TT_FILTER_REPLY_SIZE],const TT_FilterReply *reply);
#define TT_DIGITAL_QUERY_SIZE 12u
#define TT_DIGITAL_STATUS_SIZE 16u
/* E2 requests a diagnostic snapshot. E3 returns FPGA channel masks in bits 0–5. */
typedef struct {
    uint8_t din_filtered,din_active,dout_applied,valid;
    uint32_t tick;
} TT_DigitalStatus;
void TT_EncodeDigitalStatus(uint8_t out[TT_DIGITAL_STATUS_SIZE],const TT_DigitalStatus *status);
#define TT_DISPLAY_SIZE 32u
/* D7 display-only frame: both controlled axes, 100Hz, 10ms means. */
typedef struct {
    uint32_t tick,position[2]; /* Position units: 1e-7 degree, [0,360). */
    float velocity[2];
    uint8_t status[2],sequence;
} TT_Display;
void TT_EncodeDisplay(uint8_t out[TT_DISPLAY_SIZE],const TT_Display *data);
void TT_EncodeDebug(uint8_t out[TT_DEBUG_SIZE],const TT_Debug *data);
void TT_EncodeDebugAxis(uint8_t out[TT_DEBUG_AXIS_SIZE],const TT_Debug *data,uint8_t axis);
#ifdef __cplusplus
}
#endif
#endif
