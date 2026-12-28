#ifndef PID_STORE_H
#define PID_STORE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define PID_STORE_LEGACY_RECORD_BYTES 128u
#define PID_STORE_RECORD_BYTES 160u
#define PID_STORE_SLOT_A 0x081c0000u
#define PID_STORE_SLOT_B 0x081e0000u
#define PID_STORE_FORMAT 1u
#define PID_STORE_FORMAT_DIRECTIONS 2u
#define PID_STORE_FORMAT_AXIS_SETTINGS 3u
#define PID_STORE_FORMAT_PROTECTION 4u
#define PID_STORE_JOURNAL_ENTRY_BYTES 64u
#define PID_STORE_JOURNAL_CAPACITY 128u
enum {
    PID_STORE_SECTION_PID=1, PID_STORE_SECTION_ZERO, PID_STORE_SECTION_LIMITS,
    PID_STORE_SECTION_PROTECTION, PID_STORE_SECTION_DIRECTIONS, PID_STORE_SECTION_ROLL_HOLD
};
#define PID_STORE_PREVIEW_DEFAULT UINT8_MAX
#define PID_STORE_ENGAGE_SPEED_DEFAULT UINT16_MAX
enum { PID_STORE_OK=0,PID_STORE_UNCHANGED=1,PID_STORE_INVALID=2,PID_STORE_IO_ERROR=3,PID_STORE_LAYOUT_ERROR=4 };
enum { PID_STORE_HEALTH_OK=0,PID_STORE_HEALTH_EMPTY=1,PID_STORE_HEALTH_INVALID=2,PID_STORE_HEALTH_IO=3,PID_STORE_HEALTH_LAYOUT=4 };
typedef struct {
    uint32_t generation,boot_generation,hal_error;
    uint8_t saved_mask,loaded_mask,slot,health,bad_slots;
} PIDStore_Status;
typedef struct {
    uint8_t da,measurement;
} PIDStore_Directions;
typedef struct {
    uint16_t rate_limit_tenths,kp_tenths,near_boost_tenths;
    uint16_t accel_tenths,brake_tenths,brake_slew_tenths;
    uint8_t preview_ms; /* PID_STORE_PREVIEW_DEFAULT follows the firmware default. */
    uint16_t engage_speed_tenths; /* PID_STORE_ENGAGE_SPEED_DEFAULT follows the firmware default (+/-5.0 deg/s). */
    float stab_vel_kp,stab_vel_ki; /* 稳台陀螺内环独立速度 PID；均为 0 表示沿用运动控制速度 PID。 */
    uint8_t saved_direction; /* 稳台安装方向：0=未保存，1=正向使姿态角增大，2=正向使姿态角减小。 */
    uint8_t cage_limit_deg; /* 稳台软限位回零角（°）：0=默认25°，有效范围 5~65°。 */
    uint16_t cage_recover_s; /* 稳台软限位自动恢复时间（s）：0=默认60s，有效范围 1~600s。 */
    uint8_t auto_start; /* 上电自动稳台统一开关：0=关闭（默认），1=开启（惯导/锁紧恢复后自动重投）。 */
    uint16_t gyro_lpf_hz; /* C5 惯导陀螺二阶低通滤波器频率（Hz）：0=关闭，1~450=启用。 */
    uint16_t gyro_notch_hz; /* C5 惯导陀螺二阶陷波器频率（Hz）：0=关闭，1~450=启用。 */
} PIDStore_RollHoldTuning;
typedef struct {
    PIDStore_Directions directions;
    uint32_t mechanical_zero;
    int32_t lower,upper;  /* 1e-5 degree, relative to mechanical zero */
    uint8_t limit_flags;  /* TT_LIMIT_LOWER / TT_LIMIT_UPPER */
    uint32_t protection_threshold[3]; /* C4 values in hundredths of each unit */
    uint8_t protection_flags;
    uint8_t zero_measurement; /* 1/2: measurement orientation of mechanical_zero. */
    uint32_t limit_zero; /* Offset and direction used when binding active limits. */
    uint8_t limit_measurement;
    PIDStore_RollHoldTuning roll_hold_tuning;
} PIDStore_AxisSettings;
void PIDStore_Init(void);
int PIDStore_LoadAxis(uint8_t axis,float pid[6]);
int PIDStore_GetSavedAxis(uint8_t axis,float pid[6]);
int PIDStore_SaveAxis(uint8_t axis,const float pid[6]);
int PIDStore_SaveAxisConfig(uint8_t axis,const float pid[6],const PIDStore_Directions *directions);
int PIDStore_GetDirectionsAxis(uint8_t axis,PIDStore_Directions *directions);
int PIDStore_SaveAxisSettings(uint8_t axis,const float pid[6],const PIDStore_AxisSettings *settings);
int PIDStore_GetAxisSettings(uint8_t axis,PIDStore_AxisSettings *settings);
int PIDStore_SaveSection(uint8_t axis,uint8_t section,const float pid[6],
                         const PIDStore_AxisSettings *settings);
/* Bit (section - 1). At boot the loaded sections snapshot is fixed until reset. */
uint8_t PIDStore_SavedSections(uint8_t axis);
uint8_t PIDStore_LoadedSections(uint8_t axis);
void PIDStore_GetStatus(PIDStore_Status *status);
/* Port contract: Read checks the requested record region for ECC/read errors
 * before any CPU load; erase/program may only be called with both axes disabled. */
int PIDFlash_LayoutValid(void);
int PIDFlash_Read(uint8_t slot,uint32_t *record,unsigned bytes);
int PIDFlash_ReadAt(uint8_t slot,unsigned offset,uint32_t *record,unsigned bytes);
int PIDFlash_Erase(uint8_t slot);
int PIDFlash_Program(uint8_t slot,unsigned offset,const uint32_t word[8]);
uint32_t PIDFlash_LastError(void);
#ifdef __cplusplus
}
#endif
#endif
