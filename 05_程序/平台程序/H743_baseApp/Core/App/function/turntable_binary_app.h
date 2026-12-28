#ifndef TURNTABLE_BINARY_APP_H
#define TURNTABLE_BINARY_APP_H
#include <stdint.h>
#ifndef TT_ROLL_HOLD_SINGLE_RAMP
#define TT_ROLL_HOLD_SINGLE_RAMP 0
#endif
#ifndef TT_ROLL_HOLD_GYRO_DAMPING
#define TT_ROLL_HOLD_GYRO_DAMPING 0
#endif
#ifndef TT_ROLL_HOLD_NEAR_LEVEL_BOOST
#define TT_ROLL_HOLD_NEAR_LEVEL_BOOST 0
#endif
#ifndef TT_ROLL_HOLD_FAST_SETTLE
#define TT_ROLL_HOLD_FAST_SETTLE 0 /* Braking-limited attitude law with a settable acceleration. */
#endif
#ifndef TT_ROLL_HOLD_ACCEL_DPS2
#define TT_ROLL_HOLD_ACCEL_DPS2 500.0f /* Upper bound; the axis acceleration setting still applies. */
#endif
#ifndef TT_ROLL_HOLD_SPLIT_BRAKE
#define TT_ROLL_HOLD_SPLIT_BRAKE 0
#endif
#ifndef TT_ROLL_HOLD_BRAKE_DPS2
#define TT_ROLL_HOLD_BRAKE_DPS2 10.0f /* Brake envelope coefficient. */
#endif
#ifndef TT_ROLL_HOLD_BRAKE_SLEW_DPS2
#define TT_ROLL_HOLD_BRAKE_SLEW_DPS2 TT_ROLL_HOLD_BRAKE_DPS2
#endif
#ifndef TT_ROLL_HOLD_RATE_PREVIEW
#define TT_ROLL_HOLD_RATE_PREVIEW 0
#endif
#ifndef TT_ROLL_HOLD_GYRO_SIGN_CHECK
#define TT_ROLL_HOLD_GYRO_SIGN_CHECK 0 /* Stationary-base commissioning only: base motion trips it. */
#endif
#ifndef TT_ROLL_HOLD_LIMIT_CAGE_ENABLE
#define TT_ROLL_HOLD_LIMIT_CAGE_ENABLE (TT_ROLL_HOLD_FAST_SETTLE && TT_ROLL_HOLD_NEAR_LEVEL_BOOST)
#endif
void Binary_Init(void);
/* Foreground publication of one new checksum-valid INS sample. */
void Binary_UpdateRollInput(float roll_deg,uint8_t nav_status,uint32_t sample_tick);
void Binary_UpdateAttitudeInput(float roll_deg,float pitch_deg,uint8_t nav_status,uint32_t sample_tick);
void Binary_UpdateInsFrame(float roll_deg,float pitch_deg,const float gyro_dps[3],uint8_t nav_status,
                           uint8_t sequence,uint32_t sample_tick);
void Binary_UpdateInsLinkStats(uint32_t frames,uint32_t checksum_errors,
                               uint32_t sequence_gaps,uint32_t duplicates);
void Binary_Task(void);
/* Main-loop only; never erase/program Flash in the 1ms ISR. */
void Binary_PersistenceTask(void);
uint8_t Binary_PersistenceActive(void);
void Binary_BeforeControlAxes(void);
void Binary_AfterControlAxes(void);
uint8_t Binary_VelocityMode(uint8_t axis);
/* 改造前CH2接口；供旧ASCII/离线回归兼容，不影响CH0独立状态。 */
void Binary_BeforeControl(uint8_t *velocity_mode);
void Binary_AfterControl(uint8_t velocity_mode);
#endif
