#ifndef TURNTABLE_BINARY_APP_H
#define TURNTABLE_BINARY_APP_H
#include <stdint.h>
void Binary_Init(void);
/* Foreground publication of one new checksum-valid INS sample. */
void Binary_UpdateRollInput(float roll_deg,uint8_t nav_status,uint32_t sample_tick);
void Binary_UpdateAttitudeInput(float roll_deg,float pitch_deg,uint8_t nav_status,uint32_t sample_tick);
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
