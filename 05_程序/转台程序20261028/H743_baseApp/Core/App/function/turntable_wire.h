#ifndef TURNTABLE_WIRE_H
#define TURNTABLE_WIRE_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
/* 参考F:\ThreeAxisTurntable：32字节控制、大端INT32补码、1e-5单位。
 * D0～D3为本项目明确新增的调试扩展，定义见Qt项目README。 */
#ifndef TT_BINARY_PROTOCOL
#define TT_BINARY_PROTOCOL 1
#endif
#define TT_CONTROL_SIZE 32u
#define TT_FEEDBACK_SIZE 44u
#define TT_DEBUG_SIZE 88u /* D0版本2：增加主板实际位置规划参数 */
#define TT_DEBUG_AXIS_SIZE 89u /* D0版本3：索引87为物理轴号，索引88校验 */
typedef struct { uint8_t opcode; float p1,p2; } TT_AxisCommand;
typedef struct {
    uint8_t kind, axis, selector, enabled, rate;
    TT_AxisCommand command[3];
    float value, pid[3];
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
void TT_ParserInit(TT_Parser *p);
/* 每字节增量处理；返回1表示产生一条经校验的事件；0表示尚无完整事件。 */
int TT_Feed(TT_Parser *p,uint8_t byte,TT_Event *event);
void TT_EncodeFeedback(uint8_t out[TT_FEEDBACK_SIZE],const TT_Feedback *data);
void TT_EncodeDebug(uint8_t out[TT_DEBUG_SIZE],const TT_Debug *data);
void TT_EncodeDebugAxis(uint8_t out[TT_DEBUG_AXIS_SIZE],const TT_Debug *data,uint8_t axis);
uint32_t TT_ReadBE32(const uint8_t *p);
#ifdef __cplusplus
}
#endif
#endif
