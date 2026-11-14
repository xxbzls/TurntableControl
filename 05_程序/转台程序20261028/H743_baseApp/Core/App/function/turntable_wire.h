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
    uint32_t storage_token,storage_revision;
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
enum { TT_CAPTURE_MANUAL, TT_CAPTURE_RATE_SETTLED, TT_CAPTURE_CH0_HOLD };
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
typedef struct {
    uint32_t token,generation,boot_generation,hal_error,revision;
    float pid[6];
    uint8_t axis,result,saved_mask,loaded_mask,busy,health,slot,operation,bad_slots;
} TT_StorageStatus;
void TT_EncodeStorage(uint8_t out[TT_STORAGE_SIZE],const TT_StorageStatus *s);
void TT_EncodeParameters(uint8_t out[TT_PARAM_SIZE],const TT_Parameters *p);
unsigned TT_EncodeCapture(uint8_t out[TT_CAPTURE_MAX_FRAME],const TT_Parameters *params,
    uint32_t capture_id,uint16_t first,uint16_t total,uint16_t trigger,
    const TT_CaptureSample *records,uint8_t count);
void TT_ParserInit(TT_Parser *p);
/* 每字节增量处理；返回1表示产生一条经校验的事件；0表示尚无完整事件。 */
int TT_Feed(TT_Parser *p,uint8_t byte,TT_Event *event);
void TT_EncodeFeedback(uint8_t out[TT_FEEDBACK_SIZE],const TT_Feedback *data);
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
uint32_t TT_ReadBE32(const uint8_t *p);
#ifdef __cplusplus
}
#endif
#endif
