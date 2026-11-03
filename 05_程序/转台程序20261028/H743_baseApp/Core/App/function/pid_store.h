#ifndef PID_STORE_H
#define PID_STORE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define PID_STORE_RECORD_BYTES 128u
#define PID_STORE_SLOT_A 0x081c0000u
#define PID_STORE_SLOT_B 0x081e0000u
#define PID_STORE_FORMAT 1u
enum { PID_STORE_OK=0,PID_STORE_UNCHANGED=1,PID_STORE_INVALID=2,PID_STORE_IO_ERROR=3,PID_STORE_LAYOUT_ERROR=4 };
enum { PID_STORE_HEALTH_OK=0,PID_STORE_HEALTH_EMPTY=1,PID_STORE_HEALTH_INVALID=2,PID_STORE_HEALTH_IO=3,PID_STORE_HEALTH_LAYOUT=4 };
typedef struct {
    uint32_t generation,boot_generation,hal_error;
    uint8_t saved_mask,loaded_mask,slot,health,bad_slots;
} PIDStore_Status;
void PIDStore_Init(void);
int PIDStore_LoadAxis(uint8_t axis,float pid[6]);
int PIDStore_GetSavedAxis(uint8_t axis,float pid[6]);
int PIDStore_SaveAxis(uint8_t axis,const float pid[6]);
void PIDStore_GetStatus(PIDStore_Status *status);
/* Port contract: Read checks the complete 128-byte region for ECC/read errors
 * before any CPU load; erase/program may only be called with both axes disabled. */
int PIDFlash_LayoutValid(void);
int PIDFlash_Read(uint8_t slot,uint32_t record[32]);
int PIDFlash_Erase(uint8_t slot);
int PIDFlash_Program(uint8_t slot,unsigned offset,const uint32_t word[8]);
uint32_t PIDFlash_LastError(void);
#ifdef __cplusplus
}
#endif
#endif
