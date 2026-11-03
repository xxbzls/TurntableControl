#include "pid_store.h"
#include "pid_flash_mock.h"
#include <string.h>
static uint32_t words[2][32],last_error;
int pid_mock_fail_word=-1,pid_mock_fail_erase=0,pid_mock_bad_read_mask=0,pid_mock_layout_valid=1;
unsigned pid_mock_erases,pid_mock_programs;
void PIDFlashMock_Reset(void){memset(words,255,sizeof(words));pid_mock_fail_word=-1;pid_mock_fail_erase=pid_mock_bad_read_mask=0;pid_mock_layout_valid=1;pid_mock_erases=pid_mock_programs=0;last_error=0;}
uint32_t *PIDFlashMock_Record(unsigned slot){return words[slot];}
int PIDFlash_LayoutValid(void){return pid_mock_layout_valid;}
uint32_t PIDFlash_LastError(void){return last_error;}
int PIDFlash_Read(uint8_t slot,uint32_t record[32]){if(slot>1u||(pid_mock_bad_read_mask&(1<<slot))){last_error=0xecc2;return 0;}memcpy(record,words[slot],128);return 1;}
int PIDFlash_Erase(uint8_t slot){++pid_mock_erases;if(slot>1u||pid_mock_fail_erase){last_error=1;return 0;}memset(words[slot],255,128);return 1;}
int PIDFlash_Program(uint8_t slot,unsigned offset,const uint32_t word[8]){
    unsigned i,limit=8;++pid_mock_programs;if(slot>1u||offset>96u||(offset&31u))return 0;
    if((int)(offset/32u)==pid_mock_fail_word)limit=4;
    for(i=0;i<limit;++i){if(words[slot][offset/4u+i]!=0xffffffffu){last_error=3;return 0;}words[slot][offset/4u+i]=word[i];}
    if(limit<8){last_error=2;return 0;}return 1;
}
