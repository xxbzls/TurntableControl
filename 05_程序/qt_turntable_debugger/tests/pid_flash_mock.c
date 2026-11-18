#include "pid_store.h"
#include "pid_flash_mock.h"
#include <string.h>
#define MOCK_FLASH_BYTES ((PID_STORE_JOURNAL_CAPACITY+1u)*PID_STORE_JOURNAL_ENTRY_BYTES)
static uint32_t words[2][MOCK_FLASH_BYTES/4u],last_error;
static uint8_t programmed[2][MOCK_FLASH_BYTES/32u];
int pid_mock_fail_word=-1,pid_mock_fail_erase=0,pid_mock_bad_read_mask=0,pid_mock_layout_valid=1;
int pid_mock_fail_next_program=0,pid_mock_bad_read_word[2]={-1,-1};
unsigned pid_mock_erases,pid_mock_programs;
void PIDFlashMock_Reset(void){
    memset(words,255,sizeof(words));
    memset(programmed,0,sizeof(programmed));
    pid_mock_fail_word=pid_mock_bad_read_word[0]=pid_mock_bad_read_word[1]=-1;
    pid_mock_fail_erase=pid_mock_fail_next_program=pid_mock_bad_read_mask=0;
    pid_mock_layout_valid=1;
    pid_mock_erases=pid_mock_programs=0;
    last_error=0;
}
uint32_t *PIDFlashMock_Record(unsigned slot){return words[slot];}
int PIDFlash_LayoutValid(void){return pid_mock_layout_valid;}
uint32_t PIDFlash_LastError(void){return last_error;}
int PIDFlash_ReadAt(uint8_t slot,unsigned offset,uint32_t *record,unsigned bytes){
    if(slot>1u||offset>=MOCK_FLASH_BYTES||!bytes||bytes>MOCK_FLASH_BYTES-offset||
       (offset&31u)||(bytes&31u)||(pid_mock_bad_read_mask&(1<<slot))){
        last_error=0xecc2;
        return 0;
    }
    const int bad_word=pid_mock_bad_read_word[slot];
    if(bad_word>=(int)(offset/32u)&&bad_word<(int)((offset+bytes)/32u)){
        last_error=0xecc2;
        return 0;
    }
    memcpy(record,words[slot]+offset/4u,bytes);
    return 1;
}
int PIDFlash_Read(uint8_t slot,uint32_t *record,unsigned bytes){return PIDFlash_ReadAt(slot,0u,record,bytes);}
int PIDFlash_Erase(uint8_t slot){
    ++pid_mock_erases;
    if(slot>1u||pid_mock_fail_erase){last_error=1;return 0;}
    memset(words[slot],255,sizeof(words[slot]));
    memset(programmed[slot],0,sizeof(programmed[slot]));
    return 1;
}
int PIDFlash_Program(uint8_t slot,unsigned offset,const uint32_t word[8]){
    unsigned i,limit=8;
    ++pid_mock_programs;
    if(slot>1u||offset>MOCK_FLASH_BYTES-32u||(offset&31u))return 0;
    if(programmed[slot][offset/32u]){last_error=3;return 0;}
    for(i=0;i<8u;++i){if(words[slot][offset/4u+i]!=0xffffffffu){last_error=3;return 0;}}
    if((int)(offset/32u)==pid_mock_fail_word||pid_mock_fail_next_program){
        limit=4;
        pid_mock_fail_next_program=0;
    }
    programmed[slot][offset/32u]=1u;
    for(i=0;i<limit;++i)words[slot][offset/4u+i]=word[i];
    if(limit<8){last_error=2;return 0;}return 1;
}
