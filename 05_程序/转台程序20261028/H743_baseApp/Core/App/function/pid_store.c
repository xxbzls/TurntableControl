#include "pid_store.h"
#include <math.h>
#include <string.h>

#define PID_MAGIC 0x50494453u
#define PID_COMMIT 0x434f4d54u
typedef char PIDStore_FloatMustBe32Bits[(sizeof(float)==4u)?1:-1];
static PIDStore_Status state;
static float saved[2][6];

static uint32_t crc32(const uint32_t *words){
    uint32_t crc=0xffffffffu;unsigned i,j;
    for(i=0;i<92u;++i){crc^=((const uint8_t *)words)[i];for(j=0;j<8u;++j)crc=(crc>>1)^((crc&1u)?0xedb88320u:0u);}
    return ~crc;
}
static int index_of(uint8_t axis){return axis==0u?0:axis==2u?1:-1;}
static int valid_pid(const float *pid){unsigned i;for(i=0;i<6u;++i)if(!isfinite(pid[i])||pid[i]<0.0f||pid[i]>10000.0f)return 0;return 1;}
static int decode(const uint32_t *r,int commit,float values[2][6]){
    unsigned i;
    if(r[0]!=PID_MAGIC||r[1]!=PID_STORE_FORMAT||r[2]!=128u||!r[4]||(r[4]&~5u)||r[23]!=crc32(r))return 0;
    for(i=17u;i<23u;++i)if(r[i])return 0;
    memcpy(values,r+5,48);
    if(!valid_pid(values[0])||!valid_pid(values[1]))return 0;
    if(commit&&(r[24]!=PID_COMMIT||r[25]!=~PID_COMMIT||r[26]!=r[3]||r[27]!=~r[3]||r[28]!=r[23]||r[29]!=~r[23]||r[30]||r[31]))return 0;
    return 1;
}
void PIDStore_Init(void){
    uint32_t records[2][32];float values[2][2][6];int valid[2]={0,0},readable[2]={0,0},blank[2]={1,1},selected=-1;unsigned s,i;
    memset(&state,0,sizeof(state));memset(saved,0,sizeof(saved));state.slot=0xffu;
    if(!PIDFlash_LayoutValid()){state.health=PID_STORE_HEALTH_LAYOUT;return;}
    for(s=0;s<2u;++s){
        readable[s]=PIDFlash_Read((uint8_t)s,records[s]);
        if(!readable[s]){state.bad_slots|=(uint8_t)(1u<<s);blank[s]=0;continue;}
        for(i=0;i<32u;++i)if(records[s][i]!=0xffffffffu){blank[s]=0;break;}
        valid[s]=decode(records[s],1,values[s]);
        if(!valid[s]&&!blank[s])state.bad_slots|=(uint8_t)(1u<<s);
    }
    if(valid[0])selected=0;
    if(valid[1]&&(selected<0||(int32_t)(records[1][3]-records[0][3])>0))selected=1;
    if(selected>=0){memcpy(saved,values[selected],sizeof(saved));state.generation=records[selected][3];state.saved_mask=(uint8_t)records[selected][4];state.slot=(uint8_t)selected;state.health=PID_STORE_HEALTH_OK;}
    else state.health=(!readable[0]||!readable[1])?PID_STORE_HEALTH_IO:(blank[0]&&blank[1]?PID_STORE_HEALTH_EMPTY:PID_STORE_HEALTH_INVALID);
    state.loaded_mask=state.saved_mask;state.boot_generation=state.generation;state.hal_error=PIDFlash_LastError();
}
int PIDStore_GetSavedAxis(uint8_t axis,float pid[6]){int i=index_of(axis);if(i<0||!(state.saved_mask&(1u<<axis)))return 0;memcpy(pid,saved[i],24);return 1;}
int PIDStore_LoadAxis(uint8_t axis,float pid[6]){return PIDStore_GetSavedAxis(axis,pid);}
void PIDStore_GetStatus(PIDStore_Status *out){if(out)*out=state;}
int PIDStore_SaveAxis(uint8_t axis,const float pid[6]){
    uint32_t record[32],verify[32];float next[2][6],decoded[2][6];unsigned i;int index=index_of(axis),same=1;uint8_t slot;
    if(index<0||!valid_pid(pid))return PID_STORE_INVALID;
    if(!PIDFlash_LayoutValid())return PID_STORE_LAYOUT_ERROR;
    if(state.saved_mask&(1u<<axis)){for(i=0;i<6u;++i)if(pid[i]!=saved[index][i])same=0;if(same)return PID_STORE_UNCHANGED;}
    memcpy(next,saved,sizeof(next));for(i=0;i<6u;++i)next[index][i]=pid[i]==0.0f?0.0f:pid[i];
    memset(record,0,sizeof(record));record[0]=PID_MAGIC;record[1]=PID_STORE_FORMAT;record[2]=128;record[3]=state.generation+1u;record[4]=state.saved_mask|(1u<<axis);
    memcpy(record+5,next,48);record[23]=crc32(record);
    record[24]=PID_COMMIT;record[25]=~PID_COMMIT;record[26]=record[3];record[27]=~record[3];record[28]=record[23];record[29]=~record[23];
    slot=state.slot==0u?1u:0u;
    if(!PIDFlash_Erase(slot))goto fail;
    for(i=0;i<96u;i+=32u)if(!PIDFlash_Program(slot,i,record+i/4u))goto fail;
    /* The commit Flash-word is written only after the body is readable and valid. */
    if(!PIDFlash_Read(slot,verify)||!decode(verify,0,decoded)||memcmp(record,verify,96))goto fail;
    if(!PIDFlash_Program(slot,96u,record+24)||!PIDFlash_Read(slot,verify)||!decode(verify,1,decoded)||memcmp(record,verify,128))goto fail;
    memcpy(saved,next,sizeof(saved));state.saved_mask=(uint8_t)record[4];state.generation=record[3];state.slot=slot;state.health=PID_STORE_HEALTH_OK;state.bad_slots&=(uint8_t)~(1u<<slot);state.hal_error=0;
    return PID_STORE_OK;
fail:
    state.bad_slots|=(uint8_t)(1u<<slot);state.hal_error=PIDFlash_LastError();return PID_STORE_IO_ERROR;
}

#ifndef TT_HOST_TEST
#include "main.h"
static uint32_t port_error;
static uint32_t address(uint8_t slot){return slot==0u?PID_STORE_SLOT_A:PID_STORE_SLOT_B;}
int PIDFlash_LayoutValid(void){
    /* This backend is for the project's 2MB STM32H743ZI, with banks unswapped. */
    return *(volatile uint16_t *)FLASHSIZE_BASE==2048u&&!(FLASH->OPTCR&FLASH_OPTCR_SWAP_BANK)&&!(FLASH->OPTSR_CUR&FLASH_OPTSR_SWAP_BANK_OPT);
}
uint32_t PIDFlash_LastError(void){return port_error;}
int PIDFlash_Read(uint8_t slot,uint32_t record[32]){
    FLASH_CRCInitTypeDef crc={0};uint32_t result,flags,base;HAL_StatusTypeDef rc;unsigned i;
    if(slot>1u||!PIDFlash_LayoutValid())return 0;base=address(slot);
    if(HAL_FLASH_Unlock()!=HAL_OK){port_error=HAL_FLASH_GetError();return 0;}
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
    /* Use the Flash controller's own read/ECC path first. A CPU memcpy of a torn
     * H7 Flash-word can BusFault before a software CRC gets a chance to reject it. */
    crc.TypeCRC=FLASH_CRC_ADDR;crc.BurstSize=FLASH_CRC_BURST_SIZE_4;crc.Bank=FLASH_BANK_2;crc.CRCStartAddr=base;crc.CRCEndAddr=base+127u;
    rc=HAL_FLASHEx_ComputeCRC(&crc,&result);flags=FLASH->SR2;
    if(rc!=HAL_OK||(flags&FLASH_SR_DBECCERR)){port_error=HAL_FLASH_GetError()|flags;__HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);HAL_FLASH_Lock();return 0;}
    HAL_FLASH_Lock();
    if(SCB->CCR&SCB_CCR_DC_Msk)SCB_InvalidateDCache_by_Addr((uint32_t *)base,128);
    __DSB();for(i=0;i<32u;++i)record[i]=((volatile uint32_t *)base)[i];__DSB();return 1;
}
int PIDFlash_Erase(uint8_t slot){
    FLASH_EraseInitTypeDef erase={0};uint32_t sector_error;HAL_StatusTypeDef rc;
    if(slot>1u||!PIDFlash_LayoutValid())return 0;
    if(HAL_FLASH_Unlock()!=HAL_OK){port_error=HAL_FLASH_GetError();return 0;}
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
    erase.TypeErase=FLASH_TYPEERASE_SECTORS;erase.Banks=FLASH_BANK_2;erase.Sector=slot?FLASH_SECTOR_7:FLASH_SECTOR_6;erase.NbSectors=1;erase.VoltageRange=FLASH_VOLTAGE_RANGE_3;
    rc=HAL_FLASHEx_Erase(&erase,&sector_error);port_error=rc==HAL_OK?0:HAL_FLASH_GetError();HAL_FLASH_Lock();return rc==HAL_OK;
}
int PIDFlash_Program(uint8_t slot,unsigned offset,const uint32_t word[8]){
    uint32_t buffer[8] __attribute__((aligned(32)));HAL_StatusTypeDef rc;
    if(slot>1u||offset>96u||(offset&31u)||!PIDFlash_LayoutValid())return 0;memcpy(buffer,word,32);
    if(HAL_FLASH_Unlock()!=HAL_OK){port_error=HAL_FLASH_GetError();return 0;}
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
    rc=HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,address(slot)+offset,(uint32_t)buffer);port_error=rc==HAL_OK?0:HAL_FLASH_GetError();HAL_FLASH_Lock();return rc==HAL_OK;
}
#endif
