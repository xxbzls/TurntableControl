#include "pid_store.h"
#include "turntable_wire.h"
#include <math.h>
#include <string.h>

#define PID_MAGIC 0x50494453u
#define PID_COMMIT 0x434f4d54u
#define PID_ZERO_MASK ((1u<<25)-1u)
#define PID_LIMIT_HALF_TURN 18000000
/* V3 dedicates three words to each axis. Word 0 carries the 25-bit zero
 * and the flags below. Words 1/2 carry the signed lower/upper C3 bounds. */
#define PID_SETTINGS_LIMIT_SHIFT 25u
#define PID_SETTINGS_DA_REVERSED (1u<<27)
#define PID_SETTINGS_MEAS_REVERSED (1u<<28)
#define PID_SETTINGS_DIRECTIONS_VALID (1u<<29)
#define PID_SETTINGS_COORDINATES_VALID (1u<<30)
/* V4 stores three C4 words per axis after the V3 coordinates. */
#define PID_PROTECTION_WORD 23u
#define PID_PROTECTION_ENABLED (1u<<31)
#define PID_LEGACY_CRC_WORD 23u
#define PID_PROTECTION_CRC_WORD 31u
#define PID_JOURNAL_MAGIC 0x504a4e4cu
#define PID_JOURNAL_RECORD 0x504a5200u
#define PID_JOURNAL_VERSION 1u
#define PID_JOURNAL_VERSION_ROLL_HOLD 2u
#define PID_FLASH_WORD_BYTES 32u
#define PID_JOURNAL_BYTES ((1u+PID_STORE_JOURNAL_CAPACITY)*PID_STORE_JOURNAL_ENTRY_BYTES)
typedef char PIDStore_FloatMustBe32Bits[(sizeof(float)==4u)?1:-1];
static PIDStore_Status state;
typedef struct {
    float pid[2][6];
    PIDStore_AxisSettings axis[2];
    uint8_t coordinates_mask;
    uint8_t sections[2];
} PIDStore_Config;
static PIDStore_Config saved;
static uint8_t loaded_sections[2],journal_active,journal_uncertain;
static unsigned journal_next;

static uint32_t crc32(const uint32_t *words,unsigned bytes){
    uint32_t crc=0xffffffffu;unsigned i,j;
    for(i=0;i<bytes;++i){crc^=((const uint8_t *)words)[i];for(j=0;j<8u;++j)crc=(crc>>1)^((crc&1u)?0xedb88320u:0u);}
    return ~crc;
}
static int index_of(uint8_t axis){return axis==0u?0:axis==2u?1:-1;}
static uint8_t section_bit(uint8_t section){return (uint8_t)(1u<<(section-1u));}
static int newer(uint32_t generation,uint32_t previous){
    const uint32_t delta=generation-previous;
    return delta!=0u&&delta<0x80000000u;
}
static int valid_pid(const float *pid){unsigned i;for(i=0;i<6u;++i)if(!isfinite(pid[i])||pid[i]<0.0f||pid[i]>10000.0f)return 0;return 1;}
static int valid_directions(PIDStore_Directions directions){
    return (directions.da==1u||directions.da==2u)&&
           (directions.measurement==1u||directions.measurement==2u);
}
static uint32_t pack_directions(PIDStore_Directions directions){
    return directions.da|((uint32_t)directions.measurement<<8);
}
static int valid_limits(const PIDStore_AxisSettings *settings){
    const uint8_t flags=settings->limit_flags;
    return !(flags&~(TT_LIMIT_LOWER|TT_LIMIT_UPPER))&&
           ((flags&TT_LIMIT_LOWER)?settings->lower> -PID_LIMIT_HALF_TURN&&settings->lower<=0:settings->lower==0)&&
           ((flags&TT_LIMIT_UPPER)?settings->upper>=0&&settings->upper<PID_LIMIT_HALF_TURN:settings->upper==0)&&
           (flags!=(TT_LIMIT_LOWER|TT_LIMIT_UPPER)||settings->lower<settings->upper);
}
static int valid_axis_coordinates(const PIDStore_AxisSettings *settings){
    return valid_directions(settings->directions)&&settings->mechanical_zero<=PID_ZERO_MASK&&valid_limits(settings);
}
static int valid_limit_anchor(const PIDStore_AxisSettings *settings){
    if(!settings->limit_flags)return !settings->limit_zero&&!settings->limit_measurement;
    return settings->limit_zero<=PID_ZERO_MASK&&
           (settings->limit_measurement==1u||settings->limit_measurement==2u);
}
static int valid_protection(const PIDStore_AxisSettings *settings){
    const uint8_t flags=settings->protection_flags;
    if(flags&~(TT_PROTECTION_POSITION_ERROR_ENABLED|TT_PROTECTION_SPEED_ENABLED|TT_PROTECTION_ACCELERATION_ENABLED))
        return 0;
    for(unsigned i=0u;i<3u;++i){
        const uint32_t threshold=settings->protection_threshold[i];
        if(threshold>((flags&(1u<<i))?TT_PROTECTION_THRESHOLD_MAX:0u))return 0;
    }
    return 1;
}
static int valid_roll_hold_tuning(const PIDStore_RollHoldTuning *tuning){
    return tuning->rate_limit_tenths>0u&&tuning->rate_limit_tenths<=TT_ROLL_HOLD_RATE_MAX_TENTHS&&
           tuning->kp_tenths>0u&&tuning->kp_tenths<=TT_ROLL_HOLD_KP_MAX_TENTHS&&
           tuning->near_boost_tenths<=TT_ROLL_HOLD_TUNING_MAX_TENTHS&&
           tuning->accel_tenths>0u&&tuning->accel_tenths<=TT_ROLL_HOLD_TUNING_MAX_TENTHS&&
           tuning->brake_tenths>0u&&tuning->brake_tenths<=TT_ROLL_HOLD_TUNING_MAX_TENTHS&&
           tuning->brake_slew_tenths>0u&&tuning->brake_slew_tenths<=TT_ROLL_HOLD_TUNING_MAX_TENTHS&&
           tuning->brake_tenths<=2u*tuning->brake_slew_tenths&&
           (tuning->preview_ms<=TT_ROLL_HOLD_PREVIEW_MAX_MS||tuning->preview_ms==PID_STORE_PREVIEW_DEFAULT)&&
           tuning->saved_direction<=2u&&
           (tuning->cage_limit_deg==0u||(tuning->cage_limit_deg>=5u&&tuning->cage_limit_deg<=65u))&&
           tuning->cage_recover_s<=600u&&
           tuning->auto_start<=1u&&
           tuning->gyro_lpf_hz<=TT_FILTER_ACTIVE_MAX_HZ&&
           tuning->gyro_notch_hz<=TT_FILTER_ACTIVE_MAX_HZ&&
           (tuning->engage_speed_tenths<=TT_ROLL_HOLD_ENGAGE_SPEED_MAX_TENTHS||
            tuning->engage_speed_tenths==PID_STORE_ENGAGE_SPEED_DEFAULT)&&
           isfinite(tuning->stab_vel_kp)&&tuning->stab_vel_kp>=0.0f&&tuning->stab_vel_kp<=10000.0f&&
           isfinite(tuning->stab_vel_ki)&&tuning->stab_vel_ki>=0.0f&&tuning->stab_vel_ki<=10000.0f;
}
static void encode_axis_words(uint32_t *words,const PIDStore_AxisSettings *settings,int have_coordinates){
    if(!settings->directions.da)return;
    words[0]=PID_SETTINGS_DIRECTIONS_VALID;
    if(settings->directions.da==2u)words[0]|=PID_SETTINGS_DA_REVERSED;
    if(settings->directions.measurement==2u)words[0]|=PID_SETTINGS_MEAS_REVERSED;
    if(have_coordinates){
        words[0]|=PID_SETTINGS_COORDINATES_VALID|settings->mechanical_zero|
                  ((uint32_t)settings->limit_flags<<PID_SETTINGS_LIMIT_SHIFT);
        words[1]=(uint32_t)settings->lower;words[2]=(uint32_t)settings->upper;
    }
}
static int decode_axis_words(const uint32_t *words,uint8_t axis_bit,PIDStore_Config *config,unsigned index){
    const uint32_t header=words[0];
    PIDStore_AxisSettings *const settings=&config->axis[index];
    if(!header)return !words[1]&&!words[2];
    if((header>>31)||!(header&PID_SETTINGS_DIRECTIONS_VALID))return 0;
    settings->directions.da=(header&PID_SETTINGS_DA_REVERSED)?2u:1u;
    settings->directions.measurement=(header&PID_SETTINGS_MEAS_REVERSED)?2u:1u;
    settings->mechanical_zero=header&PID_ZERO_MASK;
    settings->limit_flags=(uint8_t)((header>>PID_SETTINGS_LIMIT_SHIFT)&(TT_LIMIT_LOWER|TT_LIMIT_UPPER));
    settings->lower=(int32_t)words[1];settings->upper=(int32_t)words[2];
    if(header&PID_SETTINGS_COORDINATES_VALID){
        if(!valid_axis_coordinates(settings))return 0;
        config->coordinates_mask|=axis_bit;
        return 1;
    }
    return !settings->mechanical_zero&&!settings->limit_flags&&!words[1]&&!words[2];
}
static void encode_protection_words(uint32_t *words,const PIDStore_AxisSettings *settings){
    for(unsigned i=0u;i<3u;++i)
        if(settings->protection_flags&(1u<<i))words[i]=PID_PROTECTION_ENABLED|settings->protection_threshold[i];
}
static int decode_protection_words(const uint32_t *words,PIDStore_AxisSettings *settings,int have_coordinates){
    for(unsigned i=0u;i<3u;++i){
        if(!words[i])continue;
        if(!have_coordinates||!(words[i]&PID_PROTECTION_ENABLED))return 0;
        settings->protection_flags|=(uint8_t)(1u<<i);
        settings->protection_threshold[i]=words[i]&~PID_PROTECTION_ENABLED;
    }
    return valid_protection(settings);
}
static void mark_legacy_sections(PIDStore_Config *config,uint8_t pid_mask){
    for(unsigned i=0u;i<2u;++i){
        const uint8_t axis_bit=(uint8_t)(1u<<(2u*i));
        PIDStore_AxisSettings *const settings=&config->axis[i];
        uint8_t sections=(pid_mask&axis_bit)?section_bit(PID_STORE_SECTION_PID):0u;
        if(settings->directions.da)sections|=section_bit(PID_STORE_SECTION_DIRECTIONS);
        if(config->coordinates_mask&axis_bit){
            sections|=section_bit(PID_STORE_SECTION_ZERO)|section_bit(PID_STORE_SECTION_LIMITS);
            settings->zero_measurement=settings->directions.measurement;
            if(settings->limit_flags){
                settings->limit_zero=settings->mechanical_zero;
                settings->limit_measurement=settings->directions.measurement;
            }
        }
        if(settings->protection_flags)sections|=section_bit(PID_STORE_SECTION_PROTECTION);
        config->sections[i]=sections;
    }
}
static int decode(const uint32_t *r,int commit,PIDStore_Config *config){
    unsigned i;
    const int have_protection=r[1]==PID_STORE_FORMAT_PROTECTION;
    const unsigned crc_word=have_protection?PID_PROTECTION_CRC_WORD:PID_LEGACY_CRC_WORD;
    const uint32_t *const seal=r+crc_word+1u;
    if(r[0]!=PID_MAGIC||(r[1]!=PID_STORE_FORMAT&&r[1]!=PID_STORE_FORMAT_DIRECTIONS&&
       r[1]!=PID_STORE_FORMAT_AXIS_SETTINGS&&!have_protection)||
       r[2]!=(have_protection?PID_STORE_RECORD_BYTES:PID_STORE_LEGACY_RECORD_BYTES)||
       !r[4]||(r[4]&~5u)||r[crc_word]!=crc32(r,crc_word*4u))return 0;
    memset(config,0,sizeof(*config));
    memcpy(config->pid,r+5,sizeof(config->pid));
    if(!valid_pid(config->pid[0])||!valid_pid(config->pid[1]))return 0;
    if(r[1]==PID_STORE_FORMAT_AXIS_SETTINGS||have_protection){
        for(i=0u;i<2u;++i){
            const uint8_t axis_bit=(uint8_t)(1u<<(2u*i));
            const uint32_t *const words=r+17u+3u*i;
            if((words[0]&&!(r[4]&axis_bit))||!decode_axis_words(words,axis_bit,config,i))return 0;
            if(have_protection&&!decode_protection_words(r+PID_PROTECTION_WORD+3u*i,
                    &config->axis[i],config->coordinates_mask&axis_bit))return 0;
        }
        if(have_protection&&(r[29]||r[30]))return 0;
    }else{
        for(i=19u;i<23u;++i)if(r[i])return 0;
        for(i=0u;i<2u;++i){
            const uint32_t packed=r[17u+i];
            PIDStore_Directions directions={(uint8_t)packed,(uint8_t)(packed>>8)};
            if(packed&&(r[1]!=PID_STORE_FORMAT_DIRECTIONS||!(r[4]&(1u<<(2u*i)))||
                        packed!=pack_directions(directions)||!valid_directions(directions)))return 0;
            config->axis[i].directions=directions;
        }
    }
    if(commit&&(seal[0]!=PID_COMMIT||seal[1]!=~PID_COMMIT||seal[2]!=r[3]||seal[3]!=~r[3]||
                seal[4]!=r[crc_word]||seal[5]!=~r[crc_word]||seal[6]||seal[7]))return 0;
    mark_legacy_sections(config,(uint8_t)r[4]);
    return 1;
}
static int read_record(uint8_t slot,uint32_t *record){
    if(!PIDFlash_Read(slot,record,PID_STORE_LEGACY_RECORD_BYTES))return 0;
    if(record[0]==PID_MAGIC&&record[1]==PID_STORE_FORMAT_PROTECTION&&record[2]==PID_STORE_RECORD_BYTES)
        return PIDFlash_Read(slot,record,PID_STORE_RECORD_BYTES);
    return 1;
}

/* A log cell is a body and a seal, one hardware Flashword each. The sector
 * header uses the same seal format and is written only after its snapshot. */
static void seal_cell(uint32_t cell[16],uint32_t generation){
    const uint32_t crc=crc32(cell,PID_FLASH_WORD_BYTES);
    cell[8]=PID_COMMIT;cell[9]=~PID_COMMIT;
    cell[10]=generation;cell[11]=~generation;
    cell[12]=crc;cell[13]=~crc;cell[14]=cell[15]=0u;
}
static int cell_is_committed(const uint32_t cell[16],uint32_t generation){
    return cell[8]==PID_COMMIT&&cell[9]==~PID_COMMIT&&
           cell[10]==generation&&cell[11]==~generation&&
           cell[13]==~cell[12]&&!cell[14]&&!cell[15]&&
           cell[12]==crc32(cell,PID_FLASH_WORD_BYTES);
}
static int words_erased(const uint32_t *words,unsigned count){
    for(unsigned i=0u;i<count;++i)if(words[i]!=UINT32_MAX)return 0;
    return 1;
}
static unsigned cell_offset(unsigned index){
    return (1u+index)*PID_STORE_JOURNAL_ENTRY_BYTES;
}

static int encode_payload(uint8_t section,const float pid[6],
                          const PIDStore_AxisSettings *settings,uint32_t payload[6]){
    memset(payload,0,6u*sizeof(payload[0]));
    if(section==PID_STORE_SECTION_PID){
        if(!pid||!valid_pid(pid))return 0;
        for(unsigned i=0u;i<6u;++i){
            const float value=pid[i]==0.0f?0.0f:pid[i];
            memcpy(&payload[i],&value,sizeof(value));
        }
        return 1;
    }
    if(!settings)return 0;
    switch(section){
    case PID_STORE_SECTION_ZERO:
        if(settings->mechanical_zero>PID_ZERO_MASK||
           (settings->zero_measurement!=1u&&settings->zero_measurement!=2u))return 0;
        payload[0]=settings->mechanical_zero;payload[1]=settings->zero_measurement;
        return 1;
    case PID_STORE_SECTION_LIMITS:
        if(!valid_limits(settings)||!valid_limit_anchor(settings))return 0;
        payload[0]=settings->limit_flags;
        payload[1]=(uint32_t)settings->lower;payload[2]=(uint32_t)settings->upper;
        payload[3]=settings->limit_zero;payload[4]=settings->limit_measurement;
        return 1;
    case PID_STORE_SECTION_PROTECTION:
        if(!valid_protection(settings))return 0;
        payload[0]=settings->protection_flags;
        for(unsigned i=0u;i<3u;++i)payload[1u+i]=settings->protection_threshold[i];
        return 1;
    case PID_STORE_SECTION_DIRECTIONS:
        if(!valid_directions(settings->directions))return 0;
        payload[0]=pack_directions(settings->directions);
        return 1;
    case PID_STORE_SECTION_ROLL_HOLD: {
        const PIDStore_RollHoldTuning *const tuning=&settings->roll_hold_tuning;
        if(!valid_roll_hold_tuning(tuning))return 0;
        const uint32_t lpf_hz=(uint32_t)(tuning->gyro_lpf_hz&0x1ffu);
        const uint32_t notch_hz=(uint32_t)(tuning->gyro_notch_hz&0x1ffu);
        payload[0]=tuning->rate_limit_tenths|
            (((notch_hz>>3)&0x0fu)<<11)|
            ((uint32_t)(tuning->auto_start&1u)<<15)|
            ((uint32_t)tuning->kp_tenths<<16)|
            (((notch_hz>>7)&0x03u)<<26)|
            (((uint32_t)(tuning->cage_recover_s>>6)&0x0fu)<<28);
        payload[1]=tuning->near_boost_tenths|
            ((lpf_hz&0x07u)<<13)|
            ((uint32_t)tuning->accel_tenths<<16)|
            (((lpf_hz>>3)&0x07u)<<29);
        payload[2]=tuning->brake_tenths|
            (((lpf_hz>>6)&0x07u)<<13)|
            ((uint32_t)tuning->brake_slew_tenths<<16)|
            ((notch_hz&0x07u)<<29);
        const uint32_t cage_encoded=tuning->cage_limit_deg==0u?0u:(uint32_t)(tuning->cage_limit_deg-4u);
        payload[3]=(uint32_t)tuning->preview_ms|
            ((uint32_t)(tuning->saved_direction&3u)<<8)|
            ((cage_encoded&0x3fu)<<10)|
            (tuning->engage_speed_tenths==PID_STORE_ENGAGE_SPEED_DEFAULT?0u:
             ((uint32_t)(tuning->engage_speed_tenths+1u)<<16))|
            (((uint32_t)(tuning->cage_recover_s&0x3fu))<<26);
        const float skp=tuning->stab_vel_kp==0.0f?0.0f:tuning->stab_vel_kp;
        const float ski=tuning->stab_vel_ki==0.0f?0.0f:tuning->stab_vel_ki;
        memcpy(&payload[4],&skp,sizeof(skp));
        memcpy(&payload[5],&ski,sizeof(ski));
        return 1;
    }
    default:
        return 0;
    }
}

static void copy_section(PIDStore_Config *config,unsigned index,uint8_t section,
                         const float pid[6],const PIDStore_AxisSettings *settings){
    PIDStore_AxisSettings *const axis=&config->axis[index];
    config->sections[index]|=section_bit(section);
    switch(section){
    case PID_STORE_SECTION_PID:
        memcpy(config->pid[index],pid,sizeof(config->pid[index]));
        break;
    case PID_STORE_SECTION_ZERO:
        axis->mechanical_zero=settings->mechanical_zero;
        axis->zero_measurement=settings->zero_measurement;
        break;
    case PID_STORE_SECTION_LIMITS:
        axis->limit_flags=settings->limit_flags;
        axis->lower=settings->lower;axis->upper=settings->upper;
        axis->limit_zero=settings->limit_zero;
        axis->limit_measurement=settings->limit_measurement;
        break;
    case PID_STORE_SECTION_PROTECTION:
        axis->protection_flags=settings->protection_flags;
        memcpy(axis->protection_threshold,settings->protection_threshold,sizeof(axis->protection_threshold));
        break;
    case PID_STORE_SECTION_DIRECTIONS:
        axis->directions=settings->directions;
        break;
    case PID_STORE_SECTION_ROLL_HOLD:
        axis->roll_hold_tuning=settings->roll_hold_tuning;
        break;
    default:
        break;
    }
}

static int load_section(PIDStore_Config *config,unsigned index,uint8_t section,const uint32_t payload[6]){
    PIDStore_AxisSettings settings={0};
    float pid[6]={0};
    uint32_t canonical[6];
    switch(section){
    case PID_STORE_SECTION_PID:
        memcpy(pid,payload,sizeof(pid));
        break;
    case PID_STORE_SECTION_ZERO:
        settings.mechanical_zero=payload[0];settings.zero_measurement=(uint8_t)payload[1];
        break;
    case PID_STORE_SECTION_LIMITS:
        settings.limit_flags=(uint8_t)payload[0];
        settings.lower=(int32_t)payload[1];settings.upper=(int32_t)payload[2];
        settings.limit_zero=payload[3];settings.limit_measurement=(uint8_t)payload[4];
        break;
    case PID_STORE_SECTION_PROTECTION:
        settings.protection_flags=(uint8_t)payload[0];
        for(unsigned i=0u;i<3u;++i)settings.protection_threshold[i]=payload[1u+i];
        break;
    case PID_STORE_SECTION_DIRECTIONS:
        settings.directions.da=(uint8_t)payload[0];
        settings.directions.measurement=(uint8_t)(payload[0]>>8);
        break;
    case PID_STORE_SECTION_ROLL_HOLD: {
        const uint16_t engage_encoded=(uint16_t)((payload[3]>>16)&0x3ffu);
        const uint8_t cage_encoded=(uint8_t)((payload[3]>>10)&0x3fu);
        const uint16_t recover_s=(uint16_t)(((payload[3]>>26)&0x3fu)|(((payload[0]>>28)&0x0fu)<<6));
        float skp=0.0f,ski=0.0f;
        memcpy(&skp,&payload[4],sizeof(skp));
        memcpy(&ski,&payload[5],sizeof(ski));
        const uint16_t lpf_hz=(uint16_t)(((payload[1]>>13)&0x07u)|
            (((payload[1]>>29)&0x07u)<<3)|(((payload[2]>>13)&0x07u)<<6));
        const uint16_t notch_hz=(uint16_t)(((payload[2]>>29)&0x07u)|
            (((payload[0]>>11)&0x0fu)<<3)|(((payload[0]>>26)&0x03u)<<7));
        settings.roll_hold_tuning=(PIDStore_RollHoldTuning){
            .rate_limit_tenths=(uint16_t)(payload[0]&0x7ffu),.kp_tenths=(uint16_t)((payload[0]>>16)&0x3ffu),
            .near_boost_tenths=(uint16_t)(payload[1]&0x1fffu),.accel_tenths=(uint16_t)((payload[1]>>16)&0x1fffu),
            .brake_tenths=(uint16_t)(payload[2]&0x1fffu),.brake_slew_tenths=(uint16_t)((payload[2]>>16)&0x1fffu),
            .preview_ms=(uint8_t)payload[3],
            .engage_speed_tenths=engage_encoded==0u?PID_STORE_ENGAGE_SPEED_DEFAULT:(uint16_t)(engage_encoded-1u),
            .stab_vel_kp=skp,.stab_vel_ki=ski,
            .saved_direction=(uint8_t)((payload[3]>>8)&3u),
            .cage_limit_deg=cage_encoded==0u?0u:(uint8_t)(cage_encoded+4u),
            .cage_recover_s=recover_s,
            .auto_start=(uint8_t)((payload[0]>>15)&1u),
            .gyro_lpf_hz=lpf_hz,
            .gyro_notch_hz=notch_hz
        };
        break;
    }
    default:
        return 0;
    }
    if(!encode_payload(section,pid,&settings,canonical)||memcmp(payload,canonical,sizeof(canonical)))return 0;
    copy_section(config,index,section,pid,&settings);
    return 1;
}

static uint32_t record_key(unsigned index,uint8_t section){
    return PID_JOURNAL_RECORD|((uint32_t)index<<5)|section;
}
static int cell_key(const uint32_t cell[16],unsigned *index,uint8_t *section){
    *index=(unsigned)((cell[0]>>5)&1u);
    *section=(uint8_t)(cell[0]&0x0fu);
    return cell[0]==record_key(*index,*section)&&
           *section>=PID_STORE_SECTION_PID&&*section<=PID_STORE_SECTION_ROLL_HOLD;
}

typedef struct {
    PIDStore_Config config;
    uint32_t generation;
    unsigned next;
    uint8_t valid,readable,blank,bad,journal;
} PIDStore_Slot;

static int scan_journal(uint8_t slot,const uint32_t header[16],PIDStore_Slot *result){
    const uint32_t sections=header[3];
    const unsigned section_count=header[1]==PID_JOURNAL_VERSION_ROLL_HOLD?PID_STORE_SECTION_ROLL_HOLD:
                                 header[1]==PID_JOURNAL_VERSION?PID_STORE_SECTION_DIRECTIONS:0u;
    if(!section_count||!sections||(sections>>(2u*section_count))||
       header[4]||header[5]||header[6]||header[7]||!cell_is_committed(header,header[2]))return 0;
    result->generation=header[2];
    result->journal=1u;
    uint32_t cell[16];
    unsigned cursor=0u;

    /* The activation header describes the mandatory prefix. If any snapshot
     * record is lost, fall back to the other sector as a whole. */
    for(unsigned index=0u;index<2u;++index){
        for(uint8_t section=PID_STORE_SECTION_PID;section<=section_count;++section){
            if(!(sections&((uint32_t)section_bit(section)<<(section_count*index))))continue;
            if(!PIDFlash_ReadAt(slot,cell_offset(cursor),cell,sizeof(cell))||
               cell[0]!=record_key(index,section)||cell[1]!=result->generation||
               !cell_is_committed(cell,cell[1])||
               !load_section(&result->config,index,section,cell+2))return 0;
            ++cursor;
        }
    }
    result->next=cursor;
    /* Bounded scan of the log area only. A bad/ECC cell is not proof that
     * subsequent cells are blank; a later successful append may follow it. */
    for(;cursor<PID_STORE_JOURNAL_CAPACITY;++cursor){
        if(!PIDFlash_ReadAt(slot,cell_offset(cursor),cell,sizeof(cell))){
            result->next=cursor+1u;result->bad=1u;continue;
        }
        if(words_erased(cell,16u))continue;
        result->next=cursor+1u;
        unsigned index;uint8_t section;
        if(!cell_key(cell,&index,&section)||!cell_is_committed(cell,cell[1])||
           !newer(cell[1],result->generation)||!load_section(&result->config,index,section,cell+2)){
            result->bad=1u;continue;
        }
        result->generation=cell[1];
    }
    return 1;
}

static void read_slot(uint8_t slot,PIDStore_Slot *result){
    uint32_t words[PID_STORE_RECORD_BYTES/4u];
    if(!PIDFlash_ReadAt(slot,0u,words,PID_STORE_JOURNAL_ENTRY_BYTES)){
        result->bad=1u;return;
    }
    if(words[0]==PID_JOURNAL_MAGIC){
        result->readable=1u;
        result->valid=(uint8_t)scan_journal(slot,words,result);
    }else{
        if(!read_record(slot,words)){result->bad=1u;return;}
        result->readable=1u;
        result->blank=(uint8_t)words_erased(words,PID_STORE_LEGACY_RECORD_BYTES/4u);
        result->valid=(uint8_t)decode(words,1,&result->config);
        if(result->valid)result->generation=words[3];
    }
    if(!result->valid&&!result->blank)result->bad=1u;
}

static uint8_t pid_mask(const PIDStore_Config *config){
    uint8_t mask=0u;
    for(unsigned i=0u;i<2u;++i)
        if(config->sections[i]&section_bit(PID_STORE_SECTION_PID))mask|=(uint8_t)(1u<<(2u*i));
    return mask;
}

void PIDStore_Init(void){
    PIDStore_Slot slots[2]={0};int selected=-1;
    memset(&state,0,sizeof(state));memset(&saved,0,sizeof(saved));state.slot=0xffu;
    memset(loaded_sections,0,sizeof(loaded_sections));journal_active=0u;journal_uncertain=0u;journal_next=0u;
    if(!PIDFlash_LayoutValid()){state.health=PID_STORE_HEALTH_LAYOUT;return;}
    for(uint8_t slot=0u;slot<2u;++slot){
        read_slot(slot,&slots[slot]);
        if(slots[slot].bad)state.bad_slots|=(uint8_t)(1u<<slot);
        if(slots[slot].valid&&(selected<0||newer(slots[slot].generation,slots[selected].generation)))
            selected=slot;
    }
    if(selected>=0){
        const PIDStore_Slot *const boot=&slots[selected];
        saved=boot->config;
        journal_active=boot->journal;journal_next=boot->next;
        state.generation=boot->generation;state.saved_mask=pid_mask(&saved);
        state.slot=(uint8_t)selected;state.health=PID_STORE_HEALTH_OK;
    }else
        state.health=(!slots[0].readable||!slots[1].readable)?PID_STORE_HEALTH_IO:
            (slots[0].blank&&slots[1].blank?PID_STORE_HEALTH_EMPTY:PID_STORE_HEALTH_INVALID);
    memcpy(loaded_sections,saved.sections,sizeof(loaded_sections));
    state.loaded_mask=state.saved_mask;state.boot_generation=state.generation;state.hal_error=PIDFlash_LastError();
}
int PIDStore_GetSavedAxis(uint8_t axis,float pid[6]){int i=index_of(axis);if(!pid||i<0||!(state.saved_mask&(1u<<axis)))return 0;memcpy(pid,saved.pid[i],24);return 1;}
int PIDStore_LoadAxis(uint8_t axis,float pid[6]){return PIDStore_GetSavedAxis(axis,pid);}
void PIDStore_GetStatus(PIDStore_Status *out){if(out)*out=state;}
int PIDStore_SaveAxis(uint8_t axis,const float pid[6]){
    return PIDStore_SaveAxisConfig(axis,pid,0);
}
int PIDStore_GetDirectionsAxis(uint8_t axis,PIDStore_Directions *directions){
    const int index=index_of(axis);
    if(!directions||index<0||!(saved.sections[index]&section_bit(PID_STORE_SECTION_DIRECTIONS)))return 0;
    *directions=saved.axis[index].directions;
    return 1;
}
int PIDStore_GetAxisSettings(uint8_t axis,PIDStore_AxisSettings *settings){
    const int index=index_of(axis);
    if(!settings||index<0||!(saved.sections[index]&~section_bit(PID_STORE_SECTION_PID)))return 0;
    *settings=saved.axis[index];
    return 1;
}
uint8_t PIDStore_SavedSections(uint8_t axis){
    const int index=index_of(axis);
    return index<0?0u:saved.sections[index];
}
uint8_t PIDStore_LoadedSections(uint8_t axis){
    const int index=index_of(axis);
    return index<0?0u:loaded_sections[index];
}

static int write_cell(uint8_t slot,unsigned offset,uint32_t cell[16],uint32_t generation){
    uint32_t verify[16];
    seal_cell(cell,generation);
    if(!PIDFlash_Program(slot,offset,cell)||
       !PIDFlash_ReadAt(slot,offset,verify,PID_FLASH_WORD_BYTES)||
       memcmp(cell,verify,PID_FLASH_WORD_BYTES))return 0;
    if(!PIDFlash_Program(slot,offset+PID_FLASH_WORD_BYTES,cell+8)||
       !PIDFlash_ReadAt(slot,offset,verify,sizeof(verify))||memcmp(cell,verify,sizeof(verify)))return 0;
    return 1;
}

static int write_section(uint8_t slot,unsigned cursor,unsigned index,uint8_t section,
                         uint32_t generation,const uint32_t payload[6]){
    uint32_t cell[16]={0};
    cell[0]=record_key(index,section);cell[1]=generation;
    memcpy(cell+2,payload,6u*sizeof(payload[0]));
    return write_cell(slot,cell_offset(cursor),cell,generation);
}

static int activate_sector(uint8_t slot,const PIDStore_Config *config,uint32_t generation,
                           unsigned *next){
    uint32_t header[16]={0};
    unsigned cursor=0u;
    const int have_roll_hold=(config->sections[0]|config->sections[1])&section_bit(PID_STORE_SECTION_ROLL_HOLD);
    const unsigned section_count=have_roll_hold?PID_STORE_SECTION_ROLL_HOLD:PID_STORE_SECTION_DIRECTIONS;
    if(!PIDFlash_Erase(slot))return 0;
    for(unsigned index=0u;index<2u;++index){
        for(uint8_t section=PID_STORE_SECTION_PID;section<=section_count;++section){
            if(!(config->sections[index]&section_bit(section)))continue;
            uint32_t payload[6];
            if(!encode_payload(section,config->pid[index],&config->axis[index],payload)||
               !write_section(slot,cursor,index,section,generation,payload))return 0;
            ++cursor;
        }
    }
    header[0]=PID_JOURNAL_MAGIC;header[1]=have_roll_hold?PID_JOURNAL_VERSION_ROLL_HOLD:PID_JOURNAL_VERSION;
    header[2]=generation;header[3]=config->sections[0]|((uint32_t)config->sections[1]<<section_count);
    if(!write_cell(slot,0u,header,generation))return 0;
    *next=cursor;
    return 1;
}

int PIDStore_SaveSection(uint8_t axis,uint8_t section,const float pid[6],
                         const PIDStore_AxisSettings *settings){
    const int index=index_of(axis);
    uint32_t payload[6],current[6];
    if(index<0||!encode_payload(section,pid,settings,payload))return PID_STORE_INVALID;
    if(!PIDFlash_LayoutValid())return PID_STORE_LAYOUT_ERROR;
    if(journal_active&&!journal_uncertain&&(saved.sections[index]&section_bit(section))&&
       encode_payload(section,saved.pid[index],&saved.axis[index],current)&&
       !memcmp(payload,current,sizeof(payload)))return PID_STORE_UNCHANGED;

    PIDStore_Config next=saved;
    if(!load_section(&next,(unsigned)index,section,payload))return PID_STORE_INVALID;
    const uint32_t generation=state.generation+(journal_uncertain?2u:1u);
    const int rollover=!journal_active||journal_uncertain||journal_next>=PID_STORE_JOURNAL_CAPACITY;
    const uint8_t slot=rollover?(state.slot==0u?1u:0u):state.slot;
    unsigned cursor=journal_next;
    if(rollover?!activate_sector(slot,&next,generation,&cursor):
       !write_section(slot,cursor,(unsigned)index,section,generation,payload)){
        /* The seal may have reached Flash even if verification failed. Do not
         * append another record in this sector until it has been rescanned.
         * In this session, a retry writes a replacement sector from known data. */
        if(!rollover)journal_uncertain=1u;
        state.bad_slots|=(uint8_t)(1u<<slot);state.hal_error=PIDFlash_LastError();
        return PID_STORE_IO_ERROR;
    }
    journal_next=rollover?cursor:cursor+1u;
    journal_active=1u;journal_uncertain=0u;
    saved=next;state.saved_mask=pid_mask(&saved);state.generation=generation;
    state.slot=slot;state.health=PID_STORE_HEALTH_OK;state.hal_error=0u;
    if(rollover)state.bad_slots&=(uint8_t)~(1u<<slot);
    return PID_STORE_OK;
}

/* Legacy writers remain available for constructing compatibility records.
 * They cannot replace an active journal or overwrite its independent data. */
static int save_axis(uint8_t axis,const float pid[6],const PIDStore_Directions *directions,const PIDStore_AxisSettings *settings){
    uint32_t record[PID_STORE_RECORD_BYTES/4u],verify[PID_STORE_RECORD_BYTES/4u];
    PIDStore_Config next,decoded;unsigned i;int index=index_of(axis),same=1;uint8_t slot;
    if(journal_active||index<0||!pid||!valid_pid(pid)||(directions&&!valid_directions(*directions))||
       (settings&&(!valid_axis_coordinates(settings)||!valid_protection(settings))))return PID_STORE_INVALID;
    if(!PIDFlash_LayoutValid())return PID_STORE_LAYOUT_ERROR;
    next=saved;
    if(settings){
        next.axis[index]=*settings;
        next.coordinates_mask|=(uint8_t)(1u<<axis);
    }else if(directions){
        if((saved.coordinates_mask&(1u<<axis))&&pack_directions(*directions)!=pack_directions(saved.axis[index].directions))
            return PID_STORE_INVALID;
        next.axis[index].directions=*directions;
    }
    if(state.saved_mask&(1u<<axis)){
        uint32_t old_words[3]={0},new_words[3]={0};
        for(i=0;i<6u;++i)if(pid[i]!=saved.pid[index][i])same=0;
        encode_axis_words(old_words,&saved.axis[index],saved.coordinates_mask&(1u<<axis));
        encode_axis_words(new_words,&next.axis[index],next.coordinates_mask&(1u<<axis));
        if(same&&!memcmp(old_words,new_words,sizeof(old_words))&&
           saved.axis[index].protection_flags==next.axis[index].protection_flags&&
           !memcmp(saved.axis[index].protection_threshold,next.axis[index].protection_threshold,
                   sizeof(next.axis[index].protection_threshold)))return PID_STORE_UNCHANGED;
    }
    for(i=0;i<6u;++i)next.pid[index][i]=pid[i]==0.0f?0.0f:pid[i];
    const int have_protection=next.axis[0].protection_flags||next.axis[1].protection_flags;
    const unsigned record_bytes=have_protection?PID_STORE_RECORD_BYTES:PID_STORE_LEGACY_RECORD_BYTES;
    const unsigned crc_word=have_protection?PID_PROTECTION_CRC_WORD:PID_LEGACY_CRC_WORD;
    const unsigned body_bytes=(crc_word+1u)*4u;
    uint32_t *const seal=record+crc_word+1u;
    memset(record,0,sizeof(record));record[0]=PID_MAGIC;record[2]=record_bytes;record[3]=state.generation+1u;record[4]=state.saved_mask|(1u<<axis);
    memcpy(record+5,next.pid,sizeof(next.pid));
    if(next.coordinates_mask){
        record[1]=have_protection?PID_STORE_FORMAT_PROTECTION:PID_STORE_FORMAT_AXIS_SETTINGS;
        encode_axis_words(record+17,&next.axis[0],next.coordinates_mask&1u);
        encode_axis_words(record+20,&next.axis[1],next.coordinates_mask&4u);
    }else{
        record[17]=pack_directions(next.axis[0].directions);record[18]=pack_directions(next.axis[1].directions);
        record[1]=(record[17]||record[18])?PID_STORE_FORMAT_DIRECTIONS:PID_STORE_FORMAT;
    }
    if(have_protection){
        encode_protection_words(record+PID_PROTECTION_WORD,&next.axis[0]);
        encode_protection_words(record+PID_PROTECTION_WORD+3u,&next.axis[1]);
    }
    record[crc_word]=crc32(record,crc_word*4u);
    seal[0]=PID_COMMIT;seal[1]=~PID_COMMIT;seal[2]=record[3];seal[3]=~record[3];seal[4]=record[crc_word];seal[5]=~record[crc_word];
    slot=state.slot==0u?1u:0u;
    if(!PIDFlash_Erase(slot))goto fail;
    for(i=0;i<body_bytes;i+=32u)if(!PIDFlash_Program(slot,i,record+i/4u))goto fail;
    /* The commit Flash-word is written only after the body is readable and valid. */
    if(!PIDFlash_Read(slot,verify,record_bytes)||!decode(verify,0,&decoded)||memcmp(record,verify,body_bytes))goto fail;
    if(!PIDFlash_Program(slot,body_bytes,seal)||!PIDFlash_Read(slot,verify,record_bytes)||
       !decode(verify,1,&decoded)||memcmp(record,verify,record_bytes))goto fail;
    saved=decoded;state.saved_mask=(uint8_t)record[4];state.generation=record[3];state.slot=slot;state.health=PID_STORE_HEALTH_OK;state.bad_slots&=(uint8_t)~(1u<<slot);state.hal_error=0;
    return PID_STORE_OK;
fail:
    state.bad_slots|=(uint8_t)(1u<<slot);state.hal_error=PIDFlash_LastError();return PID_STORE_IO_ERROR;
}
int PIDStore_SaveAxisConfig(uint8_t axis,const float pid[6],const PIDStore_Directions *directions){
    return save_axis(axis,pid,directions,0);
}
int PIDStore_SaveAxisSettings(uint8_t axis,const float pid[6],const PIDStore_AxisSettings *settings){
    return save_axis(axis,pid,0,settings);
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
int PIDFlash_Read(uint8_t slot,uint32_t *record,unsigned bytes){
    return PIDFlash_ReadAt(slot,0u,record,bytes);
}
int PIDFlash_ReadAt(uint8_t slot,unsigned offset,uint32_t *record,unsigned bytes){
    FLASH_CRCInitTypeDef crc={0};uint32_t result,flags,base;HAL_StatusTypeDef rc;unsigned i;
    if(slot>1u||!record||!bytes||(offset&(PID_FLASH_WORD_BYTES-1u))||
       (bytes&(PID_FLASH_WORD_BYTES-1u))||bytes>PID_JOURNAL_BYTES||
       offset>PID_JOURNAL_BYTES-bytes||!PIDFlash_LayoutValid())return 0;
    base=address(slot)+offset;
    if(HAL_FLASH_Unlock()!=HAL_OK){port_error=HAL_FLASH_GetError();return 0;}
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
    /* Use the Flash controller's own read/ECC path first. A CPU memcpy of a torn
     * H7 Flash-word can BusFault before a software CRC gets a chance to reject it. */
    crc.TypeCRC=FLASH_CRC_ADDR;crc.BurstSize=FLASH_CRC_BURST_SIZE_4;crc.Bank=FLASH_BANK_2;crc.CRCStartAddr=base;crc.CRCEndAddr=base+bytes-1u;
    rc=HAL_FLASHEx_ComputeCRC(&crc,&result);flags=FLASH->SR2;
    if(rc!=HAL_OK||(flags&FLASH_SR_DBECCERR)){port_error=HAL_FLASH_GetError()|flags;__HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);HAL_FLASH_Lock();return 0;}
    HAL_FLASH_Lock();
    if(SCB->CCR&SCB_CCR_DC_Msk)SCB_InvalidateDCache_by_Addr((uint32_t *)base,bytes);
    __DSB();for(i=0;i<bytes/4u;++i)record[i]=((volatile uint32_t *)base)[i];__DSB();return 1;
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
    if(slot>1u||!word||offset>PID_JOURNAL_BYTES-PID_FLASH_WORD_BYTES||
       (offset&(PID_FLASH_WORD_BYTES-1u))||!PIDFlash_LayoutValid())return 0;
    memcpy(buffer,word,PID_FLASH_WORD_BYTES);
    if(HAL_FLASH_Unlock()!=HAL_OK){port_error=HAL_FLASH_GetError();return 0;}
    __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_ALL_ERRORS_BANK2);
    rc=HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,address(slot)+offset,(uint32_t)buffer);port_error=rc==HAL_OK?0:HAL_FLASH_GetError();HAL_FLASH_Lock();return rc==HAL_OK;
}
#endif
