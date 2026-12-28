#include "turntable_wire.h"
#include <string.h>
#include <math.h>

static uint16_t read_le16(const uint8_t *p){return (uint16_t)(p[0]|((uint16_t)p[1]<<8));}
static uint32_t read_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int32_t read_signed_le32(const uint8_t *p)
{
    const uint32_t bits=read_le32(p);
    return (int32_t)((bits&0x80000000u)?(int64_t)bits-0x100000000LL:(int64_t)bits);
}
static int32_t read_c3_limit(const uint8_t *p,uint8_t selector)
{
    /* Signed phase of one turn. Round toward the permitted travel interval. */
    const int64_t turn=0x100000000LL;
    int64_t scaled=(int64_t)read_signed_le32(p)*36000000LL;
    if(selector==TT_LIMIT_C3_UPPER&&scaled<0)scaled-=turn-1;
    if(selector==TT_LIMIT_C3_LOWER&&scaled>0)scaled+=turn-1;
    return (int32_t)(scaled/turn);
}
static void put_le16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void put_le32(uint8_t *p,uint32_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);}
static void put_float(uint8_t *p,float f){uint32_t u;memcpy(&u,&f,4);put_le32(p,u);}
static float read_scaled(const uint8_t *p){return (float)((double)read_signed_le32(p)/100000.0);}
static float read_float(const uint8_t *p){uint32_t u=read_le32(p);float f;memcpy(&f,&u,4);return f;}
static uint8_t sum(const uint8_t *p,unsigned begin,unsigned end){uint8_t v=0;unsigned i;for(i=begin;i<end;++i)v=(uint8_t)(v+p[i]);return v;}
static int opcode(uint8_t c){return c==0||c==0x61||c==0x62||c==0x63||c==0x64||c==0x65||c==0x67||c==0x68||c==0x69||c==0x70;}
static void drop(TT_Parser *p){if(p->size){--p->size;memmove(p->data,p->data+1,p->size);++p->discarded;}}
void TT_ParserInit(TT_Parser *p){memset(p,0,sizeof(*p));}
int TT_Feed(TT_Parser *p,uint8_t byte,TT_Event *e){
    unsigned length,i;uint8_t id;
    if(p->size>=sizeof(p->data))drop(p);
    p->data[p->size++]=byte;
    for(;;){
        if(p->size<2)return 0;
        if(p->data[0]!=0xa5||p->data[1]!=0xa5){drop(p);continue;}
        if(p->size<3)return 0;
        id=p->data[2];length=opcode(id)?32u:(id==0xc6||id==0xd1||id==0xd3?24u:((id==0xd2||id==0xd4)?12u:((id==0xc1||id==0xd5||id==0xd6)?20u:0u)));
        if(id==0xc7)length=TT_ZERO_REQUEST_SIZE;
        if(id==0xc3)length=TT_LIMIT_C3_SIZE;
        if(id==0xc4)length=TT_PROTECTION_C4_SIZE;
        if(id==0xc5)length=TT_FILTER_C5_SIZE;
        if(id==0xd9)length=TT_LIMIT_REQUEST_SIZE;
        if(id==0xdb)length=TT_PROTECTION_QUERY_SIZE;
        if(id==0xc8||id==0xc9)length=TT_DIRECTION_CONFIG_SIZE;
        if(id==0xdd)length=TT_DIRECTION_QUERY_SIZE;
        if(id==0xe0){
            if(p->size<4u)return 0;
            if(p->data[3]==7u)length=TT_ROLL_HOLD_ENGAGE_REQUEST_SIZE;
            else if(p->data[3]==6u)length=TT_ROLL_HOLD_PREVIEW_REQUEST_SIZE;
            else if(p->data[3]==5u)length=TT_ROLL_HOLD_TUNING_REQUEST_SIZE;
            else length=p->data[3]==4u?TT_ROLL_HOLD_WIDE_REQUEST_SIZE:TT_ROLL_HOLD_REQUEST_SIZE;
        }
        if(id==0xe2)length=TT_DIGITAL_QUERY_SIZE;
        if(id==0xe6)length=TT_DIR_PROBE_REQUEST_SIZE;
        if(id==0xe7)length=TT_FILTER_QUERY_SIZE;
        if(!length){drop(p);continue;}
        if(p->size<length)return 0;
        if(id==0xc1){uint8_t x=0;for(i=2;i<=16;++i)x^=p->data[i];
            if(p->data[3]!=1||p->data[4]!=20||p->data[5]!=0||x!=p->data[17]||p->data[18]!=0xaa||p->data[19]!=0xbb){++p->bad_checksum;drop(p);continue;}
        }else if(id==0xc3||id==0xc4||id==0xc5||id==0xc7){
            if(sum(p->data,2u,15u)!=p->data[15]){++p->bad_checksum;drop(p);continue;}
        }else if(id==0xc8||id==0xc9){
            if(sum(p->data,2u,11u)!=p->data[11]){++p->bad_checksum;drop(p);continue;}
        }else if(sum(p->data,opcode(id)?0u:2u,length-1)!=p->data[length-1]){++p->bad_checksum;drop(p);continue;}
        memset(e,0,sizeof(*e));e->kind=id;
        if(opcode(id)){
            if(!opcode(p->data[11])||!opcode(p->data[20])||p->data[29]||p->data[30]){drop(p);continue;}
            e->kind=0;for(i=0;i<3;++i){unsigned b=2+i*9;e->command[i].opcode=p->data[b];e->command[i].p1=read_scaled(p->data+b+1);e->command[i].p2=read_scaled(p->data+b+5);}
        }else{
            const uint8_t protocol=p->data[3];
            const uint8_t max_protocol=id==0xe0u?7u:(id==0xd6u?2u:1u);
            if(!protocol||protocol>max_protocol||p->data[4]!=length||p->data[5]!=0){drop(p);continue;}
            if(id==0xc6||id==0xd3){e->axis=p->data[6];e->selector=p->data[7];for(i=0;i<3;++i)e->pid[i]=id==0xc6?(float)((double)read_le32(p->data+8+i*4)/100.0):read_float(p->data+8+i*4);}
            else if(id==0xd1){e->axis=p->data[6];e->selector=p->data[7];e->value=read_float(p->data+8);if(!isfinite(e->value)){drop(p);continue;}}
            else if(id==0xd2){e->enabled=p->data[6];e->rate=p->data[7];e->selector=p->data[8];if((e->selector!=0u&&e->selector!=0xd7u)||p->data[9]||p->data[10]){drop(p);continue;}}
            else if(id==0xc3){
                e->selector=p->data[8];
                if(p->data[7]>1u||(e->selector!=TT_LIMIT_C3_UPPER&&e->selector!=TT_LIMIT_C3_LOWER)||
                   p->data[13]||p->data[14]||p->data[16]||p->data[17]||p->data[18]||p->data[19]){
                    drop(p);continue;
                }
                e->axis=p->data[6];e->enabled=p->data[7];
                const int32_t bound=read_c3_limit(p->data+9,e->selector);
                if(e->selector==TT_LIMIT_C3_UPPER)e->limit_upper=bound;
                else e->limit_lower=bound;
            }
            else if(id==0xc4){
                if(p->data[7]>1u||p->data[8]<TT_PROTECTION_POSITION_ERROR||
                   p->data[8]>TT_PROTECTION_ACCELERATION||p->data[13]||p->data[14]||
                   p->data[16]||p->data[17]||p->data[18]||p->data[19]){
                    drop(p);continue;
                }
                e->axis=p->data[6];e->enabled=p->data[7];e->selector=p->data[8];
                e->protection_threshold=read_le32(p->data+9);
            }
            else if(id==0xc5){
                if(p->data[7]>1u||(p->data[8]!=TT_FILTER_LPF&&p->data[8]!=TT_FILTER_NOTCH)||
                   p->data[13]||p->data[14]||p->data[16]||p->data[17]||p->data[18]||p->data[19]){
                    drop(p);continue;
                }
                e->axis=p->data[6];e->enabled=p->data[7];e->selector=p->data[8];
                e->filter_freq_hz=read_le32(p->data+9);
                if(e->filter_freq_hz>TT_FILTER_WIRE_MAX_HZ){drop(p);continue;}
            }
            else if(id==0xe7){
                e->axis=p->data[6];
                e->filter_request_id=(uint16_t)(p->data[7]|((uint16_t)p->data[8]<<8));
                if(p->data[9]||p->data[10]){drop(p);continue;}
            }
            else if(id==0xd9){
                e->axis=p->data[6];e->selector=p->data[7];
                e->limit_lower=read_signed_le32(p->data+8);
                e->limit_upper=read_signed_le32(p->data+12);
                e->limit_request_id=(uint16_t)(p->data[16]|((uint16_t)p->data[17]<<8));
                if(e->selector>TT_LIMIT_DISABLE||e->limit_request_id==0u||p->data[18]||
                   (e->selector!=TT_LIMIT_SET&&(e->limit_lower||e->limit_upper))){
                    drop(p);continue;
                }
            }
            else if(id==0xdb){
                e->axis=p->data[6];
                e->protection_request_id=(uint16_t)(p->data[7]|((uint16_t)p->data[8]<<8));
                if(e->protection_request_id==0u||p->data[9]||p->data[10]){
                    drop(p);continue;
                }
            }
            else if(id==0xc8||id==0xc9){
                uint8_t reserved=(uint8_t)(p->data[8]|p->data[9]|p->data[10]);
                for(i=12u;i<TT_DIRECTION_CONFIG_SIZE;++i)reserved|=p->data[i];
                if(reserved){drop(p);continue;}
                e->axis=p->data[6];e->selector=p->data[7];
            }
            else if(id==0xdd){
                e->axis=p->data[6];
                e->direction_request_id=(uint16_t)(p->data[7]|((uint16_t)p->data[8]<<8));
                if(!e->direction_request_id||p->data[9]||p->data[10]){drop(p);continue;}
            }
            else if(id==0xe0){
                const uint8_t action=p->data[6],direction=p->data[7],axis=p->data[8];
                const uint8_t gain_protocol=protocol>=2u;
                const uint8_t wide=protocol>=4u;
                const uint8_t attitude=gain_protocol&&!wide?(uint8_t)(p->data[9]&1u):p->data[9];
                const uint16_t kp=wide?read_le16(p->data+12):(gain_protocol?(uint16_t)(p->data[9]>>1):0u);
                const uint16_t rate_limit=wide?read_le16(p->data+10):p->data[10];
                const unsigned max_rate=wide?TT_ROLL_HOLD_RATE_MAX_TENTHS:
                    (protocol==3u?TT_ROLL_HOLD_RATE_V3_MAX_TENTHS:TT_ROLL_HOLD_RATE_LEGACY_MAX_TENTHS);
                const unsigned max_kp=wide?TT_ROLL_HOLD_KP_MAX_TENTHS:
                    (protocol==3u?TT_ROLL_HOLD_KP_V3_MAX_TENTHS:TT_ROLL_HOLD_KP_LEGACY_MAX_TENTHS);
                if(protocol>=5u){
                    const TT_RollHoldTuning tuning={read_le16(p->data+14),read_le16(p->data+16),
                                                    read_le16(p->data+18),read_le16(p->data+20),
                                                    protocol>=6u?p->data[22]:0u,
                                                    protocol>=7u?read_le16(p->data+23):0u};
                    if(axis>1u||attitude>TT_ROLL_HOLD_PITCH||
                       (action==TT_ROLL_HOLD_START?(direction!=1u&&direction!=2u):(direction!=0u||attitude!=0u))||
                       (action==TT_ROLL_HOLD_QUERY?(axis||rate_limit||kp||tuning.boost_tenths||
                            tuning.accel_tenths||tuning.brake_tenths||tuning.slew_tenths||
                            tuning.preview_ms||tuning.engage_speed_tenths):
                        ((action!=TT_ROLL_HOLD_START&&action!=TT_ROLL_HOLD_UPDATE)||
                         !rate_limit||rate_limit>max_rate||!kp||kp>max_kp||
                         tuning.boost_tenths>TT_ROLL_HOLD_TUNING_MAX_TENTHS||
                         tuning.accel_tenths>TT_ROLL_HOLD_TUNING_MAX_TENTHS||
                         tuning.brake_tenths>TT_ROLL_HOLD_TUNING_MAX_TENTHS||
                         tuning.slew_tenths>TT_ROLL_HOLD_TUNING_MAX_TENTHS||
                         tuning.preview_ms>TT_ROLL_HOLD_PREVIEW_MAX_MS||
                         tuning.engage_speed_tenths>TT_ROLL_HOLD_ENGAGE_SPEED_MAX_TENTHS))){
                        drop(p);continue;
                    }
                    e->roll_hold_tuning=tuning;
                }else if(action>TT_ROLL_HOLD_STOP||axis>1u||attitude>TT_ROLL_HOLD_PITCH||
                   rate_limit>max_rate||
                   (action==TT_ROLL_HOLD_QUERY&&axis!=0u)||
                   (action!=TT_ROLL_HOLD_START&&(attitude!=TT_ROLL_HOLD_ROLL||rate_limit!=0u))||
                   (action==TT_ROLL_HOLD_START?(direction!=1u&&direction!=2u):direction!=0u)||
                   (gain_protocol&&(action==TT_ROLL_HOLD_STOP||
                    (action==TT_ROLL_HOLD_START?(kp==0u||kp>max_kp):kp!=0u)))){
                    drop(p);continue;
                }
                e->axis=axis==1u?1u:3u;e->selector=action;e->enabled=direction;e->attitude=attitude;
                e->roll_hold_rate_tenths=rate_limit;
                e->roll_hold_protocol=protocol;e->roll_hold_kp_tenths=kp;
            }
            else if(id==0xc7){
                /* Explicit one-click extension: the numeric field carries a request ID. */
                if(p->data[7]!=1u||p->data[8]!=1u||p->data[11]||p->data[12]||
                   p->data[13]!=1u||p->data[14]||p->data[16]||p->data[17]||p->data[18]||p->data[19]){
                    drop(p);continue;
                }
                e->axis=p->data[6];
                e->zero_request_id=(uint16_t)(p->data[9]|((uint16_t)p->data[10]<<8));
            }
            else if(id==0xe2){
                if(p->data[6]||p->data[7]||p->data[8]||p->data[9]||p->data[10]){
                    drop(p);continue;
                }
            }
            else if(id==0xe6){
                if(p->data[7]>2u||p->data[10]){
                    drop(p);continue;
                }
                e->axis=p->data[6];e->selector=p->data[7];
                e->direction_request_id=(uint16_t)(p->data[8]|((uint16_t)p->data[9]<<8));
            }
            else if(id==0xd4){e->axis=p->data[6];e->selector=p->data[7];}
            else if(id==0xd6){e->axis=p->data[6];e->selector=p->data[7];
                e->storage_token=read_le32(p->data+8);
                e->storage_revision=read_le32(p->data+12);
                e->storage_protocol=protocol;
                if(p->data[16]||p->data[17]||p->data[18]){drop(p);continue;}
            }
            else if(id==0xd5){e->axis=p->data[6];e->selector=p->data[7];
                e->capture_id=read_le32(p->data+8);
                e->capture_index=(uint16_t)(p->data[12]|((uint16_t)p->data[13]<<8));e->capture_mode=p->data[14];
                if(p->data[15]||p->data[16]||p->data[17]||p->data[18]){drop(p);continue;}
            }
            /* C1只识别并计数，由应用层明确拒绝运行期重配置。 */
        }
        p->size=(uint16_t)(p->size-length);if(p->size)memmove(p->data,p->data+length,p->size);++p->valid;return 1;
    }
}
void TT_EncodeFeedback(uint8_t out[TT_FEEDBACK_SIZE],const TT_Feedback *d){unsigned i;memset(out,0,44);out[0]=out[1]=0xa5;
    for(i=0;i<3;++i){out[4+i]=d->status[i];put_le32(out+7+i*4,d->position[i]);put_le32(out+19+i*4,(uint32_t)d->mean_velocity[i]);put_le32(out+31+i*4,(uint32_t)d->auxiliary[i]);}
    out[43]=sum(out,0,43);
}
void TT_EncodeDebug(uint8_t out[TT_DEBUG_SIZE],const TT_Debug *d){unsigned i;memset(out,0,TT_DEBUG_SIZE);out[0]=out[1]=0xa5;out[2]=0xd0;out[3]=2;put_le16(out+4,TT_DEBUG_SIZE);
    put_le32(out+6,d->tick);put_le32(out+10,d->sequence);
    for(i=0;i<3;++i){put_le32(out+14+i*4,d->raw_position[i]);put_float(out+26+i*4,d->velocity[i]);}
    put_float(out+38,d->target);put_float(out+42,d->command);put_float(out+46,d->reference_position);put_float(out+50,d->reference_velocity);put_float(out+54,d->output);
    out[58]=d->zone;out[59]=d->busy;out[60]=d->in_position;out[61]=d->watchdog;out[62]=d->enabled;
    put_le16(out+63,d->encoder_status);put_le16(out+65,d->encoder_errors);put_le16(out+67,d->sample_sequence);
    out[69]=d->last_error;out[70]=d->rejected_low_byte;
    put_float(out+71,d->vmax);put_float(out+75,d->acc);put_float(out+79,d->dec);put_float(out+83,d->jerk);
    out[TT_DEBUG_SIZE-1u]=sum(out,2,TT_DEBUG_SIZE-1u);
}
void TT_EncodeDebugAxis(uint8_t out[TT_DEBUG_AXIS_SIZE],const TT_Debug *d,uint8_t axis){
    TT_EncodeDebug(out,d);out[3]=3;put_le16(out+4,TT_DEBUG_AXIS_SIZE);out[87]=axis;
    out[88]=sum(out,2,88);
}

void TT_EncodeParameters(uint8_t out[TT_PARAM_SIZE],const TT_Parameters *p){
    unsigned i;memset(out,0,TT_PARAM_SIZE);out[0]=out[1]=0xa5;out[2]=0xd4;out[3]=2;put_le16(out+4,TT_PARAM_SIZE);
    out[6]=p->axis;put_le32(out+8,p->tick);put_le32(out+12,p->revision);
    for(i=0;i<14;++i)put_float(out+16+i*4,p->value[i]);
    out[72]=p->shape;out[73]=p->capture_state;put_le16(out+74,p->capture_count);put_le32(out+76,p->capture_id);
    put_le16(out+80,TT_CAPTURE_CAPACITY);put_le16(out+82,1000);out[85]=p->capture_axis;out[86]=p->last_error;
    out[84]=p->enabled;out[87]=sum(out,2,87);
}
unsigned TT_EncodeCapture(uint8_t out[TT_CAPTURE_MAX_FRAME],const TT_Parameters *p,
    uint32_t id,uint16_t first,uint16_t total,uint16_t trigger,const TT_CaptureSample *records,uint8_t count,
    uint8_t subtype){
    unsigned i,j,offset=first==0?88u:32u,length=offset+count*TT_CAPTURE_RECORD_SIZE+1u;
    if(!count||count>TT_CAPTURE_CHUNK_RECORDS||length>TT_CAPTURE_MAX_FRAME)return 0;
    memset(out,0,length);out[0]=out[1]=0xa5;out[2]=0xd5;out[3]=2;put_le16(out+4,(uint16_t)length);
    out[6]=p->axis;out[7]=subtype;put_le32(out+8,id);put_le16(out+12,first);out[14]=count;out[15]=(uint8_t)((first==0?1u:0u)|(p->shape?2u:0u));
    put_le16(out+16,total);put_le16(out+18,1);put_le32(out+20,p->revision);put_le16(out+24,trigger);put_le32(out+28,records[0].tick-first);
    if(first==0){for(j=0;j<14;++j)put_float(out+32+j*4,p->value[j]);}
    for(i=0;i<count;++i){const TT_CaptureSample *r=&records[i];unsigned b=offset+i*TT_CAPTURE_RECORD_SIZE;
        put_le32(out+b,r->tick);put_le32(out+b+4,r->raw_position);put_le16(out+b+8,r->sample_seq);put_le16(out+b+10,r->flags);
        for(j=0;j<10;++j)put_float(out+b+12+j*4,r->value[j]);}
    out[length-1]=sum(out,2,length-1);return length;
}

void TT_EncodeStorage(uint8_t out[TT_STORAGE_SIZE],const TT_StorageStatus *s){
    unsigned i;memset(out,0,TT_STORAGE_SIZE);out[0]=out[1]=0xa5;out[2]=0xd6;out[3]=2;put_le16(out+4,TT_STORAGE_SIZE);
    const uint8_t format=(s->format==2u||s->format==3u)?s->format:1u;
    out[6]=s->axis;out[7]=s->result;put_le32(out+8,s->token);put_le32(out+12,s->generation);out[16]=s->saved_mask;out[17]=s->loaded_mask;out[18]=s->busy;out[19]=s->health;out[20]=s->slot;out[21]=s->operation;put_le16(out+22,format);
    for(i=0;i<6u;++i)put_float(out+24+i*4,s->pid[i]);
    put_le32(out+48,s->boot_generation);put_le32(out+52,s->hal_error);put_le32(out+56,s->revision);out[60]=s->bad_slots;
    if(format>=2u){
        const uint8_t section_mask=format==3u?0x3fu:0x1fu;
        out[61]=s->saved_sections&section_mask;out[62]=s->loaded_sections&section_mask;
    }
    out[63]=sum(out,2,63);
}

void TT_EncodeZeroReply(uint8_t out[TT_ZERO_REPLY_SIZE],const TT_ZeroReply *reply)
{
    out[0]=out[1]=0xa5;out[2]=0xd8;out[3]=1;
    put_le16(out+4,TT_ZERO_REPLY_SIZE);
    out[6]=reply->axis;out[7]=reply->result;
    put_le16(out+8,reply->request_id);
    out[10]=sum(out,2u,10u);
}

void TT_EncodeLimitReply(uint8_t out[TT_LIMIT_REPLY_SIZE],const TT_LimitReply *reply)
{
    memset(out,0,TT_LIMIT_REPLY_SIZE);
    out[0]=out[1]=0xa5;out[2]=0xda;out[3]=1;
    put_le16(out+4,TT_LIMIT_REPLY_SIZE);
    out[6]=reply->axis;out[7]=reply->result;
    out[8]=reply->flags;out[9]=reply->alarm;
    put_le32(out+10,(uint32_t)reply->limit_lower);
    put_le32(out+14,(uint32_t)reply->limit_upper);
    put_le16(out+18,reply->request_id);
    out[TT_LIMIT_REPLY_SIZE-1u]=sum(out,2u,TT_LIMIT_REPLY_SIZE-1u);
}

void TT_EncodeProtectionReply(uint8_t out[TT_PROTECTION_REPLY_SIZE],const TT_ProtectionReply *reply)
{
    memset(out,0,TT_PROTECTION_REPLY_SIZE);
    out[0]=out[1]=0xa5;out[2]=0xdc;out[3]=1;
    put_le16(out+4,TT_PROTECTION_REPLY_SIZE);
    out[6]=reply->axis;out[7]=reply->result;
    out[8]=reply->flags;out[9]=reply->alarm;
    for(unsigned i=0u;i<3u;++i)put_le32(out+10u+4u*i,reply->threshold[i]);
    put_le16(out+22,reply->request_id);
    if(reply->alarm>=TT_PROTECTION_POSITION_ERROR&&reply->alarm<=TT_PROTECTION_ACCELERATION)
        put_le32(out+24,reply->trip_value);
    out[TT_PROTECTION_REPLY_SIZE-1u]=sum(out,2u,TT_PROTECTION_REPLY_SIZE-1u);
}

void TT_EncodeDirectionReply(uint8_t out[TT_DIRECTION_REPLY_SIZE],const TT_DirectionReply *reply)
{
    memset(out,0,TT_DIRECTION_REPLY_SIZE);
    out[0]=out[1]=0xa5;out[2]=0xde;out[3]=1;
    put_le16(out+4,TT_DIRECTION_REPLY_SIZE);
    out[6]=reply->axis;out[7]=reply->result;out[8]=reply->operation;
    out[9]=reply->da;out[10]=reply->measurement;out[11]=reply->rearm_blocked;
    put_le16(out+12,reply->request_id);
    out[15]=sum(out,2u,15u);
}

void TT_EncodeOvershootReport(uint8_t out[TT_OVERSHOOT_REPORT_SIZE],const TT_OvershootReport *report)
{
    memset(out,0,TT_OVERSHOOT_REPORT_SIZE);
    out[0]=out[1]=0xa5;out[2]=0xdf;out[3]=1;
    put_le16(out+4,TT_OVERSHOOT_REPORT_SIZE);
    out[6]=report->axis;out[7]=report->state;
    put_le32(out+8,report->move_id);
    put_le32(out+12,report->target_1e5);
    put_le32(out+16,report->peak_1e7);
    out[23]=sum(out,2u,23u);
}

uint8_t TT_EncodeRollHoldStatus(uint8_t *out,const TT_RollHoldStatus *status)
{
    /* An out-of-range legacy reply would misstate the current setting. */
    const uint8_t engage=(uint8_t)(status->protocol==7u);
    const uint8_t preview=(uint8_t)(engage||status->protocol==6u);
    const uint8_t tuning=(uint8_t)(preview||status->protocol==5u);
    const uint8_t wide=(uint8_t)(tuning||status->protocol==4u||
        status->rate_limit_tenths>TT_ROLL_HOLD_RATE_V3_MAX_TENTHS||
        status->kp_tenths>TT_ROLL_HOLD_KP_V3_MAX_TENTHS);
    const uint8_t extended=(uint8_t)(status->protocol>=3u||
        status->rate_limit_tenths>TT_ROLL_HOLD_RATE_LEGACY_MAX_TENTHS||
        status->kp_tenths>TT_ROLL_HOLD_KP_LEGACY_MAX_TENTHS);
    const uint8_t protocol=engage?7u:(preview?6u:(tuning?5u:(wide?4u:(extended?3u:(status->protocol==2u?2u:1u)))));
    const uint8_t length=engage?TT_ROLL_HOLD_ENGAGE_STATUS_SIZE:
        (preview?TT_ROLL_HOLD_PREVIEW_STATUS_SIZE:(tuning?TT_ROLL_HOLD_TUNING_STATUS_SIZE:
        (wide?TT_ROLL_HOLD_WIDE_STATUS_SIZE:(extended?TT_ROLL_HOLD_EXTENDED_STATUS_SIZE:
         (protocol==2u?TT_ROLL_HOLD_GAIN_STATUS_SIZE:TT_ROLL_HOLD_STATUS_SIZE)))));
    out[0]=out[1]=0xa5;out[2]=0xe1;out[3]=protocol;
    put_le16(out+4,length);
    out[6]=status->state;out[7]=status->reason;
    put_le32(out+8,status->tick);
    put_float(out+12,status->roll_deg);
    put_float(out+16,status->command_dps);
    out[20]=status->nav_status;
    out[21]=tuning?status->flags:(uint8_t)(status->flags&~TT_ROLL_HOLD_TUNING_REJECTED);
    out[22]=status->direction;
    if(wide){
        put_le16(out+23,status->kp_tenths);
        put_le16(out+25,status->rate_limit_tenths);
        if(tuning){
            put_le16(out+27,status->tuning.boost_tenths);
            put_le16(out+29,status->tuning.accel_tenths);
            put_le16(out+31,status->tuning.brake_tenths);
            put_le16(out+33,status->tuning.slew_tenths);
            if(preview)out[35]=status->tuning.preview_ms;
            if(engage)put_le16(out+36,status->tuning.engage_speed_tenths);
        }
    }else{
        if(extended)out[24]=(uint8_t)status->rate_limit_tenths;
        else if(status->flags&TT_ROLL_HOLD_RATE_CONFIG)
            out[22]=(uint8_t)((status->rate_limit_tenths<<2)|(status->direction&3u));
        if(protocol>=2u)out[23]=(uint8_t)status->kp_tenths;
    }
    out[length-1u]=sum(out,2u,length-1u);
    return length;
}

uint8_t TT_EncodeInsAttitudeStatus(uint8_t *out,const TT_InsAttitudeStatus *status)
{
    const uint8_t with_stats=(uint8_t)(status->protocol>=2u);
    const uint8_t version=with_stats?2u:1u;
    const uint8_t length=with_stats?TT_INS_ATTITUDE_STATS_STATUS_SIZE:TT_INS_ATTITUDE_STATUS_SIZE;
    out[0]=out[1]=0xa5;out[2]=0xe4;out[3]=version;
    put_le16(out+4,length);
    put_le32(out+6,status->tick);
    put_float(out+10,status->roll_deg);
    put_float(out+14,status->pitch_deg);
    out[18]=status->sequence;
    out[19]=status->nav_status;
    out[20]=status->valid;
    if(with_stats){
        put_le32(out+21,status->rx_frames);
        put_le32(out+25,status->checksum_errors);
        put_le32(out+29,status->sequence_gaps);
        put_le32(out+33,status->duplicates);
    }
    out[length-1u]=sum(out,2u,length-1u);
    return length;
}

void TT_EncodeControlBoardStatus(uint8_t out[TT_CONTROL_BOARD_STATUS_SIZE],
                                 const TT_ControlBoardStatus *status)
{
    out[0]=0xaau;out[1]=0xaau;out[2]=0xddu;
    out[3]=(uint8_t)(status->inner_enabled?1u:0u);
    out[4]=(uint8_t)(status->outer_enabled?1u:0u);
    out[5]=(uint8_t)(status->limit_lock_mask&0x3fu);
    put_le32(out+6,(uint32_t)status->inner_angle_1e4);
    put_le32(out+10,(uint32_t)status->outer_angle_1e4);
    out[14]=sum(out,2u,14u);
}

void TT_EncodeTelemetry1k(uint8_t out[TT_TELEMETRY_1K_SIZE],const TT_Telemetry1k *t)
{
    out[0]=0xebu;out[1]=0x90u;out[2]=TT_TELEMETRY_1K_TYPE;out[3]=TT_TELEMETRY_1K_SIZE;
    out[4]=t->counter;out[5]=t->nav_status;out[6]=t->ins_sequence;out[7]=t->flags;
    put_le32(out+8,t->tick);
    put_float(out+12,t->gyro_dps[0]);put_float(out+16,t->gyro_dps[1]);put_float(out+20,t->gyro_dps[2]);
    put_float(out+24,t->roll_deg);put_float(out+28,t->pitch_deg);
    put_le32(out+32,t->encoder_1e7[0]);put_le32(out+36,t->encoder_1e7[1]);
    put_float(out+40,t->da_v[0]);put_float(out+44,t->da_v[1]);
    out[48]=sum(out,2u,48u);
}

void TT_EncodePlatform100Hz(uint8_t out[TT_PLATFORM_100HZ_SIZE],const TT_Telemetry1k *t)
{
    memset(out,0,TT_PLATFORM_100HZ_SIZE);
    out[0]=out[1]=0xa5u;out[2]=0xe9u;out[3]=1u;
    put_le16(out+4,TT_PLATFORM_100HZ_SIZE);
    put_le32(out+6,t->tick);
    put_float(out+10,t->roll_deg);put_float(out+14,t->pitch_deg);
    put_float(out+18,t->gyro_dps[0]);put_float(out+22,t->gyro_dps[1]);put_float(out+26,t->gyro_dps[2]);
    put_le32(out+30,t->encoder_1e7[0]);put_le32(out+34,t->encoder_1e7[1]);
    put_float(out+38,t->da_v[0]);put_float(out+42,t->da_v[1]);
    out[46]=t->nav_status;out[47]=t->ins_sequence;out[48]=t->flags;out[49]=t->counter;
    out[51]=sum(out,2u,51u);
}

void TT_EncodeStabPidStatus(uint8_t out[TT_STAB_PID_STATUS_SIZE],const TT_StabPidStatus *s)
{
    memset(out,0,TT_STAB_PID_STATUS_SIZE);
    out[0]=out[1]=0xa5u;out[2]=0xe5u;out[3]=1u;
    put_le16(out+4,TT_STAB_PID_STATUS_SIZE);
    out[6]=s->axis;out[7]=s->custom;
    put_float(out+8,s->kp);put_float(out+12,s->ki);put_float(out+16,s->kd);
    put_le16(out+20,s->cage_recover_s);
    out[22]=s->cage_limit_deg;
    out[23]=sum(out,2u,23u);
}

void TT_EncodeDirProbeStatus(uint8_t out[TT_DIR_PROBE_STATUS_SIZE],const TT_DirProbeStatus *s)
{
    memset(out,0,TT_DIR_PROBE_STATUS_SIZE);
    out[0]=out[1]=0xa5u;out[2]=0xe6u;out[3]=1u;
    put_le16(out+4,TT_DIR_PROBE_STATUS_SIZE);
    out[6]=s->axis;out[7]=s->state;
    put_float(out+8,s->delta_deg);put_float(out+12,s->peak_v);
    put_le16(out+16,s->elapsed_ms);
    out[18]=s->da_dir;out[19]=s->meas_dir;
    put_le16(out+20,s->request_id);
    out[22]=s->ins_dir;
    out[23]=sum(out,2u,23u);
}

void TT_EncodeFilterReply(uint8_t out[TT_FILTER_REPLY_SIZE],const TT_FilterReply *reply)
{
    memset(out,0,TT_FILTER_REPLY_SIZE);
    out[0]=out[1]=0xa5u;out[2]=0xe8u;out[3]=1u;
    put_le16(out+4,TT_FILTER_REPLY_SIZE);
    out[6]=reply->axis;out[7]=reply->result;out[8]=reply->flags;
    put_le32(out+10,reply->lpf_freq_hz);
    put_le32(out+14,reply->notch_freq_hz);
    put_le16(out+18,reply->request_id);
    out[23]=sum(out,2u,23u);
}

void TT_EncodeDigitalStatus(uint8_t out[TT_DIGITAL_STATUS_SIZE],const TT_DigitalStatus *status)
{
    out[0]=out[1]=0xa5;out[2]=0xe3;out[3]=1;
    put_le16(out+4,TT_DIGITAL_STATUS_SIZE);
    out[6]=status->din_filtered&0x3fu;
    out[7]=status->din_active&0x3fu;
    out[8]=status->dout_applied&0x3fu;
    out[9]=(uint8_t)(status->valid!=0u);
    put_le32(out+10,status->tick);
    out[14]=0u;
    out[15]=sum(out,2u,15u);
}

void TT_EncodeDisplay(uint8_t out[TT_DISPLAY_SIZE],const TT_Display *d){
    memset(out,0,TT_DISPLAY_SIZE);out[0]=out[1]=0xa5;out[2]=0xd7;out[3]=1;
    put_le16(out+4,TT_DISPLAY_SIZE);out[6]=5;put_le32(out+8,d->tick);
    put_le32(out+12,d->position[0]);put_le32(out+16,d->position[1]);
    put_float(out+20,d->velocity[0]);put_float(out+24,d->velocity[1]);
    out[28]=d->status[0];out[29]=d->status[1];out[30]=d->sequence;out[31]=sum(out,2,31);
}
