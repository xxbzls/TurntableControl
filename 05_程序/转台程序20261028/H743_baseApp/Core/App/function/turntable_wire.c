#include "turntable_wire.h"
#include <string.h>
#include <math.h>

uint32_t TT_ReadBE32(const uint8_t *p){return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3];}
static void put_be32(uint8_t *p,uint32_t v){p[0]=(uint8_t)(v>>24);p[1]=(uint8_t)(v>>16);p[2]=(uint8_t)(v>>8);p[3]=(uint8_t)v;}
static void put_le16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void put_le32(uint8_t *p,uint32_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);p[2]=(uint8_t)(v>>16);p[3]=(uint8_t)(v>>24);}
static void put_float(uint8_t *p,float f){uint32_t u;memcpy(&u,&f,4);put_le32(p,u);}
static float read_scaled(const uint8_t *p){uint32_t u=TT_ReadBE32(p);int64_t v=(u&0x80000000u)?(int64_t)u-0x100000000LL:(int64_t)u;return (float)((double)v/100000.0);}
static float read_float(const uint8_t *p){uint32_t u=(uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);float f;memcpy(&f,&u,4);return f;}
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
        if(!length){drop(p);continue;}
        if(p->size<length)return 0;
        if(id==0xc1){uint8_t x=0;for(i=2;i<=16;++i)x^=p->data[i];
            if(p->data[3]!=1||p->data[4]!=20||p->data[5]!=0||x!=p->data[17]||p->data[18]!=0xaa||p->data[19]!=0xbb){++p->bad_checksum;drop(p);continue;}
        }else if(sum(p->data,opcode(id)?0u:2u,length-1)!=p->data[length-1]){++p->bad_checksum;drop(p);continue;}
        memset(e,0,sizeof(*e));e->kind=id;
        if(opcode(id)){
            if(!opcode(p->data[11])||!opcode(p->data[20])||p->data[29]||p->data[30]){drop(p);continue;}
            e->kind=0;for(i=0;i<3;++i){unsigned b=2+i*9;e->command[i].opcode=p->data[b];e->command[i].p1=read_scaled(p->data+b+1);e->command[i].p2=read_scaled(p->data+b+5);}
        }else{
            if(p->data[3]!=1||p->data[4]!=length||p->data[5]!=0){drop(p);continue;}
            if(id==0xc6||id==0xd3){e->axis=p->data[6];e->selector=p->data[7];for(i=0;i<3;++i)e->pid[i]=id==0xc6?(float)((double)TT_ReadBE32(p->data+8+i*4)/100.0):read_float(p->data+8+i*4);}
            else if(id==0xd1){e->axis=p->data[6];e->selector=p->data[7];e->value=read_float(p->data+8);if(!isfinite(e->value)){drop(p);continue;}}
            else if(id==0xd2){e->enabled=p->data[6];e->rate=p->data[7];e->selector=p->data[8];if((e->selector!=0u&&e->selector!=0xd7u)||p->data[9]||p->data[10]){drop(p);continue;}}
            else if(id==0xd4){e->axis=p->data[6];e->selector=p->data[7];}
            else if(id==0xd6){e->axis=p->data[6];e->selector=p->data[7];
                e->storage_token=(uint32_t)p->data[8]|((uint32_t)p->data[9]<<8)|((uint32_t)p->data[10]<<16)|((uint32_t)p->data[11]<<24);
                e->storage_revision=(uint32_t)p->data[12]|((uint32_t)p->data[13]<<8)|((uint32_t)p->data[14]<<16)|((uint32_t)p->data[15]<<24);
                if(p->data[16]||p->data[17]||p->data[18]){drop(p);continue;}
            }
            else if(id==0xd5){e->axis=p->data[6];e->selector=p->data[7];
                e->capture_id=(uint32_t)p->data[8]|((uint32_t)p->data[9]<<8)|((uint32_t)p->data[10]<<16)|((uint32_t)p->data[11]<<24);
                e->capture_index=(uint16_t)(p->data[12]|((uint16_t)p->data[13]<<8));e->capture_mode=p->data[14];
                if(p->data[15]||p->data[16]||p->data[17]||p->data[18]){drop(p);continue;}
            }
            /* C1只识别并计数，由应用层明确拒绝运行期重配置。 */
        }
        p->size=(uint16_t)(p->size-length);if(p->size)memmove(p->data,p->data+length,p->size);++p->valid;return 1;
    }
}
void TT_EncodeFeedback(uint8_t out[TT_FEEDBACK_SIZE],const TT_Feedback *d){unsigned i;memset(out,0,44);out[0]=out[1]=0xa5;
    for(i=0;i<3;++i){out[4+i]=d->status[i];put_be32(out+7+i*4,d->position[i]);put_be32(out+19+i*4,(uint32_t)d->mean_velocity[i]);put_be32(out+31+i*4,(uint32_t)d->auxiliary[i]);}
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
    uint32_t id,uint16_t first,uint16_t total,uint16_t trigger,const TT_CaptureSample *records,uint8_t count){
    unsigned i,j,offset=first==0?88u:32u,length=offset+count*TT_CAPTURE_RECORD_SIZE+1u;
    if(!count||count>TT_CAPTURE_CHUNK_RECORDS||length>TT_CAPTURE_MAX_FRAME)return 0;
    memset(out,0,length);out[0]=out[1]=0xa5;out[2]=0xd5;out[3]=2;put_le16(out+4,(uint16_t)length);
    out[6]=p->axis;out[7]=3;put_le32(out+8,id);put_le16(out+12,first);out[14]=count;out[15]=(uint8_t)((first==0?1u:0u)|(p->shape?2u:0u));
    put_le16(out+16,total);put_le16(out+18,1);put_le32(out+20,p->revision);put_le16(out+24,trigger);put_le32(out+28,records[0].tick-first);
    if(first==0){for(j=0;j<14;++j)put_float(out+32+j*4,p->value[j]);}
    for(i=0;i<count;++i){const TT_CaptureSample *r=&records[i];unsigned b=offset+i*TT_CAPTURE_RECORD_SIZE;
        put_le32(out+b,r->tick);put_le32(out+b+4,r->raw_position);put_le16(out+b+8,r->sample_seq);put_le16(out+b+10,r->flags);
        for(j=0;j<10;++j)put_float(out+b+12+j*4,r->value[j]);}
    out[length-1]=sum(out,2,length-1);return length;
}

void TT_EncodeStorage(uint8_t out[TT_STORAGE_SIZE],const TT_StorageStatus *s){
    unsigned i;memset(out,0,TT_STORAGE_SIZE);out[0]=out[1]=0xa5;out[2]=0xd6;out[3]=2;put_le16(out+4,TT_STORAGE_SIZE);
    out[6]=s->axis;out[7]=s->result;put_le32(out+8,s->token);put_le32(out+12,s->generation);out[16]=s->saved_mask;out[17]=s->loaded_mask;out[18]=s->busy;out[19]=s->health;out[20]=s->slot;out[21]=s->operation;put_le16(out+22,1);
    for(i=0;i<6u;++i)put_float(out+24+i*4,s->pid[i]);
    put_le32(out+48,s->boot_generation);put_le32(out+52,s->hal_error);put_le32(out+56,s->revision);out[60]=s->bad_slots;out[63]=sum(out,2,63);
}

void TT_EncodeDisplay(uint8_t out[TT_DISPLAY_SIZE],const TT_Display *d){
    memset(out,0,TT_DISPLAY_SIZE);out[0]=out[1]=0xa5;out[2]=0xd7;out[3]=1;
    put_le16(out+4,TT_DISPLAY_SIZE);out[6]=5;put_le32(out+8,d->tick);
    put_le32(out+12,d->position[0]);put_le32(out+16,d->position[1]);
    put_float(out+20,d->velocity[0]);put_float(out+24,d->velocity[1]);
    out[28]=d->status[0];out[29]=d->status[1];out[30]=d->sequence;out[31]=sum(out,2,31);
}
