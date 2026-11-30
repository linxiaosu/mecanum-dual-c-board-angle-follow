#ifndef IMU_TRACE_H
#define IMU_TRACE_H
#include <stdint.h>
#include <string.h>
#include <math.h>
#define IT_COUNT 448U
#define IT_RECORD_BYTES 48U
#define IT_HEADER_BYTES 1664U
#define IT_CAN_BYTES 1536U
#define IT_TRENDS 144U
#define IT_TREND_BYTES 32U
#define IT_BASE (IT_HEADER_BYTES+IT_CAN_BYTES)
#define IT_BYTES (IT_BASE+IT_COUNT*IT_RECORD_BYTES+IT_TRENDS*IT_TREND_BYTES+4U)
#define IT_CHUNKS ((IT_BYTES+53U)/54U)
#define IT_POST_COUNT 32U
#define IT_POST_MS 120U
#define IT_GYRO 1U
#define IT_ACCEL 2U
#define IT_TEMP 4U
#define IT_CONFIG 8U
#define IT_CONFIG_OK 16U
#define IT_ACCEPT 32U
#define IT_DUPLICATE 64U
#define IT_IO 128U
static inline uint16_t IT_Get16(const uint8_t *p) {return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8));}
static inline uint32_t IT_Get32(const uint8_t *p) {return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static inline void IT_Put16(uint8_t *p,uint16_t v) {p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static inline void IT_Put32(uint8_t *p,uint32_t v) {unsigned i;for(i=0;i<4;i++)p[i]=(uint8_t)(v>>(8*i));}
static inline void IT_PutFloat(uint8_t *p,float v) {memcpy(p,&v,4);}
static inline uint32_t IT_CrcUpdate(uint32_t crc,const uint8_t *p,unsigned n) {
    static const uint32_t tab[16]={0,0x1db71064U,0x3b6e20c8U,0x26d930acU,0x76dc4190U,0x6b6b51f4U,0x4db26158U,0x5005713cU,0xedb88320U,0xf00f9344U,0xd6d6a3e8U,0xcb61b38cU,0x9b64c2b0U,0x86d3d2d4U,0xa00ae278U,0xbdbdf21cU};
    while(n--) {crc^=*p++;crc=(crc>>4)^tab[crc&15U];crc=(crc>>4)^tab[crc&15U];}return crc;
}
static inline uint32_t IT_Crc(const uint8_t *p,unsigned n) {return ~IT_CrcUpdate(0xffffffffU,p,n);}
typedef struct {
    uint8_t rows[IT_COUNT][IT_RECORD_BYTES],wire[IT_BYTES],trends[IT_TRENDS][IT_TREND_BYTES];
    uint8_t context[IT_HEADER_BYTES];
    uint32_t boot,generation,trigger_tick,trigger_total,attempts,accepted,duplicates,io,config_bad;
    uint32_t max_us,max_gap,last_tick,freeze_tick,tx_again,last_trend,crc_cursor,build_crc;
    uint32_t last_drdy_cycles,last_read_cycles;
    uint16_t head,count,post_left,tx_offset,length,trend_count,build_row,build_trend;
    uint8_t role,armed,triggered,frozen,ready,was_active,kind,reason,last_seen,trigger_source;
    uint8_t context_ready,freeze_requested,pending,post_complete;
} IMUTrace;
#define IT_RX_WORDS (IT_BYTES/4U)
#define IT_RX_BITMAP_BYTES ((IT_RX_WORDS+7U)/8U)
#define IT_RX_ASSEMBLY_MS 60000U
typedef struct {
    uint8_t incoming[IT_BYTES],wire[IT_BYTES],bitmap[IT_RX_BITMAP_BYTES],header[64];
    uint32_t start,rejected,received_tick,crc;
    uint32_t candidate_generation,candidate_boot,expected_boot,minimum_generation;
    uint32_t duplicates,conflicts,expired,crc_bad,old_identity;
    uint16_t next,length,published_length,received_words,verify_offset,publish_offset,header_mask;
    uint8_t active,seq,seen,expected_valid,minimum_valid,header_seq,header_ready,verifying,publishing;
} IMUTraceRemote;
static inline void IT_Init(IMUTrace *t,uint32_t boot,uint8_t role) {memset(t,0,sizeof(*t));t->boot=boot;t->role=role;}
static inline void IT_Arm(IMUTrace *t) {
    t->generation++;t->armed=1;t->triggered=t->frozen=t->ready=t->last_seen=0;
    t->head=t->count=t->post_left=t->tx_offset=t->trend_count=0;
    t->attempts=t->accepted=t->duplicates=t->io=t->config_bad=0;
    t->max_us=t->max_gap=t->last_trend=t->crc_cursor=0;
    t->context_ready=t->freeze_requested=t->pending=t->post_complete=0;
    memset(t->context,0,sizeof(t->context));
}
/* Current sample source=1; prior/cached source=2; no sample source=3; non-IMU event=4. */
static inline void IT_TriggerEx(IMUTrace *t,uint8_t kind,uint8_t reason,uint8_t source,uint32_t now) {
    if(!t->armed||t->triggered)return;
    t->triggered=1;t->kind=kind;t->reason=reason;t->trigger_tick=now;
    t->trigger_total=t->attempts;t->trigger_source=source;t->post_left=IT_POST_COUNT;
}
static inline void IT_Trigger(IMUTrace *t,uint8_t kind,uint8_t reason,uint32_t now) {IT_TriggerEx(t,kind,reason,kind==1?1:4,now);}
static inline void IT_Record(IMUTrace *t,uint32_t tick,uint32_t events,uint32_t us,uint8_t flags,
                             const uint8_t g[8],const uint8_t a[9],const uint8_t temp[2]) {
    uint8_t *p;uint32_t gap;
    if(!t||!t->armed||t->frozen)return;
    p=t->rows[t->head];memset(p,0,IT_RECORD_BYTES);IT_Put32(p,tick);IT_Put32(p+4,events);
    IT_Put16(p+8,(uint16_t)(us>65535U?65535U:us));p[10]=flags;
    memcpy(p+11,g,8);memcpy(p+19,a,9);memcpy(p+28,temp,2);
    IT_Put32(p+30,t->last_drdy_cycles);IT_Put32(p+34,t->last_read_cycles);IT_Put16(p+42,0xffffU);
    t->head=(uint16_t)((t->head+1U)%IT_COUNT);if(t->count<IT_COUNT)t->count++;
    t->attempts++;t->pending=1;if(flags&IT_ACCEPT)t->accepted++;if(flags&IT_DUPLICATE)t->duplicates++;
    if(flags&IT_IO)t->io++;if((flags&IT_CONFIG)&&!(flags&IT_CONFIG_OK))t->config_bad++;
    if(us>t->max_us)t->max_us=us;
    if(flags&IT_ACCEPT) {gap=tick-t->last_tick;if(t->last_seen&&gap>t->max_gap)t->max_gap=gap;t->last_tick=tick;t->last_seen=1;}
    if(t->triggered&&t->post_left&&!--t->post_left) {t->post_complete=1;t->freeze_requested=1;}
}
static inline void IT_Annotate(IMUTrace *t,float yaw,float estimated,uint8_t state,uint8_t error,uint8_t branch,uint32_t flags) {
    uint8_t *p;uint8_t packed=0;
    if(!t->pending||!t->count||t->frozen)return;
    p=t->rows[(t->head+IT_COUNT-1U)%IT_COUNT];
    IT_Put32(p+38,isfinite(yaw)?(uint32_t)(int32_t)(yaw*1000.0f):0x80000000U);
    IT_Put16(p+42,(uint16_t)(isfinite(estimated)&&estimated>=0&&estimated<=180?estimated*100.0f:65535.0f));
    p[44]=state;p[45]=error;p[46]=branch;
    if(flags&64U)packed|=1;if(flags&128U)packed|=2;if(flags&256U)packed|=4;if(flags&512U)packed|=8;
    if(flags&1024U)packed|=16;if(flags&2048U)packed|=32;if(flags&1U)packed|=64;if(flags&16384U)packed|=128;
    p[47]=packed;t->pending=0;
}
static inline void IT_Trend(IMUTrace *t,uint32_t now,float yaw,float tilt,float estimated,float norm,
                           float target,float rpm,uint32_t flags,uint8_t force) {
    uint8_t *p;
    if(!t->armed||t->frozen||t->trend_count>=IT_TRENDS)return;
    if(!force&&t->trend_count&&(uint32_t)(now-t->last_trend)<500U)return;
    p=t->trends[t->trend_count++];IT_Put32(p,now);IT_PutFloat(p+4,yaw);IT_PutFloat(p+8,tilt);
    IT_PutFloat(p+12,estimated);IT_PutFloat(p+16,norm);IT_PutFloat(p+20,target);IT_PutFloat(p+24,rpm);
    IT_Put32(p+28,flags);t->last_trend=now;
}
static inline void IT_Freeze(IMUTrace *t,uint32_t now) {
    uint8_t *w=t->wire;uint32_t before;uint16_t index=0xffffU;
    if(t->frozen||!t->armed||!t->context_ready)return;
    /* Only header initialized now; rows and CRC are copied in <=192-byte steps. */
    memcpy(w,t->context,IT_HEADER_BYTES);memcpy(w,"IT43",4);w[4]=3;w[5]=t->role;
    IT_Put16(w+6,t->count);IT_Put32(w+8,t->generation);IT_Put32(w+12,t->boot);
    IT_Put32(w+16,t->trigger_tick);w[20]=t->kind;w[21]=t->reason;
    before=t->attempts-t->count;
    if(t->trigger_source==1&&t->trigger_total>before)index=(uint16_t)(t->trigger_total-before-1U);
    IT_Put16(w+22,index);IT_Put32(w+24,t->count?IT_Get32(t->rows[(t->head+IT_COUNT-t->count)%IT_COUNT]):now);
    IT_Put32(w+28,now);IT_Put32(w+32,t->attempts);IT_Put32(w+36,t->accepted);IT_Put32(w+40,t->duplicates);
    IT_Put32(w+44,t->io);IT_Put32(w+48,t->config_bad);IT_Put32(w+52,t->max_us);IT_Put32(w+56,t->max_gap);
    IT_Put16(w+60,t->trend_count);w[62]=t->trigger_source;w[63]=t->post_complete;
    t->length=(uint16_t)(IT_BASE+t->count*IT_RECORD_BYTES+t->trend_count*IT_TREND_BYTES+4U);
    t->frozen=1;t->freeze_tick=now;t->build_row=t->build_trend=0;t->crc_cursor=0;t->build_crc=0xffffffffU;
    t->tx_offset=0;t->tx_again=now;
}
static inline void IT_Service(IMUTrace *t,uint32_t now) {
    unsigned n,left,oldest;
    if(!t->frozen) {
        if(t->triggered&&(t->freeze_requested||(uint32_t)(now-t->trigger_tick)>=IT_POST_MS))IT_Freeze(t,now);
        return;
    }
    if(t->ready)return;
    oldest=(t->head+IT_COUNT-t->count)%IT_COUNT;
    if(t->build_row<t->count) {
        for(n=0;n<4&&t->build_row<t->count;n++,t->build_row++)
            memcpy(t->wire+IT_BASE+t->build_row*IT_RECORD_BYTES,t->rows[(oldest+t->build_row)%IT_COUNT],IT_RECORD_BYTES);
        return;
    }
    if(t->build_trend<t->trend_count) {
        for(n=0;n<4&&t->build_trend<t->trend_count;n++,t->build_trend++)
            memcpy(t->wire+IT_BASE+t->count*IT_RECORD_BYTES+t->build_trend*IT_TREND_BYTES,t->trends[t->build_trend],IT_TREND_BYTES);
        return;
    }
    left=t->length-4U-t->crc_cursor;n=left>192U?192U:left;
    t->build_crc=IT_CrcUpdate(t->build_crc,t->wire+t->crc_cursor,n);t->crc_cursor+=n;
    if(t->crc_cursor==t->length-4U) {IT_Put32(t->wire+t->length-4U,~t->build_crc);t->ready=1;}
}
static inline void IT_WatchEx(IMUTrace *t,uint8_t active,uint8_t hstate,uint8_t herr,uint8_t source,uint8_t aferr,uint32_t now) {
    if(active&&!t->was_active)IT_Arm(t);
    if(t->armed&&!t->triggered) {
        if(hstate==2)IT_TriggerEx(t,1,herr,source,now);
        else if(aferr)IT_TriggerEx(t,2,aferr,4,now);
        else if(!active&&t->was_active)IT_TriggerEx(t,3,0,4,now);
    }
    t->was_active=active;IT_Service(t,now);
}
static inline void IT_Watch(IMUTrace *t,uint8_t active,uint8_t hstate,uint8_t herr,uint8_t aferr,uint32_t now) {IT_WatchEx(t,active,hstate,herr,1,aferr,now);}
static inline int IT_Packet(IMUTrace *t,uint32_t now,uint8_t data[8]) {
    if(!t->ready||(uint32_t)(now-t->tx_again)>=0x80000000U)return 0;
    data[0]=0xe3;data[1]=(uint8_t)t->generation;IT_Put16(data+2,t->tx_offset);
    memcpy(data+4,t->wire+t->tx_offset,4);return 1;
}
static inline void IT_Sent(IMUTrace *t,uint32_t now) {t->tx_offset+=4;if(t->tx_offset>=t->length) {t->tx_offset=0;t->tx_again=now+250U;}}
static inline uint16_t IT_Length(const uint8_t *w) {
    uint32_t n=IT_BASE+(uint32_t)IT_Get16(w+6)*IT_RECORD_BYTES+(uint32_t)IT_Get16(w+60)*IT_TREND_BYTES+4U;
    return (uint16_t)(IT_Get16(w+6)<=IT_COUNT&&IT_Get16(w+60)<=IT_TRENDS&&n<=IT_BYTES?n:0);
}
static inline int IT_Envelope(const uint8_t *w) {
    uint16_t count=IT_Get16(w+6),index=IT_Get16(w+22);
    return IT_Length(w)&&!memcmp(w,"IT43",4)&&w[4]==3&&w[5]>=1&&w[5]<=2&&
           (index==0xffffU||index<count)&&w[20]>=1&&w[20]<=3&&w[62]>=1&&w[62]<=4&&w[63]<=1&&
           (w[62]==1||index==0xffffU)&&(w[20]==1||w[62]==4);
}
static inline int IT_Valid(const uint8_t *w) {
    uint16_t len=IT_Length(w);
    return IT_Envelope(w)&&IT_Get32(w+len-4)==IT_Crc(w,len-4);
}
/* Only diagnostic state is changed. Expected boot comes from a verified normal
 * diagnostic block, not from this untrusted fragment stream. No retransmit ACKs. */
static inline void IT_RemoteClearPartial(IMUTraceRemote *r) {
    r->active=r->header_ready=r->verifying=r->publishing=0;
    r->next=r->length=r->received_words=r->verify_offset=r->publish_offset=r->header_mask=0;
    memset(r->bitmap,0,sizeof(r->bitmap));
}
static inline void IT_RemoteExpect(IMUTraceRemote *r,uint32_t boot) {
    if(r->expected_valid&&r->expected_boot==boot)return;
    IT_RemoteClearPartial(r);r->seen=0;r->published_length=0;
    r->expected_boot=boot;r->expected_valid=1;r->minimum_valid=0;
}
static inline void IT_RemoteBeginRun(IMUTraceRemote *r) {
    /* Retire both a prior publication and an incomplete prior run. Generation
     * comparison is unsigned and only meaningful under the pinned boot. */
    if(r->active&&r->candidate_boot==r->expected_boot&&
       (!r->minimum_valid||((uint32_t)(r->candidate_generation-r->minimum_generation)<0x80000000U&&
                              r->candidate_generation!=r->minimum_generation))) {
        r->minimum_generation=r->candidate_generation;r->minimum_valid=1;
    }
    IT_RemoteClearPartial(r);r->seen=0;r->published_length=0;
}
static inline void IT_RemoteService(IMUTraceRemote *r,uint32_t now) {
    unsigned n,left;
    if(!r->active)return;
    if((uint32_t)(now-r->start)>IT_RX_ASSEMBLY_MS) {
        r->expired++;r->rejected++;IT_RemoteClearPartial(r);return;
    }
    if(!r->verifying)return;
    if(!r->publishing) {
        left=r->length-4U-r->verify_offset;n=left>192U?192U:left;
        r->crc=IT_CrcUpdate(r->crc,r->incoming+r->verify_offset,n);r->verify_offset=(uint16_t)(r->verify_offset+n);
        if(r->verify_offset!=r->length-4U)return;
        if(IT_Get32(r->incoming+r->length-4U)!=(~r->crc)||!IT_Envelope(r->incoming)||
           r->incoming[5]!=2||IT_Get32(r->incoming+12)!=r->expected_boot) {
            r->crc_bad++;r->rejected++;IT_RemoteClearPartial(r);return;
        }
        /* Do not expose a partially replaced publication to UART/page export. */
        r->seen=0;r->published_length=0;r->publishing=1;r->publish_offset=0;return;
    }
    left=r->length-r->publish_offset;n=left>192U?192U:left;
    memcpy(r->wire+r->publish_offset,r->incoming+r->publish_offset,n);r->publish_offset=(uint16_t)(r->publish_offset+n);
    if(r->publish_offset==r->length) {
        r->published_length=r->length;r->received_tick=r->start;
        r->minimum_generation=r->candidate_generation;r->minimum_valid=1;
        r->seen=1;r->active=r->verifying=r->publishing=0;
    }
}
static inline void IT_Receive(IMUTraceRemote *r,const uint8_t data[8],uint32_t received,uint32_t now) {
    uint16_t offset=IT_Get16(data+2),word;uint8_t bit;uint32_t generation,boot,delta;unsigned i;
    if(data[0]!=0xe3||offset%4U||offset>=IT_BYTES||(uint32_t)(now-received)>200U||!r->expected_valid)goto reject;
    if(r->active&&(uint32_t)(now-r->start)>IT_RX_ASSEMBLY_MS) {
        r->expired++;IT_RemoteClearPartial(r);
    }
    if(offset<64U) {
        word=(uint16_t)(offset/4U);
        if(!offset) {
            /* An incomplete identical prefix can repair header loss on a later
             * round. A completed prefix starts a fresh identity check. */
            if(r->header_mask==0xffffU||!r->header_mask||r->header_seq!=data[1]||
               memcmp(r->header,data+4,4))r->header_mask=0;
            r->header_ready=0;r->header_seq=data[1];
        }
        if(data[1]!=r->header_seq||(!r->header_mask&&offset))goto reject;
        if((r->header_mask&(uint16_t)(1U<<word))&&memcmp(r->header+offset,data+4,4))goto conflict;
        memcpy(r->header+offset,data+4,4);r->header_mask|=(uint16_t)(1U<<word);
        if(r->header_mask!=0xffffU)return;
        generation=IT_Get32(r->header+8);boot=IT_Get32(r->header+12);
        if(!IT_Envelope(r->header)||r->header[5]!=2||(uint8_t)generation!=r->header_seq||boot!=r->expected_boot) {
            r->old_identity++;goto bad_header;
        }
        if(r->minimum_valid) {
            delta=generation-r->minimum_generation;
            if(!delta||delta>=0x80000000U){r->old_identity++;goto bad_header;}
        }
        if(r->active&&generation==r->candidate_generation&&boot==r->candidate_boot) {
            if(memcmp(r->incoming,r->header,64))goto conflict;
        } else {
            IT_RemoteClearPartial(r);r->active=1;r->start=received;r->seq=data[1];
            r->candidate_generation=generation;r->candidate_boot=boot;r->length=IT_Length(r->header);
            memcpy(r->incoming,r->header,64);for(i=0;i<2;i++)r->bitmap[i]=0xffU;
            r->received_words=16;r->next=64;
        }
        r->header_mask=0xffffU;r->header_ready=1;return;
    }
    if(!r->active||!r->header_ready||data[1]!=r->seq||offset>=r->length)goto reject;
    word=(uint16_t)(offset/4U);bit=(uint8_t)(1U<<(word&7U));
    if(r->bitmap[word>>3]&bit) {
        if(memcmp(r->incoming+offset,data+4,4))goto conflict;
        r->duplicates++;return;
    }
    memcpy(r->incoming+offset,data+4,4);r->bitmap[word>>3]|=bit;
    r->received_words++;r->next=(uint16_t)(r->received_words*4U);
    if(r->next==r->length&&!r->verifying) {r->verifying=1;r->verify_offset=0;r->crc=0xffffffffU;}
    return;
conflict:
    r->conflicts++;r->rejected++;IT_RemoteClearPartial(r);return;
bad_header:
    r->header_ready=0;r->header_mask=0;
reject:
    r->rejected++;
}
static inline void IT_Page(const uint8_t *w,unsigned cursor,float d[25],unsigned page,unsigned version) {
    static const uint8_t slots[18]={3,4,5,7,8,9,10,11,12,13,14,15,18,19,20,21,22,23};
    unsigned i,index,pos=cursor*54U,len=w?IT_Length(w):0;uint32_t v;
    memset(d,0,25*sizeof(float));d[16]=(float)version;d[24]=(float)page;
    if(!w||!len) {d[0]=-1;return;}
    d[0]=(float)cursor;v=IT_Get32(w+len-4U);d[1]=(float)(v&65535U);d[2]=(float)(v>>16);
    for(i=0;i<18;i++) {v=0;for(index=0;index<3;index++)if(pos<len)v|=(uint32_t)w[pos++]<<(8*index);d[slots[i]]=(float)v;}
}
#endif
