#ifndef SERVO_ZERO_H
#define SERVO_ZERO_H

#include "current_sync.h"
#include "mini_foc.h"

/* Only MotionServo uses this storage. The last 128 independent observations
 * must still be replayed against the candidate PWM zeros before publication.
 * 校准段只存统计量，独立验证段保留原始三相值。 */
typedef struct {
  SyncStats stats;
  uint32_t sum[3], check_sum[3];
  uint16_t first, previous;
  uint8_t check[SYNC_CHECK][3];
} ServoZero;
_Static_assert(SYNC_SPAN<256U,"a validated phase range must fit in one byte");
_Static_assert(sizeof(ServoZero)<=512U,"servo calibration SRAM budget");

/* Only decode after SYNC_PASS. Every accepted value is within 48 codes
 * above its recorded minimum, even across a 255/256 boundary. */
static inline uint16_t ServoZero_Check(const ServoZero *z,unsigned n,unsigned k)
{
  uint16_t lo=(uint16_t)z->stats.low[k];
  return lo+(uint8_t)(z->check[n][k]-lo);
}

static inline void ServoZero_Begin(ServoZero *z)
{
  z->stats=(SyncStats){.period_min=UINT16_MAX,.cnt_min=MINI_FOC_ARR};
  for(unsigned k=0;k<3;k++) {
    z->sum[k]=z->check_sum[k]=0;
    z->stats.low[k]=4095U;
  }
}

/* Caller admits indices in order from 0 through SYNC_COUNT-1. */
static inline void ServoZero_Push(ServoZero *z,unsigned index,const uint16_t raw[3],
                                  uint16_t time_us,uint16_t timer)
{
  SyncStats *s=&z->stats;
  uint32_t count=timer&0x7fffU;
  s->down+=timer>>15;
  if(count<s->cnt_min)s->cnt_min=count;
  if(count>s->cnt_max)s->cnt_max=count;
  if(index==0)z->first=time_us;
  else {
    uint32_t dt=(uint16_t)(time_us-z->previous);
    if(dt<s->period_min)s->period_min=dt;
    if(dt>s->period_max)s->period_max=dt;
  }
  z->previous=time_us;
  if(index<SYNC_DISCARD)return;
  for(unsigned k=0;k<3;k++) {
    uint16_t x=raw[k];
    if(x<s->low[k])s->low[k]=x;
    if(x>s->high[k])s->high[k]=x;
    if(index<SYNC_DISCARD+SYNC_CAL)z->sum[k]+=x;
    else {
      z->check[index-SYNC_DISCARD-SYNC_CAL][k]=(uint8_t)x;
      z->check_sum[k]+=x;
    }
  }
}

static inline SyncState ServoZero_Finish(const ServoZero *z,SyncStats *out)
{
  *out=z->stats;
  out->elapsed_us=(uint16_t)(z->previous-z->first);
  const uint32_t expected=(SYNC_COUNT-1U)*(1000000U/MINI_FOC_HZ);
  if(out->down!=SYNC_COUNT || out->cnt_max>MINI_FOC_CC4 ||
     out->period_min<46U || out->period_max>54U ||
     out->elapsed_us+4U<expected || out->elapsed_us>expected+4U)return SYNC_CADENCE;
  uint16_t zero[3];
  for(unsigned k=0;k<3;k++) {
    if(!out->low[k] || out->high[k]>=4095U)return SYNC_CLIPPED;
    if(out->high[k]-out->low[k]>SYNC_SPAN)return SYNC_UNSTABLE;
    zero[k]=(uint16_t)((z->sum[k]+SYNC_CAL/2U)/SYNC_CAL);
  }
  /* Same ordering and rounding as MiniAdc_Zero and CurrentStats_Analyze. */
  for(unsigned k=0;k<3;k++)if(zero[k]<1024U || zero[k]>3072U)return SYNC_BIAS;
  for(unsigned k=0;k<3;k++) {
    out->check_mean[k]=(z->check_sum[k]+SYNC_CHECK/2U)/SYNC_CHECK;
    int32_t err=(int32_t)z->check_sum[k]-zero[k]*SYNC_CHECK;
    out->error_sum[k]=err;
    if(zero[k]<1920 || zero[k]>2176 ||
       err< -SYNC_DRIFT*SYNC_CHECK || err>SYNC_DRIFT*SYNC_CHECK)return SYNC_BIAS;
  }
  for(unsigned k=0;k<3;k++)out->zero[k]=zero[k];
  return SYNC_PASS;
}
#endif
