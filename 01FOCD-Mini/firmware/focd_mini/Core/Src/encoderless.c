#include "motion_export.h"
#include "encoderless.h"
#include "motion_supply_config.h"
#include <limits.h>
#include <string.h>
#include "mini_memory.h"

MOTION_SWDEXPORT volatile EncoderlessReport encoderless_report;
MOTION_SWDEXPORT volatile int32_t encoderless_matrix[ENCODERLESS_MATRIX_WORDS];
static const uint16_t phases[6] = {0U,32768U,21845U,54613U,43690U,10922U};
static inline __attribute__((always_inline)) void clear_command(EncoderlessCommand *o)
{
  /* Fixed control payload: direct stores keep the hot frame off the
   * compiler-outlined generic Flash clear routine. */
  if(o){o->phase=0;o->id_ref_ma=o->vd_mv=0;o->active=o->done=o->voltage_mode=false;}
}
static void trip(Encoderless *e, EncoderlessFault f) {
  if (e->fault == ENCODERLESS_FAULT_NONE) e->fault=f;
  e->state=ENCODERLESS_FAULT; e->qualified=false;
}
void Encoderless_Init(Encoderless *e) { if(e) memset(e,0,sizeof(*e)); }
MOTION_OUTLINE bool Encoderless_StartProbe(Encoderless *e,uint16_t mv) {
  if(!e || e->fault!=ENCODERLESS_FAULT_NONE || mv<100U || mv>200U) { if(e && e->fault==ENCODERLESS_FAULT_NONE) trip(e,ENCODERLESS_FAULT_CONFIG); return false; }
  const bool clean=e->state==ENCODERLESS_IDLE && e->counter==0U && e->probe_voltage_mv==0U;
  e->voltage_rotate=false;e->state=ENCODERLESS_PROBING; e->qualified=false; e->counter=0; e->probe_stage=0; e->probe_voltage_mv=mv;
  /* Volatile typed stores avoid a byte-at-a-time nano-libc memset in the ISR. */
  if(!clean)
  {
    for(unsigned row=0;row<6;row++)for(unsigned ph=0;ph<3;ph++)
      ((volatile int32_t (*)[3])e->probe_sum)[row][ph]=0;
    for(unsigned i=0;i<18;i++)((volatile int32_t *)e->matrix)[i]=0;
  }
  e->peak_ma=0; e->primary_min_ma=0; e->primary_max_ma=0; e->common_sign=0; return true;
}
static bool evaluate(Encoderless *e) {
  int32_t delta[3][3]; int32_t magnitude[3][3]; int primary[3]; int common=0;
  int32_t maxp=0,minp=INT_MAX;
  for(unsigned row=0;row<6;row++) for(unsigned ph=0;ph<3;ph++) e->matrix[row*3U+ph]=(int32_t)(e->probe_sum[row][ph]/20);
  for(unsigned l=0;l<3;l++) {
    int best=0,bestidx=-1; int32_t vals[3];
    for(unsigned p=0;p<3;p++) {
      /* Each matrix entry is an int32 probe sum divided by 20, so its
       * magnitude is at most 107374182. The pair difference is bounded by
       * 214748364 and halving it is safe in signed 32-bit arithmetic. */
      const int32_t d=(e->matrix[(2*l)*3+p]-e->matrix[(2*l+1)*3+p])/2;
      delta[l][p]=d; magnitude[l][p]=d<0?-d:d; vals[p]=d;
      if(magnitude[l][p]>best) {best=magnitude[l][p];bestidx=(int)p;}
    }
    if(best<12) {trip(e,ENCODERLESS_FAULT_LOW_SIGNAL);return false;}
    for(unsigned p=0;p<3;p++) if((int)p!=bestidx) {
      int32_t lo=best/5,hi=(best*4)/5;
      if((int64_t)vals[p]*delta[l][bestidx]>=0) {trip(e,ENCODERLESS_FAULT_SIGN);return false;}
      if(magnitude[l][p]<lo || magnitude[l][p]>hi) {trip(e,ENCODERLESS_FAULT_BALANCE);return false;}
    }
    primary[l]=bestidx; int s=delta[l][bestidx]>0?1:-1;
    if(common && common!=s) {trip(e,ENCODERLESS_FAULT_SIGN);return false;} common=s;
    if(best>maxp) maxp=best;
    if(best<minp) minp=best;
  }
  if(primary[0]==primary[1]||primary[0]==primary[2]||primary[1]==primary[2]) {trip(e,ENCODERLESS_FAULT_DUPLICATE);return false;}
  for(unsigned l=0;l<3;l++) {
    /* Three bounded deltas sum within +/-322122546. */
    int32_t residual=delta[l][0]+delta[l][1]+delta[l][2];
    if(residual<0) residual=-residual;
    if(residual>30) {trip(e,ENCODERLESS_FAULT_BALANCE);return false;}
  }
  /* minp is at most 107374182, so doubling it also stays in int32. */
  if(maxp>2*minp) {trip(e,ENCODERLESS_FAULT_GAIN_SKEW);return false;}
  for(unsigned l=0;l<3;l++) {e->order[l]=(uint8_t)primary[l];e->polarity[l]=(int8_t)common;}
  e->identity_map=common==1 && primary[0]==0 && primary[1]==1 && primary[2]==2;
  e->common_sign=(int8_t)common; e->primary_min_ma=minp;e->primary_max_ma=maxp;e->qualified=true;e->state=ENCODERLESS_QUALIFIED;return true;
}
MOTION_OUTLINE bool Encoderless_ProbeStep(Encoderless *e,const int32_t raw[3],EncoderlessCommand *o) {
  clear_command(o); if(!e||!raw||!o||e->state!=ENCODERLESS_PROBING)return false;
  int32_t residual=0;
  for(unsigned p=0;p<3;p++) {
    int32_t a=raw[p];
    /* Reject before abs/sum: accepted magnitudes<=150, sum<=450 mA. */
    if(a>150 || a< -150){trip(e,ENCODERLESS_FAULT_CURRENT);return false;}
    int32_t mag=a<0?-a:a;
    if(mag>e->peak_ma)e->peak_ma=mag;
    residual+=a;
  }
  if(residual<0) residual=-residual;
  if(residual>30){trip(e,ENCODERLESS_FAULT_CURRENT);return false;}
  uint32_t local=e->counter%240U; unsigned st=e->counter/240U; e->probe_stage=(uint8_t)st;
  o->phase=phases[st];o->voltage_mode=true;
  if(local<40U){o->active=true;o->vd_mv=e->probe_voltage_mv;if(local>=20U)for(unsigned p=0;p<3;p++)e->probe_sum[st][p]+=raw[p];}
  e->counter++;
  if(e->counter>=ENCODERLESS_PROBE_TICKS){e->probe_stage=6U;o->active=false;o->done=true;return evaluate(e);}
  return true;
}
static void configure_rotate(Encoderless *e,int32_t mhz,uint32_t ms) {
  e->state=ENCODERLESS_ROTATING;e->counter=0;e->electrical_mhz=mhz;e->duration_ticks=ms*20U;e->align_ticks=5000U;e->ramp_ticks=5000U;e->stop_ticks=2000U;
  /* Current rotation continues its measured/aligned start phase. */
  if(e->voltage_rotate)e->phase_accum=0;
  e->phase_remainder=0;
  const uint64_t mag=(uint64_t)(mhz<0?-(int64_t)mhz:mhz);
  if(e->soft_start && !e->voltage_rotate && mag>MOTION_3S_RAMP_THRESHOLD_MHZ)
    e->ramp_ticks=MOTION_3S_RAMP_MS*(ENCODERLESS_TICK_HZ/1000U);
  const uint64_t turn=mag*4294967296ULL;
#ifdef FOCD_MOTION_SERVO
  /* Factor 1024 out of numerator and denominator exactly. Both supported
   * ramps are even and the sum of two reduced residues fits uint32. */
  _Static_assert(MOTION_3S_RAMP_MS*20U<=50000U && ENCODERLESS_TICK_HZ==20000U,"DDS bounds");
  e->phase_denominator=390625U*(e->ramp_ticks/10U);
  /* turn/20,000,000 = (mag*65536)*256/78125. Split the numerator
   * before shifting to keep every quotient exact in 32-bit hardware.
   * No sequential 64-bit divisions in the arm slot. */
  _Static_assert(ENCODERLESS_MAX_ELECTRICAL_MHZ<=65535U,"bounded rotation frequency");
  uint32_t scaled=(uint32_t)mag<<16;
  uint32_t frac=(scaled%78125U)<<8;
  e->phase_const_whole=((scaled/78125U)<<8)+frac/78125U;
  e->phase_const_remainder=(frac%78125U)*(e->ramp_ticks/2U);
  e->phase_increment_whole=e->phase_const_whole/(2U*e->ramp_ticks);
  e->phase_increment_remainder=(uint32_t)(turn>>10)-e->phase_increment_whole*e->phase_denominator;
  e->phase_accel_whole=e->phase_const_whole/e->ramp_ticks;
  e->phase_accel_remainder=(uint32_t)(turn>>9)-e->phase_accel_whole*e->phase_denominator;
#else
  e->phase_denominator=40000000ULL*e->ramp_ticks;
  e->phase_increment_whole=(uint32_t)(turn/e->phase_denominator);
  e->phase_increment_remainder=turn%e->phase_denominator;
  e->phase_accel_whole=(uint32_t)((2ULL*turn)/e->phase_denominator);
  e->phase_accel_remainder=(2ULL*turn)%e->phase_denominator;
  e->phase_const_whole=(uint32_t)(turn/20000000ULL);
  e->phase_const_remainder=(turn%20000000ULL)*(2ULL*e->ramp_ticks);
#endif
}
MOTION_OUTLINE bool Encoderless_StartRotate(Encoderless *e,int32_t mhz,uint16_t ma,uint32_t ms) {
  if(!e||e->fault!=ENCODERLESS_FAULT_NONE||!e->qualified||mhz==0||mhz>ENCODERLESS_MAX_ELECTRICAL_MHZ||mhz<-ENCODERLESS_MAX_ELECTRICAL_MHZ||ma==0||ma>ENCODERLESS_MAX_DRIVE_MA||ms<500U||ms>ENCODERLESS_MAX_DURATION_MS){if(e&&e->fault==ENCODERLESS_FAULT_NONE)trip(e,ENCODERLESS_FAULT_CONFIG);return false;}
  e->voltage_rotate=false;e->target_ma=ma;configure_rotate(e,mhz,ms);
  return true;
}
MOTION_OUTLINE bool Encoderless_StartVoltageRotate(Encoderless *e,int32_t mhz,uint16_t mv,uint32_t ms) {
  if(!e||e->fault!=ENCODERLESS_FAULT_NONE||!e->qualified||mhz==0||mhz>ENCODERLESS_MAX_ELECTRICAL_MHZ||mhz<-ENCODERLESS_MAX_ELECTRICAL_MHZ||mv<100U||mv>ENCODERLESS_MAX_VOLTAGE_MV||ms<500U||ms>3000U){if(e&&e->fault==ENCODERLESS_FAULT_NONE)trip(e,ENCODERLESS_FAULT_CONFIG);return false;}
  e->voltage_rotate=true;e->probe_voltage_mv=mv;e->target_ma=0U;configure_rotate(e,mhz,ms);
  return true;
}
MOTION_FASTCODE bool Encoderless_RotateStep(Encoderless *e,EncoderlessCommand *o) {
  clear_command(o);if(!e||!o||e->state!=ENCODERLESS_ROTATING)return false;
  uint32_t t=e->counter++, total=e->duration_ticks;
  o->voltage_mode=e->voltage_rotate;
  if(t>=total-1U){e->state=ENCODERLESS_DONE;o->done=true;return true;}
  uint32_t runend=total-e->stop_ticks;
  /* The bounded voltage path aligns at its requested low voltage. The phase
   * velocity still ramps; avoid dwelling in the measured sub-60 mV region.
   * Current-control commands retain their original current ramp. */
  if(t<e->align_ticks){o->phase=(uint16_t)(e->phase_accum>>16);if(e->voltage_rotate)o->vd_mv=e->probe_voltage_mv;else o->id_ref_ma=(int32_t)(e->target_ma*t/e->align_ticks);o->active=true;return true;}
  uint32_t elapsed=t-e->align_ticks;
  if(t<runend) {
    uint32_t delta;
    if(elapsed<e->ramp_ticks)
    {
      __typeof__(e->phase_remainder) sum=e->phase_remainder+e->phase_increment_remainder;
      uint32_t carry=(sum>=e->phase_denominator);
      if(carry)sum-=e->phase_denominator;
      e->phase_remainder=sum;
      delta=e->phase_increment_whole+carry;

      sum=e->phase_increment_remainder+e->phase_accel_remainder;
      carry=(sum>=e->phase_denominator);
      if(carry)sum-=e->phase_denominator;
      e->phase_increment_remainder=sum;
      e->phase_increment_whole+=e->phase_accel_whole+carry;
    }
    else
    {
      __typeof__(e->phase_remainder) sum=e->phase_remainder+e->phase_const_remainder;
      uint32_t carry=(sum>=e->phase_denominator);
      if(carry)sum-=e->phase_denominator;
      e->phase_remainder=sum;
      delta=e->phase_const_whole+carry;
    }
    e->phase_accum += e->electrical_mhz<0?0U-delta:delta;
  }
  o->phase=(uint16_t)(e->phase_accum>>16);
  if(e->voltage_rotate){o->vd_mv=e->probe_voltage_mv;if(t>=runend){uint32_t rem=total-t;o->vd_mv=(int32_t)((uint32_t)e->probe_voltage_mv*rem/e->stop_ticks);}}
  else {o->id_ref_ma=(int32_t)e->target_ma;if(t>=runend){uint32_t rem=total-t;o->id_ref_ma=(int32_t)(e->target_ma*rem/e->stop_ticks);}}
  o->active=true;return true;
}
MOTION_OUTLINE bool Encoderless_StartAlign(Encoderless *e,uint16_t phase,uint16_t ma,uint32_t ms) {
  if(!e||e->fault!=ENCODERLESS_FAULT_NONE||!e->qualified||ma==0U||ma>ENCODERLESS_MAX_ALIGN_MA||ms<500U||ms>3000U) {
    if(e&&e->fault==ENCODERLESS_FAULT_NONE)trip(e,ENCODERLESS_FAULT_CONFIG);
    return false;
  }
  e->voltage_rotate=false;e->state=ENCODERLESS_ALIGNING;e->counter=0;e->phase_accum=(uint32_t)phase<<16;
  e->target_ma=ma;e->duration_ticks=ms*20U;e->align_ticks=5000U;e->stop_ticks=2000U;
  return true;
}
#if defined(FOCD_MOTION_CONTROL_DIVIDER) && FOCD_MOTION_CONTROL_DIVIDER == 2
MOTION_FASTCODE
#else
MOTION_OUTLINE
#endif
bool Encoderless_AlignStep(Encoderless *e,EncoderlessCommand *o) {
  clear_command(o);if(!e||!o||e->state!=ENCODERLESS_ALIGNING)return false;
  uint32_t t=e->counter++,total=e->duration_ticks,runend=total-e->stop_ticks;
  o->voltage_mode=false;o->phase=(uint16_t)(e->phase_accum>>16);
  if(t>=total-1U){e->state=ENCODERLESS_DONE;o->done=true;return true;}
  if(t<e->align_ticks)o->id_ref_ma=(int32_t)(e->target_ma*t/e->align_ticks);
  else if(t>=runend)o->id_ref_ma=(int32_t)(e->target_ma*(total-t)/e->stop_ticks);
  else o->id_ref_ma=(int32_t)e->target_ma;
  o->active=true;return true;
}
void Encoderless_Map(const Encoderless *e,const MiniAdcSample *in,MiniAdcSample *out) {
  if(!out) return;
  if(!in) {*out=(MiniAdcSample){0};return;}
  MiniAdcSample source=*in;
  *out=source;
  if(!e||!e->qualified)return;
  for(unsigned l=0;l<3;l++) out->ma[l]=e->polarity[l]*source.ma[e->order[l]];
}
void Encoderless_Stop(Encoderless *e) { if(!e)return;if(e->fault!=ENCODERLESS_FAULT_NONE){e->state=ENCODERLESS_FAULT;return;} if(e->state==ENCODERLESS_ROTATING||e->state==ENCODERLESS_ALIGNING){e->state=e->qualified?ENCODERLESS_QUALIFIED:ENCODERLESS_IDLE;}else if(e->state==ENCODERLESS_PROBING){e->state=ENCODERLESS_IDLE;e->qualified=false;} }
static void write_report_fields(const Encoderless *e,volatile EncoderlessReport *r) {
  r->magic=ENCODERLESS_REPORT_MAGIC;r->abi=ENCODERLESS_REPORT_ABI;r->state=e->state;r->fault=e->fault;r->qualified=e->qualified;
  r->polarity=e->common_sign;
  r->order_packed=(uint32_t)e->order[0]|((uint32_t)e->order[1]<<8)|((uint32_t)e->order[2]<<16);
  r->counter=e->counter;r->phase=(int32_t)(e->phase_accum>>16);r->electrical_mhz=e->electrical_mhz;r->target_ma=e->target_ma;r->probe_stage=e->probe_stage;r->peak_ma=(uint32_t)e->peak_ma;r->primary_min_ma=e->primary_min_ma;r->primary_max_ma=e->primary_max_ma;
}
void Encoderless_PublishReport(const Encoderless *e,volatile EncoderlessReport *r) {
  if(!e||!r)return;
  uint32_t g=r->generation+1U;if(!(g&1U))g++;r->generation=g;
  __asm volatile ("" ::: "memory");
  write_report_fields(e,r);
  __asm volatile ("" ::: "memory");
  r->generation=g+1U;
}
void Encoderless_Publish(const Encoderless *e,volatile EncoderlessReport *r,volatile int32_t m[18]) {
  if(!e||!r||!m)return;
  uint32_t g=r->generation+1U;if(!(g&1U))g++;r->generation=g;
  __asm volatile ("" ::: "memory");
  write_report_fields(e,r);
  for(unsigned i=0;i<18;i++){m[i]=e->matrix[i];}
  r->generation=g+1U;
}





