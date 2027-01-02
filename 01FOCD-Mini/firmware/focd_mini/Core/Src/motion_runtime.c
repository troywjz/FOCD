#include "motion_runtime.h"
#include "motion_supply_config.h"
#include <stddef.h>
#include "mini_memory.h"
#include "motion_export.h"
#include "motion_cpu_profile.h"
#define MOTION_ADC_TRIP_MAGIC 0x4D415452U
MOTION_SWDEXPORT volatile MotionAdcTrip motion_adc_trip;
MOTION_SWDEXPORT volatile uint32_t motion_voltage_residual_events;
MOTION_SWDEXPORT volatile uint32_t motion_weak_magnet_frames;
#ifdef FOCD_MOTION_SERVO
/* 32 ms of pre-STOP history. Record after the outer loop, off the PI slot. */
typedef struct { int16_t position_low,speed,request,measured; } ServoTrace;
MOTION_SWDEXPORT volatile ServoTrace servo_history[32];
MOTION_SWDEXPORT volatile uint32_t servo_history_count;
/* Store the diagnostic snapshot on slot 8 without occupying fast SRAM. */
static MOTION_OUTLINE bool sample_servo_state(MotionRuntime *r)
{
#ifdef FOCD_SERVO_FIELD
  if(r->field.active && r->motor.running && r->held_valid){
#ifdef FOCD_SERVO_MONITOR
    /* The dedicated residual record replaces the invalid current history
     * point. This branch does not service mechanical stall detection. */
    if(r->voltage_residual_streak)return false;
#endif
    int32_t q=r->field.torque;
    int32_t measured=q?(r->held_output.id_ma*r->field.d+r->held_output.iq_ma*r->field.q)/q:0;
    servo_history[servo_history_count&31U]=(ServoTrace){(int16_t)r->feedback.position,
      r->field.error,(int16_t)q,(int16_t)measured};
    ++servo_history_count;
    return false;
  }
#endif
  if(r->cfg.encoderless || !r->motor.running || !r->held_valid){
    r->stall.direction=0;
    return false;
  }
  /* Keep the entry transient instead of 32 identical stalled samples.
   * The guard below continues to observe every 1 ms without interruption. */
  if(!r->stall.direction || r->elapsed_ms-r->stall.since_ms<=6U){
    servo_history[servo_history_count&31U]=(ServoTrace){(int16_t)r->feedback.position,
      (int16_t)r->feedback.speed,(int16_t)r->motor.iq,(int16_t)r->held_output.iq_ma};
    ++servo_history_count;
  }
  return ServoStall_Check(&r->stall,&r->motor,r->feedback.position,r->elapsed_ms);
}
#if FOCD_SERVO_RIPPLE_MA
static inline int32_t ripple_map(uint32_t angle)
{
  unsigned bin=angle>>4;
  int32_t left=servo_ripple_table[bin],right=servo_ripple_table[(bin+1U)&1023U];
  int32_t ma=left+(((right-left)*(int32_t)(angle&15U)+8)>>4);
  if(ma>FOCD_SERVO_RIPPLE_MA)ma=FOCD_SERVO_RIPPLE_MA;
  if(ma< -FOCD_SERVO_RIPPLE_MA)ma= -FOCD_SERVO_RIPPLE_MA;
  return ma;
}
/* The commissioning-specific lookup belongs on the quiet SSI slot. */
static MOTION_OUTLINE void prepare_ripple(MotionRuntime *r)
{
  if(!r->motor.running || r->motor.mode!=MOT_VELOCITY || !r->motor.target || r->cfg.encoderless ||
     r->cfg.foc.direction!=1 || r->cfg.foc.pole_pairs!=7 || r->cfg.allow_weak_magnet ||
     r->cfg.foc.zero_count!=SERVO_RIPPLE_ZERO_COUNT ||
     r->cfg.foc.min_bus_mv<MOTION_SUPPLY_3S_MIN_MV)return;
  uint32_t angle=((uint32_t)r->feedback.position-FOCD_SERVO_RING_SHIFT)&16383U;
  int32_t ma=ripple_map(angle);

  /* Raw angle is used for preview only. The measured feedback, travel
   * and protection limits remain independent of the local correction.
   * 全圈查表和局部预补偿均在最终电流限幅、斜率限制之前。 */
  /* The four calibrated windows fit wholly in their 1024-count sectors.
   * Direct indexing keeps slot cost independent of the number of peaks. */
  static const struct { int16_t count,ma,cps; } crests[16]=SERVO_CRESTS;
  int32_t speed=r->feedback.speed,request=r->motor.velocity;
  int32_t sign=request<0?-1:1;
  unsigned i=angle>>10;
  int32_t x=sign*(crests[i].count-(int32_t)angle);
  bool approach=sign*crests[i].ma>0 && sign*r->motor.target>=SERVO_STALL_SPEED_CPS &&
    x>=-SERVO_APPROACH_DECAY-SERVO_APPROACH_EXIT && x<SERVO_APPROACH_HOLD+SERVO_APPROACH_RISE;
  r->motor.crest_cps=0;
  if(approach){
    int32_t weight=1024;
    if(x>SERVO_APPROACH_HOLD)
      weight-=(x-SERVO_APPROACH_HOLD)*1024/SERVO_APPROACH_RISE;
    else if(x< -SERVO_APPROACH_EXIT)weight+=(x+SERVO_APPROACH_EXIT)*1024/SERVO_APPROACH_DECAY;
    ma+=(crests[i].ma-ma)*weight/1024;
    int32_t lead=crests[i].cps-sign*r->motor.target;
    if(lead>0 && r->motor.cfg.max_speed>=(uint32_t)crests[i].cps)
      r->motor.crest_cps=(int16_t)(sign*lead*weight/1024);
  }
  int32_t excess=ma>0?speed-request-r->motor.crest_cps:request+r->motor.crest_cps-speed;
  if(approach)excess=(excess-SERVO_APPROACH_TAPER_CPS)/4;
  else excess=(excess-SERVO_RIPPLE_TAPER_CPS)/2;
  int32_t scale=request<0?-request:request;
  if(scale>1024)scale=1024;
  if(((speed>0 && ma>0)||(speed<0 && ma<0)) && excess>0 && scale>1024-excess)
    scale=excess<1024?1024-excess:0;
  r->motor.ripple_ma=(int8_t)(ma*scale/1024);
  r->motor.ripple_ready=true;
}
#ifdef FOCD_SERVO_FIELD
MOTION_SWDEXPORT const uint32_t servo_field_profile=0x31444c46U;
static inline int32_t field_error(const MotionRuntime *r,uint16_t phase)
{
  uint32_t rotor=((uint32_t)r->feedback.position-SERVO_RIPPLE_ZERO_COUNT)*FIELD_PHASE_PER_COUNT;
  return (int16_t)(phase-rotor);
}

/* The probe and anchor must agree with the measured installation. A new
 * alignment is required for each leg. The DDS remains the observed reference. */
static MOTION_OUTLINE bool start_field(MotionRuntime *r)
{
  Encoderless *e=&r->electrical;
  bool anchored=r->field.anchored;
  r->field.active=false;r->field.anchored=false;
  r->foc.cfg.kp_q12=r->cfg.foc.kp_q12;
  r->foc.cfg.ki_step_q12=r->cfg.foc.ki_step_q12;
  if(!e->soft_start || (r->motor.mode!=MOT_ALIGN && r->motor.mode!=MOT_OPENLOOP))return true;
  if(!e->qualified || !e->identity_map || !r->cfg.sensor_tracking || r->cfg.allow_weak_magnet ||
     !r->cfg.operating_zero_valid || e->target_ma>FIELD_MAX_MA || r->cfg.adc.gain_mv_per_a!=1200U)
    return false;
  int32_t err=field_error(r,(uint16_t)(e->phase_accum>>16));
  if(r->motor.mode==MOT_ALIGN){
    if(err>1024 || err< -1024)return false;
    r->field.anchored=true;
    return true;
  }
  if(!anchored || err>FIELD_ERROR_LIMIT || err< -FIELD_ERROR_LIMIT)return false;
  r->field.error=(int16_t)err;
  r->field.phase=(uint16_t)(e->phase_accum>>16);
  r->field.torque=r->field.cogging=r->field.d=r->field.q=r->field.vd=r->field.vq=0;
#ifdef FOCD_SERVO_REMOUNT
  r->field.map_ma=0;
#endif
  r->field.active=true;
  r->foc.cfg.kp_q12=FIELD_KP_Q12;
  r->foc.cfg.ki_step_q12=FIELD_KI_STEP_Q12;
  return true;
}

/* Split the 1 kHz work over quiet SSI slots. The lag derivative measures
 * reference speed minus rotor speed including the original slew profile. */
#ifdef FOCD_SERVO_PAIRED_ADC
static MOTION_FASTCODE __attribute__((optimize("Os"))) bool plan_field(MotionRuntime *r)
#else
static MOTION_OUTLINE bool plan_field(MotionRuntime *r)
#endif
{
  Encoderless *e=&r->electrical;
#ifdef FOCD_SERVO_REMOUNT
  /* 200 us before the crest preview. Shift only the feedforward lookup.
   * Use live feedback for tracking and shutdown. */
  if(r->frames==6U){
    static const int8_t pos[8]=FIELD_MAP_POS,neg[8]=FIELD_MAP_NEG;
    uint32_t a=((uint32_t)r->feedback.position-FOCD_SERVO_RING_SHIFT)&16383U;
    int offset=(e->electrical_mhz<0?neg:pos)[a>>11];
    r->field.map_ma=(int8_t)ripple_map((a+offset)&16383U);
    return true;
  }
#endif
  if(r->frames==10U){
    static const int16_t positive[16]=FIELD_PEAKS_POS,negative[16]=FIELD_PEAKS_NEG;
    unsigned angle=((uint32_t)r->feedback.position-FOCD_SERVO_RING_SHIFT)&16383U;
    /* Preserve the measured instruction layout of each image with GCC LTO. */
#ifdef FOCD_SERVO_REMOUNT
    int32_t sign=e->electrical_mhz<0?-1:1;
    int32_t ma=r->field.map_ma;
#else
    int32_t ma=ripple_map(angle);
    int32_t sign=e->electrical_mhz<0?-1:1;
#endif
    int32_t crest=(sign>0?positive:negative)[angle>>10];
#ifdef FIELD_REMOUNT_CREST
    if(crest==FIELD_POS_SECTOR6 && angle>=FIELD_REMOUNT_CREST-FIELD_PREVIEW)
      crest=FIELD_REMOUNT_CREST;
#endif
    int32_t ahead=sign*(crest-(int32_t)angle);
    bool ramp=e->counter<e->align_ticks+e->ramp_ticks;
    if(ramp)ahead+=FIELD_RAMP_SHIFT;
    /* A fitted map can brake too early as an adjacent pole enters a well.
     * Only clip the opposing feedforward when the rotor is behind. */
    if(sign*r->field.error>0 && sign*ma< -FIELD_OPPOSING_MA)ma= -sign*FIELD_OPPOSING_MA;
    if(e->counter>e->align_ticks && e->counter<e->duration_ticks-e->stop_ticks &&
       crest && ahead>=-48 && ahead<FIELD_PREVIEW){
      /* Fade the spatial assist when already ahead. Leave the base map
       * and damping intact, and never offset the measured tracking error. */
      int32_t weight=ahead>64?FIELD_PREVIEW-ahead:ahead<16?48+ahead:64;
      int32_t lead= -sign*r->field.error;
      /* During the ramp retain the original run-up through a detent.
       * Only fade below that bound once the DDS is at cruise speed. */
      if(lead>=8192)weight=0;
      else if(lead>0 && !ramp){
#ifdef FOCD_SERVO_REMOUNT
        /* Keep reverse support through the 15827 and 788 detents. Only
         * taper the preview, never the measured phase error or PD brake. */
        if(sign<0)lead/=2;
#endif
        weight=lead>=FIELD_TAPER_PHASE?0:weight*(FIELD_TAPER_PHASE-lead)/FIELD_TAPER_PHASE;
      }
      /* The initial speed ramp can lag a rotor leaving its detent.
       * Offset premature braking locally, before the same current/slew clamps. */
      int32_t assist=FIELD_MAX_MA+FIELD_CREST_LEAD+(ramp?FIELD_RAMP_BIAS:0);
      ma+=(sign*assist-ma)*weight/64;
    }
    r->field.cogging=(int16_t)ma;
  }else if(r->frames==12U){
    uint16_t phase=(uint16_t)(e->phase_accum>>16);
    int32_t err=field_error(r,phase);
    if(err>FIELD_ERROR_LIMIT || err< -FIELD_ERROR_LIMIT)return false;
    int32_t q=r->field.cogging+err/FIELD_P_DIV+(err-r->field.error)/FIELD_D_DIV+
      (int16_t)(phase-r->field.phase)/FIELD_SPEED_DIV;
    r->field.phase=phase;
    r->field.error=(int16_t)err;
    int32_t old=r->field.torque;
    if(q>old+FIELD_SLEW_MA_MS)q=old+FIELD_SLEW_MA_MS;
    if(q<old-FIELD_SLEW_MA_MS)q=old-FIELD_SLEW_MA_MS;
    /* Bound the coming millisecond by the minimum of its ramp endpoints. */
    uint32_t t=e->counter,remain=e->duration_ticks-t;
    int32_t cap=(int32_t)e->target_ma;
    if(t<e->align_ticks)cap=(int32_t)(e->target_ma*t/e->align_ticks);
    if(remain<e->stop_ticks+24U)cap=remain<=24U?0:(int32_t)(e->target_ma*(remain-24U)/e->stop_ticks);
    r->field.torque=(int16_t)(q>cap?cap:q< -cap?-cap:q);
  }else if(r->frames==14U){
    /* Advance the commanded current toward the trajectory by at most
     * half the measured lag. Never move the DDS or the tracking guard.
     * 只移动电流矢量，保留独立的磁场轨迹和原始编码器行程。 */
    int32_t q=r->field.torque;
    int32_t lead=r->field.error/2;
    if(lead>FIELD_ADVANCE_MAX)lead=FIELD_ADVANCE_MAX;
    if(lead< -FIELD_ADVANCE_MAX)lead= -FIELD_ADVANCE_MAX;
    uint16_t theta=(uint16_t)(r->field.error-lead);
    int32_t d=q*MiniFoc_SinQ15(theta)/32768;
    q=q*MiniFoc_SinQ15((uint16_t)(theta+16384U))/32768;
    r->field.d=(int16_t)d;r->field.q=(int16_t)q;
    r->field.vd=(int16_t)Servo_QFeedforward(d);
    r->field.vq=(int16_t)Servo_QFeedforward(q);
  }
  return true;
}
#endif
#endif
#endif
#ifdef FOCD_MOTION_RECITAL
_Static_assert(RECITAL_ROTATE_MV<=500,"3S rotating music voltage ceiling");
_Static_assert(RECITAL_BOOST_MA+RECITAL_AUDIO_MA<=200,"rotation headroom");
/* Sampled d-axis current min/max, q-axis peak, peak mechanical displacement. */
MOTION_SWDEXPORT volatile int32_t recital_peaks[4];
MOTION_SWDEXPORT volatile int32_t recital_tracking[2];
/* One-time mode admission runs with the bridge inhibited. */
static MOTION_OUTLINE bool prepare_recital(MotionRuntime *r,uint16_t angle)
{
  if(r->motor.mode==MOT_ROTATING_MUSIC && (r->cfg.foc.min_bus_mv<MOTION_SUPPLY_3S_MIN_MV ||
     r->music.end_tick<MINI_FOC_HZ || r->music.end_tick>RECITAL_MAX_ROTATE_TICKS ||
     r->cfg.foc.max_bus_mv>MOTION_SUPPLY_3S_MAX_MV ||
     r->foc.pwm_top!=MINI_FOC_COMPARE_MAX ||
     r->cfg.foc.max_current_ma!=200U))
    return false;
  if(r->motor.mode==MOT_ROTATING_MUSIC)
    r->foc.cfg.max_voltage_mv=RECITAL_ROTATE_MV;
  r->music.origin=r->feedback.position;
  r->music.rotating=r->motor.mode==MOT_ROTATING_MUSIC;
  r->music.field_ma=0;
  r->music.travel_error=0;
  r->music.target_speed=0;
  r->music.planned_phase=0U;
  r->music.planned_speed=0;
  r->music.field_phase=(uint16_t)((angle-RECITAL_ZERO)*4U*RECITAL_PAIRS);
  r->music.q_error_sum=0;
  return true;
}
/* The raw derivative of two weak-field SSI readings can jump by tens of
 * thousands of counts/s while stationary. Smooth the 64 ms idle estimate
 * once more for 16 ms. The running limiter still sees the 8 ms estimate. */
static MOTION_OUTLINE void idle_speed(MotionRuntime *r,int speed)
{
  r->speed_q8+=(speed*256-r->speed_q8)/64;
  r->feedback.speed+=(r->speed_q8/256-r->feedback.speed)/16;
}
/* Slots 4/14 plan for slots 8/18. Each SSI slot consumes two score ticks.
 * Keep the division-heavy profile off the position feedback frame. */
static MOTION_OUTLINE void plan_music_field(MotionMusic *m)
{
  uint32_t t=m->tick+4U;
  if(t>m->end_tick)t=m->end_tick;
  m->planned_phase=Recital_Advance(t,m->end_tick);
  uint32_t edge=t<m->end_tick-t?t:m->end_tick-t;
  uint32_t elapsed=edge>RECITAL_FADE_TICKS?edge-RECITAL_FADE_TICKS:0;
  if(elapsed>RECITAL_RAMP_TICKS)elapsed=RECITAL_RAMP_TICKS;
  m->planned_speed=(int32_t)(elapsed*16384U/RECITAL_RAMP_TICKS);
}
/* 2 kHz on SSI slots. Track absolute travel, including encoder wraps,
 * so stopping or slipping by an entire pole pair cannot go unnoticed. */
static MOTION_OUTLINE bool update_music_field(MotionRuntime *r,bool neutral)
{
  MotionMusic *m=&r->music;
  const uint32_t advance=m->planned_phase;
  const int32_t expected=m->origin+(int32_t)(advance/(4U*RECITAL_PAIRS));
  const int32_t error=r->feedback.position-expected;
  if(error>RECITAL_MAX_TRACK_ERROR || error< -RECITAL_MAX_TRACK_ERROR)return false;
  const int32_t mag=error<0?-error:error;
  if(mag>recital_peaks[3])recital_peaks[3]=mag;
  /* Always check the true elapsed trajectory. No new drive vector is
   * needed for a rejected sample. The next phase step stays bounded. */
  if(neutral)return true;
  /* Damp velocity ripple about the trajectory, without integrating drift.
   * Limit the phase correction and the electrical step independently. */
  int32_t speed=m->planned_speed;
  int32_t correction=(speed-r->feedback.speed)/RECITAL_DAMPING_DIV;
  if(correction>RECITAL_DAMPING_LIMIT)correction=RECITAL_DAMPING_LIMIT;
  if(correction< -RECITAL_DAMPING_LIMIT)correction=-RECITAL_DAMPING_LIMIT;
  int32_t lead=correction-error;
  if(lead>RECITAL_LEAD_LIMIT)lead=RECITAL_LEAD_LIMIT;
  if(lead< -RECITAL_LEAD_LIMIT)lead=-RECITAL_LEAD_LIMIT;
  uint16_t target=(uint16_t)((r->feedback.position+lead-RECITAL_ZERO)*4*RECITAL_PAIRS);
  int32_t step=(uint16_t)(target-m->field_phase);
  if(step>=32768)step-=65536;
  if(step>RECITAL_PHASE_STEP)step=RECITAL_PHASE_STEP;
  if(step< -RECITAL_PHASE_STEP)step=-RECITAL_PHASE_STEP;
  m->field_phase=(uint16_t)(m->field_phase+step);
  /* Leave the saturated current frame its full preload budget. Cache the
   * transform on this SSI slot without advancing the FOC phase guard. */
  /* The very first FOC sample computes its own transform unconditionally. */
  if(r->foc.started) {
    r->foc.sine_q15=(int16_t)MiniFoc_SinQ15(m->field_phase);
    r->foc.cosine_q15=(int16_t)MiniFoc_SinQ15((uint16_t)(m->field_phase+16384U));
    r->foc.transform_phase=m->field_phase;
  }
  m->travel_error=(int16_t)error;
  m->target_speed=speed;
  return true;
}
/* Stagger amplitude and phase so the SSI slot also meets preload timing. */
static MOTION_OUTLINE void update_music_amplitude(MotionRuntime *r)
{
  MotionMusic *m=&r->music;
  const uint32_t left=m->end_tick-m->tick;
  const uint32_t edge=m->tick<left?m->tick:left;
  const int32_t error=m->travel_error,speed=m->target_speed;
  /* Preserve the accepted starting torque through breakaway. As back EMF
   * rises, reserve more of the voltage vector for current regulation. */
  uint32_t field=RECITAL_CRUISE_MA;
  if(edge<RECITAL_FADE_TICKS)field=RECITAL_FIELD_MA*edge/RECITAL_FADE_TICKS;
  else if(edge<RECITAL_FADE_TICKS+RECITAL_RAMP_TICKS)
    field=RECITAL_FIELD_MA-(RECITAL_FIELD_MA-RECITAL_CRUISE_MA)*
      (edge-RECITAL_FADE_TICKS)/RECITAL_RAMP_TICKS;
  if(edge>=RECITAL_FADE_TICKS && error<0 && speed>r->feedback.speed) {
    field+=(uint32_t)(-error)/RECITAL_ERROR_PER_MA;
    if(field>RECITAL_BOOST_MA)field=RECITAL_BOOST_MA;
  }
  /* Release torque early while crossing a detent. Restore d-axis voltage
   * headroom when the measured quadrature error starts to grow. */
  if(edge>=RECITAL_FADE_TICKS && r->held_valid) {
    int32_t q=r->held_output.iq_ma;
    if(q<0)q=-q;
    int32_t excess=r->feedback.speed-speed;
    int32_t reduce=(q>12?(q-12)*2:0)+(excess>0?excess/300:0);
    field=reduce>(int32_t)field-65?65U:field-(uint32_t)reduce;
  }
  m->field_ma=(int16_t)field;
}
#endif
_Static_assert(sizeof(MotionAdcTrip)==64U,"MotionAdcTrip must remain 64 bytes");
#ifdef FOCD_CPU_PROFILE
MOTION_SWDEXPORT volatile uint32_t motion_cpu_sections[4];
#endif

#ifdef FOCD_MOTION_SERVO
/* Share one fast fault path instead of inlining a copy at every check. */
MOTION_FASTCODE
#endif
static RuntimeFault stop(MotionRuntime *r,RuntimeFault reason)
{
  r->fault=reason;r->foc_active=false;r->held_valid=false;
  MotorMotion_Stop(&r->motor);
#ifndef FOCD_MOTION_SERVO
#ifdef FOCD_MOTION_RECITAL
  MotionMusic_Stop(&r->music);
#else
  if(r->cfg.control_divider!=2U)MotionMusic_Stop(&r->music);
#endif
  r->music_started=false;
#endif
  Encoderless_Stop(&r->electrical);r->electrical_started=false;
  r->prime_pending=false;
  r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;
  return reason;
}
static MOTION_OUTLINE void capture_adc_trip(const RuntimeInput *in,const MiniAdcSample *adc,
                             MotionAdcTripReason reason,
                             const MotionRuntime *r)
{
  if(motion_adc_trip.magic==MOTION_ADC_TRIP_MAGIC)return;
  motion_adc_trip.magic=0U;
  motion_adc_trip.reason=(uint32_t)reason;motion_adc_trip.seq=in->seq;
  motion_adc_trip.time_us=in->time_us;
  for(unsigned k=0;k<4U;k++)motion_adc_trip.raw[k]=in->adc[k];
  for(unsigned k=0;k<3U;k++)motion_adc_trip.current_ma[k]=adc->ma[k];
  motion_adc_trip.residual_ma=adc->ma[0]+adc->ma[1]+adc->ma[2];
  motion_adc_trip.bus_mv=adc->bus_mv;
  motion_adc_trip.phase_limit=r->cfg.foc.max_current_ma;
  motion_adc_trip.residual_limit=r->cfg.foc.max_residual_ma;
  motion_adc_trip.motor_mode=(uint32_t)r->motor.mode;
  __asm volatile("" ::: "memory");
  motion_adc_trip.magic=MOTION_ADC_TRIP_MAGIC;
}
#ifdef FOCD_MOTION_SERVO
/* For gain 1200, each magnitude up to 255 codes rounds to <= 187 mA.
 * A valid zero is 1024..3072. Any near-zero sample is therefore off
 * both rails. Reuse the full converter for every other input or scale. */
static inline MiniAdcResult servo_convert(const MotionRuntime *r,const MiniAdcPrepared *p,
                                         const uint16_t raw[4],MiniAdcSample *out)
{
  int32_t u=(int32_t)raw[0]-p->zero[0],v=(int32_t)raw[1]-p->zero[1],w=(int32_t)raw[2]-p->zero[2];
  uint32_t a=u<0?-u:u,b=v<0?-v:v,c=w<0?-w:w;
  if(!r->adc_lut_ready || p->valid!=1U || (a|b|c)>255U || (uint32_t)(raw[3]-1)>4093U)
    return MiniAdc_ConvertPrepared(p,raw,out);
  out->ma[0]=u<0?-r->adc_magnitude[a]:r->adc_magnitude[a];
  out->ma[1]=v<0?-r->adc_magnitude[b]:r->adc_magnitude[b];
  out->ma[2]=w<0?-r->adc_magnitude[c]:r->adc_magnitude[c];
  out->bus_mv=((uint32_t)raw[3]*p->bus_mult+2047U)/4095U;
  return MINI_ADC_OK;
}
#endif
RuntimeFault MotionRuntime_Init(MotionRuntime *r,const RuntimeConfig *cfg)
{
  if(!r)return RUN_CONFIG;
  motion_voltage_residual_events=0U;
  motion_weak_magnet_frames=0U;
  motion_adc_trip.magic=0U;
  for(unsigned k=0;k<3U;k++)motion_adc_trip.current_ma[k]=0;
  motion_adc_trip.reason=motion_adc_trip.seq=motion_adc_trip.time_us=0U;
  for(unsigned k=0;k<4U;k++)motion_adc_trip.raw[k]=0U;
  motion_adc_trip.residual_ma=0;motion_adc_trip.bus_mv=0U;
  motion_adc_trip.phase_limit=motion_adc_trip.residual_limit=motion_adc_trip.motor_mode=0U;
  RuntimeConfig c=cfg ? *cfg : (RuntimeConfig){0};
  *r=(MotionRuntime){.cfg=c};
  /* Place the 1 kHz mailbox/outer work on SSI frames, away from FOC. */
  if(c.control_divider==2U)r->frames=19U;
#ifndef FOCD_MOTION_SERVO
  MotionMusic_Init(&r->music);
#endif
  Encoderless_Init(&r->electrical);
  r->electrical.soft_start=c.encoderless && c.foc.min_bus_mv>=MOTION_SUPPLY_3S_MIN_MV;
#if (defined(__arm__) || defined(__thumb__)) && defined(FOCD_MOTION_CONTROL_DIVIDER)
  if((c.control_divider?c.control_divider:1U)!=FOCD_MOTION_CONTROL_DIVIDER)
    return stop(r,RUN_CONFIG);
#endif
#if (defined(__arm__) || defined(__thumb__)) && defined(FOCD_MOTION_ALLOW_WEAK_MAGNET)
  if(c.allow_weak_magnet!=(FOCD_MOTION_ALLOW_WEAK_MAGNET!=0))return stop(r,RUN_CONFIG);
#endif
#ifdef FOCD_SERVO_PAIRED_ADC
  if(!c.encoderless || !c.sensor_tracking || !c.operating_zero_valid || c.allow_weak_magnet)
    return stop(r,RUN_CONFIG);
#endif
  if(!c.calibration_valid || c.control_divider>2U ||
#ifdef FOCD_MOTION_SERVO
     c.control_divider!=2U ||
#endif
      (c.allow_weak_magnet && (c.control_divider!=2U || c.foc.max_current_ma>200U || c.foc.max_voltage_mv>400U)) ||
      (c.control_divider==2U && c.encoderless && !c.sensor_tracking) ||
      (c.sensor_tracking&&!c.encoderless) || c.motion.max_current>c.foc.max_current_ma ||
      MiniAdc_Prepare(&c.adc,&r->adc_prepared)!=MINI_ADC_OK ||
      MotorMotion_Init(&r->motor,&c.motion)!=MOT_OK || MiniFoc_Init(&r->foc,&c.foc)!=MINI_FOC_OK)
    return stop(r,RUN_CONFIG);
  if(c.operating_zero_valid)
  {
    MiniAdcConfig operating=c.adc;
    for(unsigned k=0;k<3U;k++)operating.zero[k]=c.operating_zero[k];
    if(MiniAdc_Prepare(&operating,&r->operating_adc_prepared)!=MINI_ADC_OK)
      return stop(r,RUN_CONFIG);
  }
  /* The low-inertia bench motor needs Ki below the profile's minimum Q12
   * step. Refine its gain without changing the installation wire ABI. */
  r->motor.speed_integral_shift=c.allow_weak_magnet?MOTION_WEAK_SPEED_INTEGRAL_SHIFT:0U;
#ifdef FOCD_MOTION_SERVO
  if(c.adc.gain_mv_per_a==1200U && c.adc.polarity==1){
    const MiniAdcPrepared *p=&r->adc_prepared;
    for(uint32_t i=0;i<256U;i++)
      r->adc_magnitude[i]=(uint8_t)((i*p->current_mult+p->current_den/2U)/p->current_den);
    r->adc_lut_ready=true;
  }
#endif
  return RUN_OK;
}
static int delta(uint16_t a,uint16_t b)
{
  int d=(int)a-b;
  return d>8192 ? d-16384 : d< -8192 ? d+16384 : d;
}
static inline __attribute__((always_inline)) void neutral_foc_output(MiniFocOutput *o)
{
  /* Fixed payload writes avoid an out-of-line generic clear specifically
   * on isolated bad-sample neutral frames, which still meet the preload. */
  o->phase=0;o->id_ma=o->iq_ma=o->vd_mv=o->vq_mv=0;o->saturated=false;
  o->ccr[0]=o->ccr[1]=o->ccr[2]=MINI_FOC_ARR/2U;
}
static bool begin_electrical(MotionRuntime *r)
{
  bool ready;
  if(r->motor.mode==MOT_CURRENT_PROBE)
    ready=Encoderless_StartProbe(&r->electrical,(uint16_t)r->motor.target);
#ifdef FOCD_MOTION_RECITAL
  else return false;
#else
  else if(r->motor.mode==MOT_ALIGN)
    ready=Encoderless_StartAlign(&r->electrical,(uint16_t)r->motor.target,
             (uint16_t)((uint32_t)r->motor.target>>16),r->motor.duration);
  else
  {
    int64_t raw=r->motor.target;uint32_t packed=(uint32_t)(raw<0?-raw:raw);
    int32_t freq=(int32_t)(packed&65535U)*(raw<0?-1:1);
    if(r->motor.mode==MOT_VOLTAGE_OPENLOOP)
      ready=(packed>>16)<=r->cfg.foc.max_voltage_mv &&
        Encoderless_StartVoltageRotate(&r->electrical,freq,(uint16_t)(packed>>16),r->motor.duration);
    else ready=Encoderless_StartRotate(&r->electrical,freq,(uint16_t)(packed>>16),r->motor.duration);
  }
#endif
  if(!ready)return false;
#ifdef FOCD_SERVO_FIELD
  if(!start_field(r))return false;
#endif
  r->electrical_started=true;r->foc_active=false;
  return true;
}
#ifndef FOCD_MOTION_SERVO
void MotionRuntime_PrepareMusic(MotionRuntime *r)
{
#ifndef FOCD_MOTION_RECITAL
  if(r && r->cfg.control_divider==2U)return;
#endif
  __asm volatile("" ::: "memory"); /* Reload IRQ-owned lifecycle fields. */
  if(r && r->music_prepare_in_main && !r->fault) {
    if(r->music_upload && !MotionMusic_Poll(&r->music,r->music_upload,!r->motor.running))
      r->music_prepare_fault=1U;
#ifdef FOCD_MOTION_RECITAL
    if(r->music.state==MOTION_MUSIC_PLAYING)MotionMusic_Render(&r->music);
#endif
  }
}
#endif
#ifdef FOCD_RUNTIME_FLASH
MOTION_OUTLINE
#else
MOTION_FASTCODE
#endif
RuntimeFault MotionRuntime_Step(MotionRuntime *r,const RuntimeInput *in,
                                volatile MotionUpload *u,RuntimeOutput *out)
{
#ifdef FOCD_CPU_PROFILE
  for(unsigned i=0;i<4;i++)motion_cpu_sections[i]=0;
#endif
  if(!out)return r ? stop(r,RUN_CONFIG) : RUN_CONFIG;
#if (defined(__arm__) || defined(__thumb__)) && defined(FOCD_MOTION_CONTROL_DIVIDER)
  const bool split=FOCD_MOTION_CONTROL_DIVIDER==2;
#else
  const bool split=r && r->cfg.control_divider==2U;
#endif
  if(split)
  {
    /* A valid frame fully assigns FOC data. Invalid output is gated solely
     * by valid; avoid clearing that unused payload in every 50 us frame. */
    out->valid=out->prime=false;out->position=out->speed=out->iq_ref_ma=0;
  }
  else MiniMemory_Clear(out,sizeof(*out));
  if(!r)return RUN_CONFIG;
  if(r->fault)return r->fault;
#ifndef FOCD_MOTION_SERVO
  if(r->music_prepare_fault)return stop(r,RUN_MUSIC);
#endif
#ifdef FOCD_SERVO_PAIRED_ADC
  /* MotionRuntime_Init has admitted only the MOL3 tracking profile. */
  const bool electrical_only=true,track_sensor=true;
#else
#define electrical_only (r->cfg.encoderless)
#define track_sensor (r->cfg.sensor_tracking)
#endif
  const bool was_running=r->motor.running;
  if(!in || !u || !in->fresh || !in->driver_ok || !in->calibration_valid ||
      (r->seen && (in->seq-r->previous_seq!=1U || in->time_us-r->previous_us!=50U)))
    return stop(r,RUN_FRAME);
  Mt6701Sample sensor={0};
#if (defined(__arm__) || defined(__thumb__)) && defined(FOCD_MOTION_ALLOW_WEAK_MAGNET)
  const bool allow_weak=FOCD_MOTION_ALLOW_WEAK_MAGNET!=0;
#else
  const bool allow_weak=r->cfg.allow_weak_magnet;
#endif
  if(split && (in->ssi_updated!=((in->seq&1U)!=0U) || (!r->seen && !in->ssi_updated)))
    return stop(r,RUN_FRAME);
  if(!electrical_only || track_sensor)
  {
    if(split && !in->ssi_updated)
    {
      /* Private CRC-checked sample is exactly one ADC frame old. */
      sensor.angle=r->previous_raw_angle;sensor.mg=r->last_sensor_mg;
    }
    else
    {
    r->sensor_fault=Mt6701_DecodeContinuous(in->ssi,&sensor,r->seen,r->previous_raw_angle,
                                           r->cfg.foc.max_delta_count,in->ssi_idle_high);
    r->last_sensor_mg=sensor.mg;
    const bool weak=allow_weak && r->sensor_fault==MINI_SPI_MAGNET && (sensor.mg&0x0bU)==2U;
    if(weak)
    {
      /* MAGNET is returned only after CRC passes. Retain status/Mg for
       * telemetry; this explicit low-current bench mode accepts only weak. */
      sensor.angle=(uint16_t)(((uint16_t)in->ssi[0]<<6)|(in->ssi[1]>>2));
      if(r->seen)
      {
        int d=delta(sensor.angle,r->previous_raw_angle);
        unsigned limit=r->cfg.foc.max_delta_count<MOTION_WEAK_MAX_DELTA_COUNT?
          r->cfg.foc.max_delta_count:MOTION_WEAK_MAX_DELTA_COUNT;
        if(d>(int)limit || d<-(int)limit)return stop(r,RUN_ENCODER);
      }
      ++motion_weak_magnet_frames;
    }
    else if(r->sensor_fault!=MINI_SPI_OK)return stop(r,RUN_ENCODER);
    }
  }
  else r->sensor_fault=MINI_SPI_UNSAFE; /* Not used as mechanical feedback. */
  /* Select the one angle convention used by this configuration. Mechanical
   * feedback follows configured direction; encoderless tracking stays raw. */
  const bool use_tracked=electrical_only&&track_sensor;
  const uint16_t angle=(uint16_t)((int32_t)sensor.angle*
      (use_tracked?1:r->cfg.foc.direction))&0x3fffU;
  MiniAdcSample adc;
  const MiniAdcPrepared *selected_adc=(r->cfg.operating_zero_valid&&in->pwm_active)?
    &r->operating_adc_prepared:&r->adc_prepared;
#ifdef FOCD_MOTION_SERVO
  r->adc_fault=servo_convert(r,selected_adc,in->adc,&adc);
#else
  r->adc_fault=MiniAdc_ConvertPrepared(selected_adc,in->adc,&adc);
#endif
  if(r->adc_fault!=MINI_ADC_OK)
  {
    capture_adc_trip(in,&adc,MOTION_ADC_TRIP_CONVERT,r);
    return stop(r,RUN_ADC);
  }
  if(electrical_only)
  {
    if(track_sensor)
    {
      if(!r->seen)r->feedback.position=r->speed_angle=angle;
      else if(!split || in->ssi_updated)
      {
        int d=delta(angle,r->previous_angle);
        if(d>r->cfg.foc.max_delta_count || d< -(int)r->cfg.foc.max_delta_count)return stop(r,RUN_ENCODER);
        int32_t pos;
        /* An overflowing sum also lies outside every int32 config range.
         * Keep the old int64 acceptance exactly, using the CPU overflow flag. */
        if(__builtin_add_overflow(r->feedback.position,d,&pos) ||
           pos<r->cfg.motion.min_position || pos>r->cfg.motion.max_position)return stop(r,RUN_FRAME);
        r->feedback.position=pos;
      }
    }
    else r->feedback.position=r->feedback.speed=0;
    if(r->electrical.qualified && !r->electrical.identity_map)
    {MiniAdcSample mapped;Encoderless_Map(&r->electrical,&adc,&mapped);adc=mapped;}
  }
  else if(!r->seen)
  {
    r->feedback.position=angle;r->speed_angle=angle;
  }
  else if(!split || in->ssi_updated)
  {
    int d=delta(angle,r->previous_angle);
    if(d>r->cfg.foc.max_delta_count || d< -(int)r->cfg.foc.max_delta_count)
      return stop(r,RUN_ENCODER);
    int32_t pos;
    if(__builtin_add_overflow(r->feedback.position,d,&pos) ||
       pos<r->cfg.motion.min_position || pos>r->cfg.motion.max_position)return stop(r,RUN_FRAME);
    r->feedback.position=pos;
  }
  r->previous_angle=angle;
  r->previous_us=in->time_us;r->previous_seq=in->seq;r->seen=true;
  r->previous_raw_angle=sensor.angle;
  r->feedback.calibrated=r->feedback.driver_ok=true;
  r->feedback.encoder_ok=!electrical_only;
  r->motor.electrical_qualified=r->electrical.qualified;
  r->feedback.current_ok=true;
  /* Each phase is range-checked before summing; Init caps it at 8000 mA. */
  int32_t residual=0;
  for(unsigned k=0;k<3;k++)
  {
    int x=adc.ma[k];
#ifdef FOCD_SERVO_PAIRED_ADC
    /* Unsigned addition wraps: [-limit,+limit] maps to [0,2*limit].
     * The same inclusive check applies to the signed residual below. */
    if((uint32_t)x+r->cfg.foc.max_current_ma>2U*r->cfg.foc.max_current_ma)
#else
    if(x>r->cfg.foc.max_current_ma || x< -(int)r->cfg.foc.max_current_ma)
#endif
    {capture_adc_trip(in,&adc,MOTION_ADC_TRIP_PHASE,r);return stop(r,RUN_ADC);}
    residual+=x;
  }
  if(adc.bus_mv<r->cfg.foc.min_bus_mv || adc.bus_mv>r->cfg.foc.max_bus_mv)
  {capture_adc_trip(in,&adc,MOTION_ADC_TRIP_BUS,r);return stop(r,RUN_ADC);}
  bool residual_neutral=false;
#ifdef FOCD_SERVO_PAIRED_ADC
  if((uint32_t)residual+r->cfg.foc.max_residual_ma>2U*r->cfg.foc.max_residual_ma)
#else
  if(residual>r->cfg.foc.max_residual_ma || residual< -(int)r->cfg.foc.max_residual_ma)
#endif
  {
    /* Explicit voltage control never uses this rejected current sample.
     * First isolated mismatch commands neutral; a consecutive mismatch trips.
     * Phase overcurrent, rails and bus remain immediate above. */
    const bool voltage_path=electrical_only && r->motor.mode==MOT_VOLTAGE_OPENLOOP &&
       r->electrical_started && r->electrical.qualified && r->electrical.voltage_rotate;
    const bool sensored_path=split &&
#ifdef FOCD_MOTION_SERVO
       ((!electrical_only && MotorMotion_IsMechanical(r->motor.mode)) ||
#else
       ((!electrical_only && r->motor.mode>=MOT_CURRENT && r->motor.mode<=MOT_RELATIVE) ||
#endif
        (electrical_only && track_sensor && r->electrical_started &&
         r->electrical.qualified && (r->motor.mode==MOT_ALIGN || r->motor.mode==MOT_OPENLOOP)));
    if((voltage_path || sensored_path
#ifdef FOCD_MOTION_RECITAL
        || (r->music_started && MotorMotion_IsMusic(r->motor.mode))
#endif
       ) && r->motor.running &&
       r->foc_active && !r->prime_pending && in->pwm_active && !r->voltage_residual_streak)
    {
      r->voltage_residual_streak=1U;residual_neutral=true;
      ++motion_voltage_residual_events;
#ifdef FOCD_SERVO_MONITOR
      MotionRuntime_RecordResidual(in,r->previous_raw_angle,r->held_output.phase);
#endif
    }
    else {capture_adc_trip(in,&adc,MOTION_ADC_TRIP_RESIDUAL,r);return stop(r,RUN_ADC);}
  }
  else r->voltage_residual_streak=0U;
  /* Stop is consumed at the fast-loop cadence, even between mailbox polls. */
  if(u->commit==MOTION_STOP)
  {
    MotorMotion_Stop(&r->motor);u->commit=0;
#ifndef FOCD_MOTION_SERVO
#ifndef FOCD_MOTION_RECITAL
    if(!split)
#endif
      if(r->music.state!=MOTION_MUSIC_DONE || r->music.tail_ticks)MotionMusic_Stop(&r->music);
    r->music_started=false;
#endif
    if(electrical_only)Encoderless_Stop(&r->electrical);
    r->electrical_started=false;
#ifndef FOCD_MOTION_SERVO
    if(r->music_upload)r->music_upload->commit=0;
#endif
    r->foc_active=false;r->held_valid=false;r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;
  }
  if(++r->frames==20)
  {
    r->frames=0;++r->elapsed_ms;r->slow_started=true;
    if(MotionMailbox_Poll(&r->mailbox,&r->motor,r->elapsed_ms,u,&r->feedback)!=MOT_OK)
      return stop(r,RUN_MOTION);
    /* Expiry stays on the original millisecond boundary, before any new
     * current output. Other slow-loop work is staggered across frames. */
    if(r->motor.running && r->motor.last_at!=r->elapsed_ms &&
       (r->elapsed_ms-r->motor.lease_at>=r->motor.cfg.lease_ms ||
        r->elapsed_ms-r->motor.started_at>=r->motor.duration))
    {
      if(MotorMotion_Update(&r->motor,r->elapsed_ms,&r->feedback)!=MOT_OK)
        return stop(r,RUN_MOTION);
    }
  }
#if defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
  /* 300 us ahead of the outer PI. Use the spatial map on a quiet
   * SSI slot, not the 10 kHz current calculation. No offset at rest. */
#ifndef FOCD_SERVO_PAIRED_ADC
  if(r->frames==16U)prepare_ripple(r);
#else
  (void)prepare_ripple;
#endif
#endif
  /* Keep speed estimation on an SSI sample, separate from the recital
   * trajectory planning slots (4/14) and torque updates (10/16). */
#ifdef FOCD_MOTION_RECITAL
  const unsigned speed_slot=12U;
#elif defined(FOCD_MOTION_SERVO)
  /* SSI at slot 18 is only 200 us before the next outer update at 2. */
  const unsigned speed_slot=electrical_only?4U:18U;
#else
  const unsigned speed_slot=split?4U:1U;
#endif
  if(r->slow_started && r->frames==speed_slot)
  {
    int speed=(electrical_only&&!track_sensor)?0:delta(angle,r->speed_angle)*1000;
    r->speed_angle=angle;
    /* Preserve sub-count/s filter residue. Integer division directly on
     * speed would otherwise leave a permanent error at low shaft velocity. */
    /* With <=128 counts/50us, a 20-frame delta is <=2560 counts.
     * |target_q8|<=655360000, and the convex filter keeps the same bound;
     * its signed difference fits int32. Wider generic configs keep int64. */
#ifdef FOCD_MOTION_RECITAL
    if(!r->motor.running && r->cfg.foc.max_delta_count<=128U)
      idle_speed(r,speed);
    else
#endif
    {
#ifdef FOCD_MOTION_SERVO
      int divisor=allow_weak?MOTION_WEAK_SPEED_FILTER_DIVIDER:8;
      if(!electrical_only && !allow_weak)divisor=2;
#if FOCD_SERVO_RIPPLE_MA
      /* A 1 ms delta followed by the original 1/2 filter delayed
       * braking at the measured ~16 ms ringing period. Weight the newest
       * sample by 3/4 on the commissioned bench velocity path only. */
      if(r->motor.ripple_ready && r->cfg.foc.max_delta_count<=128U)
        r->speed_q8=speed*256-(speed*256-r->speed_q8)/4;
      else
#endif
      if(r->cfg.foc.max_delta_count<=128U)
        r->speed_q8+=(speed*256-r->speed_q8)/divisor;
#else
      if(r->cfg.foc.max_delta_count<=128U)
        r->speed_q8+=(speed*256-r->speed_q8)/(allow_weak?MOTION_WEAK_SPEED_FILTER_DIVIDER:8);
#endif
      else r->speed_q8+=(int32_t)(((int64_t)speed*256-r->speed_q8)/(allow_weak?MOTION_WEAK_SPEED_FILTER_DIVIDER:8));
      r->feedback.speed=r->speed_q8/256;
    }
  }
  if(r->slow_started && r->frames==2U && r->motor.running && r->motor.last_at!=r->elapsed_ms)
  {
    if(MotorMotion_Update(&r->motor,r->elapsed_ms,&r->feedback)!=MOT_OK)
      return stop(r,RUN_MOTION);
  }
#ifndef FOCD_MOTION_SERVO
  if(!r->music_prepare_in_main && r->slow_started && r->frames==3U && r->music_upload && r->music_upload->commit &&
      !MotionMusic_Poll(&r->music,r->music_upload,!r->motor.running))return stop(r,RUN_MUSIC);
#endif
  out->position=r->feedback.position;out->speed=r->feedback.speed;out->iq_ref_ma=r->motor.iq;
#ifdef FOCD_MOTION_SERVO
  if(r->frames==8U && sample_servo_state(r)){
    r->motor.fault=MOT_STALLED;
    return stop(r,RUN_MOTION);
  }
#endif
#ifdef FOCD_MOTION_RECITAL
  if(r->motor.running && ((!split || !electrical_only || !track_sensor || !r->cfg.operating_zero_valid) ||
     (r->motor.mode!=MOT_STATOR_MUSIC && r->motor.mode!=MOT_ROTATING_MUSIC &&
      r->motor.mode!=MOT_CURRENT_PROBE)))
#else
  if(split && r->motor.running && (r->motor.mode==MOT_MUSIC || r->motor.mode==MOT_STATOR_MUSIC))
#endif
    return stop(r,RUN_MOTION);
  /* Packet validation/outer-loop work and first FOC initialization occupy
   * separate 50 us slots. An idle-to-run command remains Hi-Z this slot. */
  if(!was_running && r->motor.running)
  {
#ifdef FOCD_MOTION_RECITAL
    /* Reset the mode-local ceiling at every admission. Only the verified
     * 3S rotating case can override it, after the checks below. */
    r->foc.cfg.max_voltage_mv=r->cfg.foc.max_voltage_mv;
#endif
#ifdef FOCD_MOTION_SERVO
    r->prime_pending=(!electrical_only && MotorMotion_IsMechanical(r->motor.mode)) ||
#else
    r->prime_pending=(!electrical_only && r->motor.mode>=MOT_CURRENT && r->motor.mode<=MOT_RELATIVE) ||
#endif
      (electrical_only && (r->motor.mode==MOT_CURRENT_PROBE ||
       (r->electrical.qualified && (r->motor.mode==MOT_OPENLOOP || r->motor.mode==MOT_ALIGN ||
                                  r->motor.mode==MOT_VOLTAGE_OPENLOOP))));
    return RUN_OK;
  }
#ifndef FOCD_MOTION_SERVO
  bool music=MotorMotion_IsMusic(r->motor.mode);
  if(r->motor.running && music && !r->music_started)
    {
      uint32_t minimum_ms=(r->music.end_tick+MOTION_MUSIC_TAIL_TICKS+3U+19U)/20U;
#ifdef FOCD_MOTION_RECITAL
      if(!prepare_recital(r,sensor.angle))return stop(r,RUN_MUSIC);
#endif
      if((electrical_only && !r->electrical.qualified) || r->motor.duration<minimum_ms || r->feedback.speed>MOTION_MUSIC_START_SPEED ||
         r->feedback.speed< -MOTION_MUSIC_START_SPEED ||
         !MotionMusic_Start(&r->music,r->mailbox.session,(uint16_t)r->motor.target))
        return stop(r,RUN_MUSIC);
      r->music_anchor=sensor.angle;r->music_saturated=0;r->music_started=true;
      /* Separate score initialization, neutral arm, and first four-note FOC. */
      r->prime_pending=true;
      return RUN_OK;
    }
#ifdef FOCD_MOTION_RECITAL
  if(r->motor.mode==MOT_ROTATING_MUSIC && r->music_started)
  {
    if(r->frames==4U || r->frames==14U)plan_music_field(&r->music);
    if((r->frames==8U || r->frames==18U) && !update_music_field(r,residual_neutral))return stop(r,RUN_MUSIC);
    if(!residual_neutral && (r->frames==10U || r->frames==16U))update_music_amplitude(r);
  }
  else
#endif
  if(music && r->music_started && (!electrical_only || track_sensor))
  {
    int movement=delta(sensor.angle,r->music_anchor);
#ifdef FOCD_MOTION_RECITAL
    int magnitude=movement<0?-movement:movement;
    if(magnitude>recital_peaks[3])recital_peaks[3]=magnitude;
#endif
    if(movement>MOTION_MUSIC_MOTION_LIMIT || movement< -MOTION_MUSIC_MOTION_LIMIT)
      return stop(r,RUN_MUSIC);
  }
#endif
  if(r->prime_pending)
  {
#ifdef FOCD_MOTION_RECITAL
    if(music) {
      if(r->music.state!=MOTION_MUSIC_PLAYING)return stop(r,RUN_MUSIC);
      if(r->music.rendered<2U*sizeof r->music.samples && r->music.rendered<r->music.end_tick)return RUN_OK;
    }
#endif
    if(split && in->ssi_updated)return RUN_OK;
    if(electrical_only && !r->electrical_started &&
       (r->motor.mode==MOT_CURRENT_PROBE || r->motor.mode==MOT_OPENLOOP || r->motor.mode==MOT_ALIGN ||
        r->motor.mode==MOT_VOLTAGE_OPENLOOP))
    {
      if(!begin_electrical(r))return stop(r,RUN_ENCODERLESS);
      /* Keep Hi-Z for this initialization slot. Neutral arm has its own
       * next 50 us slot, so init never consumes the PWM preload budget. */
      return RUN_OK;
    }
    r->prime_pending=false;
    /* Prime in a separate slot after packet admission, before FOC math.
     * Equal duties impose zero commanded line voltage. STOP wins above. */
    if(r->motor.running && (!electrical_only || r->motor.mode==MOT_CURRENT_PROBE || r->electrical.qualified))
    {
      if(!MiniFoc_ResetWindow(&r->foc))return stop(r,RUN_CONFIG);
      r->foc_active=true;
      neutral_foc_output(&out->foc);
      r->held_output=out->foc;r->held_valid=true;
      out->valid=out->prime=true;
      return RUN_OK;
    }
  }
  if(!r->motor.running)
  {
    if(r->electrical_started){Encoderless_Stop(&r->electrical);r->electrical_started=false;}
#ifndef FOCD_MOTION_SERVO
    if(r->music_started)
    {
      MotionMusic_Stop(&r->music);r->music_started=false;
    }
#endif
    r->foc_active=false;r->held_valid=false;r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;return RUN_OK;
  }
  int32_t id_ref=0;
  EncoderlessCommand electrical;
  bool electrical_mode=electrical_only;
  if(electrical_mode && (r->motor.mode==MOT_CURRENT_PROBE || r->motor.mode==MOT_OPENLOOP ||
                        r->motor.mode==MOT_ALIGN || r->motor.mode==MOT_VOLTAGE_OPENLOOP))
  {
    if(!r->electrical_started && !begin_electrical(r))return stop(r,RUN_ENCODERLESS);
#ifdef FOCD_MOTION_RECITAL
    bool ok=r->motor.mode==MOT_CURRENT_PROBE && Encoderless_ProbeStep(&r->electrical,adc.ma,&electrical);
#else
    bool ok=r->motor.mode==MOT_CURRENT_PROBE ? Encoderless_ProbeStep(&r->electrical,adc.ma,&electrical) :
            r->motor.mode==MOT_ALIGN ? Encoderless_AlignStep(&r->electrical,&electrical) :
            Encoderless_RotateStep(&r->electrical,&electrical);
#endif
    if(!ok)return stop(r,RUN_ENCODERLESS);
    if(electrical.done)
    {
      MotorMotion_Stop(&r->motor);r->electrical_started=false;r->foc_active=false;
      r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;return RUN_OK;
    }
    if(!electrical.active){r->foc_active=false;r->held_valid=false;return RUN_OK;}
    id_ref=electrical.id_ref_ma;
  }
  else if(electrical_mode) {
#ifdef FOCD_MOTION_RECITAL
    /* FOC follows the field. The audio direction stays fixed in the stator. */
    electrical.phase=r->motor.mode==MOT_ROTATING_MUSIC?r->music.field_phase:0U;
    electrical.voltage_mode=false;
#else
    MiniMemory_Clear(&electrical,sizeof(electrical));
#endif
  }
#ifndef FOCD_MOTION_SERVO
  if(music)
  {
    CPU_TIME_START(music_next_time);
#ifdef FOCD_MOTION_RECITAL
    if(in->ssi_updated)
      r->music.audio_ma=(int16_t)MotionMusic_Next(&r->music);
    id_ref=r->music.audio_ma;
#else
    id_ref=MotionMusic_Next(&r->music);
#endif
    CPU_TIME_END(2,music_next_time);
    if(r->music.state==MOTION_MUSIC_FAULT)return stop(r,RUN_MUSIC);
    if(r->music.state==MOTION_MUSIC_DONE && !r->music.tail_ticks)
    {
      for(unsigned i=0;i<3;i++)
        if(adc.ma[i]>MOTION_MUSIC_SETTLED_MA || adc.ma[i]< -MOTION_MUSIC_SETTLED_MA)
          return stop(r,RUN_MUSIC);
      MotorMotion_Stop(&r->motor);r->music_started=false;r->foc_active=false;
      r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;
      return RUN_OK;
    }
  }
#endif
  /* Sampling/STOP/time/outer-loop and calibration trajectories run at 20 kHz.
   * SSI frames hold the last admitted vector; controller/arm use even frames. */
  if(split && in->ssi_updated && !residual_neutral)
  {
#ifdef FOCD_SERVO_FIELD
    if(r->field.active && r->frames>=FIELD_FIRST_SLOT && r->frames<=14U &&
#ifdef FOCD_SERVO_PAIRED_ADC
       r->frames!=8U &&
#endif
       !plan_field(r)){
      r->motor.fault=MOT_TRACKING;
      return stop(r,RUN_MOTION);
    }
#endif
    if(!r->foc_active)return RUN_OK;
    if(!r->held_valid)return stop(r,RUN_CONFIG);
    out->foc=r->held_output;out->valid=true;return RUN_OK;
  }
  if(!r->foc_active)
  {
    if(!MiniFoc_ResetWindow(&r->foc))return stop(r,RUN_CONFIG);
    r->foc_active=true;
    if(electrical_mode && r->motor.mode==MOT_CURRENT_PROBE)
    {
      /* A later probe vector also re-arms at neutral. Its numerical voltage
       * would be discarded by the endpoint, so defer that math one slot. */
      neutral_foc_output(&out->foc);
      r->held_output=out->foc;r->held_valid=true;
      out->valid=out->prime=true;
      return RUN_OK;
    }
  }
  if(residual_neutral)
  {
    /* Clock, mailbox, STOP, lease, duration and phase progression ran above.
     * Reset the controller sequence window; the rejected sample is unused. */
#ifdef FOCD_MOTION_RECITAL
    /* A rejected frame does not increment control_seq. Retain the PI state
     * of the last valid sample during a single neutral rotation frame.
     * Consecutive residuals, STOP and faults still shut down and clear PI. */
    if(r->motor.mode!=MOT_ROTATING_MUSIC)
#endif
      if(!MiniFoc_ResetWindow(&r->foc))return stop(r,RUN_CONFIG);
    neutral_foc_output(&out->foc);
    r->held_output=out->foc;r->held_valid=true;
    out->valid=true;return RUN_OK;
  }
  MiniFocInput current={.adc=adc,.seq=split?++r->control_seq:in->seq,.angle_count=sensor.angle,.valid=true,
                        .adc_checked=true,.iq_ref_ma=r->motor.iq,.id_ref_ma=id_ref};
#if defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
  /* Iq after the slew and current clamps. The voltage circle and both
   * PI anti-windup checks see this contribution before PWM admission. */
  if(r->motor.ripple_ready)current.vq_ff_mv=(int16_t)Servo_QFeedforward(r->motor.iq);
#ifdef FOCD_SERVO_FIELD
  if(r->field.active && electrical_mode){
    current.id_ref_ma=r->field.d;current.iq_ref_ma=r->field.q;
    current.vd_ff_mv=r->field.vd;current.vq_ff_mv=r->field.vq;
  }
#endif
#endif
#ifdef FOCD_MOTION_RECITAL
  /* Small alternating references cross zero before the PI can overcome
   * the 3S bridge dead zone. Never add voltage to silence or to the probe. */
  if(r->motor.mode==MOT_ROTATING_MUSIC) {
    /* First frame is silent. Later phase changes prefetch the transform
     * on the SSI slot so the two axes use exactly the same field angle. */
    int32_t audio=r->foc.started?id_ref*RECITAL_AUDIO_MA/120:0;
    int32_t d=Recital_Project(audio,r->foc.cosine_q15);
    int32_t q=Recital_Project(audio,-r->foc.sine_q15);
    current.id_ref_ma=r->music.field_ma+d;
    current.iq_ref_ma=q;
    current.vd_ff_mv=2*d;
    current.vq_ff_mv=(int8_t)(2*q);
  }
  else if(music && id_ref)
    current.vd_ff_mv=id_ref*RECITAL_MV_PER_MA+(id_ref>0?RECITAL_DEAD_ZONE_MV:-RECITAL_DEAD_ZONE_MV);
#endif
  CPU_TIME_START(foc_time);
  if(electrical_mode)
  {
    if(electrical.voltage_mode)
      r->foc_fault=MiniFoc_VoltageElectrical(&r->foc,&current,electrical.phase,electrical.vd_mv,0,&out->foc);
    else r->foc_fault=MiniFoc_StepElectrical(&r->foc,&current,electrical.phase,&out->foc);
  }
  else r->foc_fault=MiniFoc_Step(&r->foc,&current,&out->foc);
  CPU_TIME_END(3,foc_time);
  if(r->foc_fault!=MINI_FOC_OK)return stop(r,RUN_FOC);
  if(split){r->held_output=out->foc;r->held_valid=true;}
#ifndef FOCD_MOTION_SERVO
  if(music)
  {
#ifdef FOCD_MOTION_RECITAL
    if(out->foc.id_ma<recital_peaks[0])recital_peaks[0]=out->foc.id_ma;
    if(out->foc.id_ma>recital_peaks[1])recital_peaks[1]=out->foc.id_ma;
    int32_t q=out->foc.iq_ma<0?-out->foc.iq_ma:out->foc.iq_ma;
    if(q>recital_peaks[2])recital_peaks[2]=q;
#endif
    /* Check current orthogonal to the commanded field. */
    int32_t cross_error=out->foc.iq_ma-current.iq_ref_ma;
#ifdef FOCD_MOTION_RECITAL
    if(r->motor.mode==MOT_ROTATING_MUSIC) {
      /* Track the absolute quadrature error over
       * 16 FOC periods (1.6 ms), including recovery after a neutral sample.
       * Each phase still trips on one overcurrent ADC frame at 20 kHz. */
      if(cross_error<0)cross_error=-cross_error;
      if(q>cross_error)cross_error=q; /* Keep the absolute q guard too. */
      if(cross_error>recital_tracking[0])recital_tracking[0]=cross_error;
      r->music.q_error_sum+=cross_error-r->music.q_error_sum/RECITAL_ERROR_FILTER;
      cross_error=r->music.q_error_sum/RECITAL_ERROR_FILTER;
      if(cross_error>recital_tracking[1])recital_tracking[1]=cross_error;
    }
#endif
    if(cross_error>MOTION_MUSIC_Q_LIMIT_MA || cross_error< -MOTION_MUSIC_Q_LIMIT_MA)
      return stop(r,RUN_MUSIC);
    r->music_saturated=out->foc.saturated?r->music_saturated+1U:0;
    if(r->music_saturated>=MOTION_MUSIC_SATURATED_TICKS)return stop(r,RUN_MUSIC);
  }
#endif
  out->valid=true;return RUN_OK;
}
#ifndef FOCD_SERVO_PAIRED_ADC
#undef track_sensor
#undef electrical_only
#endif
