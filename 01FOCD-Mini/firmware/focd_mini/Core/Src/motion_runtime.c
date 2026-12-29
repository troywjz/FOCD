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
_Static_assert(sizeof(MotionAdcTrip)==64U,"MotionAdcTrip must remain 64 bytes");
#ifdef FOCD_CPU_PROFILE
MOTION_SWDEXPORT volatile uint32_t motion_cpu_sections[4];
#endif

static RuntimeFault stop(MotionRuntime *r,RuntimeFault reason)
{
  r->fault=reason;r->foc_active=false;r->held_valid=false;
  MotorMotion_Stop(&r->motor);
  if(r->cfg.control_divider!=2U)MotionMusic_Stop(&r->music);
  r->music_started=false;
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
  MotionMusic_Init(&r->music);
  Encoderless_Init(&r->electrical);
  r->electrical.soft_start=c.encoderless && c.foc.min_bus_mv>=MOTION_SUPPLY_3S_MIN_MV;
#if (defined(__arm__) || defined(__thumb__)) && defined(FOCD_MOTION_CONTROL_DIVIDER)
  if((c.control_divider?c.control_divider:1U)!=FOCD_MOTION_CONTROL_DIVIDER)
    return stop(r,RUN_CONFIG);
#endif
#if (defined(__arm__) || defined(__thumb__)) && defined(FOCD_MOTION_ALLOW_WEAK_MAGNET)
  if(c.allow_weak_magnet!=(FOCD_MOTION_ALLOW_WEAK_MAGNET!=0))return stop(r,RUN_CONFIG);
#endif
  if(!c.calibration_valid || c.control_divider>2U ||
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
  if(!ready)return false;
  r->electrical_started=true;r->foc_active=false;
  return true;
}
void MotionRuntime_PrepareMusic(MotionRuntime *r)
{
  if(r && r->cfg.control_divider==2U)return;
  __asm volatile("" ::: "memory"); /* Reload IRQ-owned lifecycle fields. */
  if(r && r->music_prepare_in_main && !r->fault)
    if(r->music_upload && !MotionMusic_Poll(&r->music,r->music_upload,!r->motor.running))
      r->music_prepare_fault=1U;
}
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
  if(r->music_prepare_fault)return stop(r,RUN_MUSIC);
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
  if(!r->cfg.encoderless || r->cfg.sensor_tracking)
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
  const bool use_tracked=r->cfg.encoderless&&r->cfg.sensor_tracking;
  const uint16_t angle=(uint16_t)((int32_t)sensor.angle*
      (use_tracked?1:r->cfg.foc.direction))&0x3fffU;
  MiniAdcSample adc;
  const MiniAdcPrepared *selected_adc=(r->cfg.operating_zero_valid&&in->pwm_active)?
    &r->operating_adc_prepared:&r->adc_prepared;
  r->adc_fault=MiniAdc_ConvertPrepared(selected_adc,in->adc,&adc);
  if(r->adc_fault!=MINI_ADC_OK)
  {
    capture_adc_trip(in,&adc,MOTION_ADC_TRIP_CONVERT,r);
    return stop(r,RUN_ADC);
  }
  if(r->cfg.encoderless)
  {
    if(r->cfg.sensor_tracking)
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
  r->feedback.encoder_ok=!r->cfg.encoderless;
  r->motor.electrical_qualified=r->electrical.qualified;
  r->feedback.current_ok=true;
  /* Each phase is range-checked before summing; Init caps it at 8000 mA. */
  int32_t residual=0;
  for(unsigned k=0;k<3;k++)
  {
    int x=adc.ma[k];
    if(x>r->cfg.foc.max_current_ma || x< -(int)r->cfg.foc.max_current_ma)
    {capture_adc_trip(in,&adc,MOTION_ADC_TRIP_PHASE,r);return stop(r,RUN_ADC);}
    residual+=x;
  }
  if(adc.bus_mv<r->cfg.foc.min_bus_mv || adc.bus_mv>r->cfg.foc.max_bus_mv)
  {capture_adc_trip(in,&adc,MOTION_ADC_TRIP_BUS,r);return stop(r,RUN_ADC);}
  bool residual_neutral=false;
  if(residual>r->cfg.foc.max_residual_ma || residual< -(int)r->cfg.foc.max_residual_ma)
  {
    /* Explicit voltage control never uses this rejected current sample.
     * First isolated mismatch commands neutral; a consecutive mismatch trips.
     * Phase overcurrent, rails and bus remain immediate above. */
    const bool voltage_path=r->cfg.encoderless && r->motor.mode==MOT_VOLTAGE_OPENLOOP &&
       r->electrical_started && r->electrical.qualified && r->electrical.voltage_rotate;
    const bool sensored_path=split &&
       ((!r->cfg.encoderless && r->motor.mode>=MOT_CURRENT && r->motor.mode<=MOT_RELATIVE) ||
        (r->cfg.encoderless && r->cfg.sensor_tracking && r->electrical_started &&
         r->electrical.qualified && (r->motor.mode==MOT_ALIGN || r->motor.mode==MOT_OPENLOOP)));
    if((voltage_path || sensored_path) && r->motor.running &&
       r->foc_active && !r->prime_pending && in->pwm_active && !r->voltage_residual_streak)
    {
      r->voltage_residual_streak=1U;residual_neutral=true;
      ++motion_voltage_residual_events;
    }
    else {capture_adc_trip(in,&adc,MOTION_ADC_TRIP_RESIDUAL,r);return stop(r,RUN_ADC);}
  }
  else r->voltage_residual_streak=0U;
  /* Stop is consumed at the fast-loop cadence, even between mailbox polls. */
  if(u->commit==MOTION_STOP)
  {
    MotorMotion_Stop(&r->motor);u->commit=0;
    if(!split && (r->music.state!=MOTION_MUSIC_DONE || r->music.tail_ticks))MotionMusic_Stop(&r->music);
    r->music_started=false;
    if(r->cfg.encoderless)Encoderless_Stop(&r->electrical);
    r->electrical_started=false;
    if(r->music_upload)r->music_upload->commit=0;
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
  /* Split frame 4 is SSI sample 5. Frame 5 would reread that same angle
   * during FOC, consuming the PWM preload margin on saturated frames. */
  if(r->slow_started && r->frames==(split?4U:1U))
  {
    int speed=(r->cfg.encoderless&&!r->cfg.sensor_tracking)?0:delta(angle,r->speed_angle)*1000;
    r->speed_angle=angle;
    /* Preserve sub-count/s filter residue. Integer division directly on
     * speed would otherwise leave a permanent error at low shaft velocity. */
    /* With <=128 counts/50us, a 20-frame delta is <=2560 counts.
     * |target_q8|<=655360000, and the convex filter keeps the same bound;
     * its signed difference fits int32. Wider generic configs keep int64. */
    if(r->cfg.foc.max_delta_count<=128U)
      r->speed_q8+=(speed*256-r->speed_q8)/(allow_weak?MOTION_WEAK_SPEED_FILTER_DIVIDER:8);
    else r->speed_q8+=(int32_t)(((int64_t)speed*256-r->speed_q8)/(allow_weak?MOTION_WEAK_SPEED_FILTER_DIVIDER:8));
    r->feedback.speed=r->speed_q8/256;
  }
  if(r->slow_started && r->frames==2U && r->motor.running && r->motor.last_at!=r->elapsed_ms)
  {
    if(MotorMotion_Update(&r->motor,r->elapsed_ms,&r->feedback)!=MOT_OK)
      return stop(r,RUN_MOTION);
  }
  if(!r->music_prepare_in_main && r->slow_started && r->frames==3U && r->music_upload && r->music_upload->commit &&
      !MotionMusic_Poll(&r->music,r->music_upload,!r->motor.running))return stop(r,RUN_MUSIC);
  out->position=r->feedback.position;out->speed=r->feedback.speed;out->iq_ref_ma=r->motor.iq;
  if(split && r->motor.running && (r->motor.mode==MOT_MUSIC || r->motor.mode==MOT_STATOR_MUSIC))
    return stop(r,RUN_MOTION);
  /* Packet validation/outer-loop work and first FOC initialization occupy
   * separate 50 us slots. An idle-to-run command remains Hi-Z this slot. */
  if(!was_running && r->motor.running)
  {
    r->prime_pending=(!r->cfg.encoderless && r->motor.mode>=MOT_CURRENT && r->motor.mode<=MOT_RELATIVE) ||
      (r->cfg.encoderless && (r->motor.mode==MOT_CURRENT_PROBE ||
       (r->electrical.qualified && (r->motor.mode==MOT_OPENLOOP || r->motor.mode==MOT_ALIGN ||
                                  r->motor.mode==MOT_VOLTAGE_OPENLOOP))));
    return RUN_OK;
  }
  bool music=r->motor.mode==MOT_MUSIC || r->motor.mode==MOT_STATOR_MUSIC;
  if(r->motor.running && music && !r->music_started)
    {
      uint32_t minimum_ms=(r->music.end_tick+MOTION_MUSIC_TAIL_TICKS+3U+19U)/20U;
      if((r->cfg.encoderless && !r->electrical.qualified) || r->motor.duration<minimum_ms || r->feedback.speed>MOTION_MUSIC_START_SPEED ||
         r->feedback.speed< -MOTION_MUSIC_START_SPEED ||
         !MotionMusic_Start(&r->music,r->mailbox.session,(uint16_t)r->motor.target))
        return stop(r,RUN_MUSIC);
      r->music_anchor=sensor.angle;r->music_saturated=0;r->music_started=true;
      /* Separate score initialization, neutral arm, and first four-note FOC. */
      r->prime_pending=true;
      return RUN_OK;
    }
  if(music && r->music_started && !r->cfg.encoderless)
  {
    int movement=delta(sensor.angle,r->music_anchor);
    if(movement>MOTION_MUSIC_MOTION_LIMIT || movement< -MOTION_MUSIC_MOTION_LIMIT)
      return stop(r,RUN_MUSIC);
  }
  if(r->prime_pending)
  {
    if(split && in->ssi_updated)return RUN_OK;
    if(r->cfg.encoderless && !r->electrical_started &&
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
    if(r->motor.running && (!r->cfg.encoderless || r->motor.mode==MOT_CURRENT_PROBE || r->electrical.qualified))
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
    if(r->music_started)
    {
      MotionMusic_Stop(&r->music);r->music_started=false;
    }
    r->foc_active=false;r->held_valid=false;r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;return RUN_OK;
  }
  int32_t id_ref=0;
  EncoderlessCommand electrical;
  bool electrical_mode=r->cfg.encoderless;
  if(electrical_mode && (r->motor.mode==MOT_CURRENT_PROBE || r->motor.mode==MOT_OPENLOOP ||
                        r->motor.mode==MOT_ALIGN || r->motor.mode==MOT_VOLTAGE_OPENLOOP))
  {
    if(!r->electrical_started && !begin_electrical(r))return stop(r,RUN_ENCODERLESS);
    bool ok=r->motor.mode==MOT_CURRENT_PROBE ? Encoderless_ProbeStep(&r->electrical,adc.ma,&electrical) :
            r->motor.mode==MOT_ALIGN ? Encoderless_AlignStep(&r->electrical,&electrical) :
            Encoderless_RotateStep(&r->electrical,&electrical);
    if(!ok)return stop(r,RUN_ENCODERLESS);
    if(electrical.done)
    {
      MotorMotion_Stop(&r->motor);r->electrical_started=false;r->foc_active=false;
      r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;return RUN_OK;
    }
    if(!electrical.active){r->foc_active=false;r->held_valid=false;return RUN_OK;}
    id_ref=electrical.id_ref_ma;
  }
  else if(electrical_mode)MiniMemory_Clear(&electrical,sizeof(electrical));
  if(music)
  {
    CPU_TIME_START(music_next_time);
    id_ref=MotionMusic_Next(&r->music);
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
  /* Sampling/STOP/time/outer-loop and calibration trajectories run at 20 kHz.
   * SSI frames hold the last admitted vector; controller/arm use even frames. */
  if(split && in->ssi_updated && !residual_neutral)
  {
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
    if(!MiniFoc_ResetWindow(&r->foc))return stop(r,RUN_CONFIG);
    neutral_foc_output(&out->foc);
    r->held_output=out->foc;r->held_valid=true;
    out->valid=true;return RUN_OK;
  }
  MiniFocInput current={.adc=adc,.seq=split?++r->control_seq:in->seq,.angle_count=sensor.angle,.valid=true,
                        .adc_checked=true,.iq_ref_ma=r->motor.iq,.id_ref_ma=id_ref};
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
  if(music)
  {
    if(out->foc.iq_ma>MOTION_MUSIC_Q_LIMIT_MA || out->foc.iq_ma< -MOTION_MUSIC_Q_LIMIT_MA)
      return stop(r,RUN_MUSIC);
    r->music_saturated=out->foc.saturated?r->music_saturated+1U:0;
    if(r->music_saturated>=MOTION_MUSIC_SATURATED_TICKS)return stop(r,RUN_MUSIC);
  }
  out->valid=true;return RUN_OK;
}
