#include "motion_runtime.h"
#include <stddef.h>
#include "mini_memory.h"
#include "motion_export.h"
#include "motion_cpu_profile.h"
#ifdef FOCD_CPU_PROFILE
MOTION_SWDEXPORT volatile uint32_t motion_cpu_sections[4];
#endif

static RuntimeFault stop(MotionRuntime *r,RuntimeFault reason)
{
  r->fault=reason;r->foc_active=false;
  MotorMotion_Stop(&r->motor);
  MotionMusic_Stop(&r->music);r->music_started=false;
  Encoderless_Stop(&r->electrical);r->electrical_started=false;
  r->prime_pending=false;
  r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;
  return reason;
}
RuntimeFault MotionRuntime_Init(MotionRuntime *r,const RuntimeConfig *cfg)
{
  if(!r)return RUN_CONFIG;
  RuntimeConfig c=cfg ? *cfg : (RuntimeConfig){0};
  *r=(MotionRuntime){.cfg=c};
  MotionMusic_Init(&r->music);
  Encoderless_Init(&r->electrical);
  if(!c.calibration_valid || (c.sensor_tracking&&!c.encoderless) || c.motion.max_current>c.foc.max_current_ma ||
      MiniAdc_Prepare(&c.adc,&r->adc_prepared)!=MINI_ADC_OK ||
      MotorMotion_Init(&r->motor,&c.motion)!=MOT_OK || MiniFoc_Init(&r->foc,&c.foc)!=MINI_FOC_OK)
    return stop(r,RUN_CONFIG);
  return RUN_OK;
}
static int delta(uint16_t a,uint16_t b)
{
  int d=(int)a-b;
  return d>8192 ? d-16384 : d< -8192 ? d+16384 : d;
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
    ready=Encoderless_StartRotate(&r->electrical,freq,(uint16_t)(packed>>16),r->motor.duration);
  }
  if(!ready)return false;
  r->electrical_started=true;r->foc_active=false;
  return true;
}
void MotionRuntime_PrepareMusic(MotionRuntime *r)
{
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
  MiniMemory_Clear(out,sizeof(*out));
  if(!r)return RUN_CONFIG;
  if(r->fault)return r->fault;
  if(r->music_prepare_fault)return stop(r,RUN_MUSIC);
  const bool was_running=r->motor.running;
  if(!in || !u || !in->fresh || !in->driver_ok || !in->calibration_valid ||
      (r->seen && (in->seq-r->previous_seq!=1U || in->time_us-r->previous_us!=50U)))
    return stop(r,RUN_FRAME);
  Mt6701Sample sensor={0};
  if(!r->cfg.encoderless || r->cfg.sensor_tracking)
  {
    r->sensor_fault=Mt6701_DecodeContinuous(in->ssi,&sensor,r->seen,r->previous_raw_angle,
                                           r->cfg.foc.max_delta_count,in->ssi_idle_high);
    r->last_sensor_mg=sensor.mg;
    if(r->sensor_fault!=MINI_SPI_OK)return stop(r,RUN_ENCODER);
  }
  else r->sensor_fault=MINI_SPI_UNSAFE; /* Not used as mechanical feedback. */
  /* Mechanical feedback uses the same positive rotation as the q-axis
   * torque. Keep the raw angle for MiniFoc, which applies direction itself. */
  uint16_t tracked=(uint16_t)((int32_t)sensor.angle*(r->cfg.sensor_tracking?1:r->cfg.foc.direction))&0x3fffU;
  uint16_t mechanical=(uint16_t)((int32_t)sensor.angle*r->cfg.foc.direction)&0x3fffU;
  MiniAdcSample adc;
  r->adc_fault=MiniAdc_ConvertPrepared(&r->adc_prepared,in->adc,&adc);
  if(r->adc_fault!=MINI_ADC_OK)return stop(r,RUN_ADC);
  if(r->cfg.encoderless)
  {
    if(r->cfg.sensor_tracking)
    {
      if(!r->seen)r->feedback.position=r->speed_angle=tracked;
      else
      {
        int d=delta(tracked,r->previous_angle);
        if(d>r->cfg.foc.max_delta_count || d< -(int)r->cfg.foc.max_delta_count)return stop(r,RUN_ENCODER);
        int64_t pos=(int64_t)r->feedback.position+d;
        if(pos<r->cfg.motion.min_position || pos>r->cfg.motion.max_position)return stop(r,RUN_FRAME);
        r->feedback.position=(int32_t)pos;
      }
    }
    else r->feedback.position=r->feedback.speed=0;
    if(r->electrical.qualified)
    {MiniAdcSample mapped;Encoderless_Map(&r->electrical,&adc,&mapped);adc=mapped;}
  }
  else if(!r->seen)
  {
    r->feedback.position=mechanical;r->speed_angle=mechanical;
  }
  else
  {
    int d=delta(mechanical,r->previous_angle);
    if(d>r->cfg.foc.max_delta_count || d< -(int)r->cfg.foc.max_delta_count)
      return stop(r,RUN_ENCODER);
    int64_t pos=(int64_t)r->feedback.position+d;
    if(pos<r->cfg.motion.min_position || pos>r->cfg.motion.max_position)return stop(r,RUN_FRAME);
    r->feedback.position=(int32_t)pos;
  }
  r->previous_angle=(r->cfg.encoderless&&r->cfg.sensor_tracking)?tracked:mechanical;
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
    if(x>r->cfg.foc.max_current_ma || x< -(int)r->cfg.foc.max_current_ma)return stop(r,RUN_ADC);
    residual+=x;
  }
  if(residual>r->cfg.foc.max_residual_ma || residual< -(int)r->cfg.foc.max_residual_ma ||
      adc.bus_mv<r->cfg.foc.min_bus_mv || adc.bus_mv>r->cfg.foc.max_bus_mv)return stop(r,RUN_ADC);
  /* Stop is consumed at the fast-loop cadence, even between mailbox polls. */
  if(u->commit==MOTION_STOP)
  {
    MotorMotion_Stop(&r->motor);u->commit=0;
    if(r->music.state!=MOTION_MUSIC_DONE || r->music.tail_ticks)MotionMusic_Stop(&r->music);
    r->music_started=false;
    Encoderless_Stop(&r->electrical);r->electrical_started=false;
    if(r->music_upload)r->music_upload->commit=0;
    r->foc_active=false;r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;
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
  if(r->slow_started && r->frames==1U)
  {
    int speed=(r->cfg.encoderless&&!r->cfg.sensor_tracking)?0:delta((r->cfg.encoderless&&r->cfg.sensor_tracking)?tracked:mechanical,r->speed_angle)*1000;
    r->speed_angle=(r->cfg.encoderless&&r->cfg.sensor_tracking)?tracked:mechanical;
    /* Preserve sub-count/s filter residue. Integer division directly on
     * speed would otherwise leave a permanent error at low shaft velocity. */
    /* With <=128 counts/50us, a 20-frame delta is <=2560 counts.
     * |target_q8|<=655360000, and the convex filter keeps the same bound;
     * its signed difference fits int32. Wider generic configs keep int64. */
    if(r->cfg.foc.max_delta_count<=128U)
      r->speed_q8+=(speed*256-r->speed_q8)/8;
    else r->speed_q8+=(int32_t)(((int64_t)speed*256-r->speed_q8)/8);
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
  /* Packet validation/outer-loop work and first FOC initialization occupy
   * separate 50 us slots. An idle-to-run command remains Hi-Z this slot. */
  if(!was_running && r->motor.running)
  {
    r->prime_pending=(!r->cfg.encoderless && r->motor.mode>=MOT_CURRENT && r->motor.mode<=MOT_RELATIVE) ||
      (r->cfg.encoderless && (r->motor.mode==MOT_CURRENT_PROBE ||
       (r->electrical.qualified && (r->motor.mode==MOT_OPENLOOP || r->motor.mode==MOT_ALIGN))));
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
    if(r->cfg.encoderless && !r->electrical_started &&
       (r->motor.mode==MOT_CURRENT_PROBE || r->motor.mode==MOT_OPENLOOP || r->motor.mode==MOT_ALIGN) &&
       !begin_electrical(r))return stop(r,RUN_ENCODERLESS);
    r->prime_pending=false;
    /* Prime in a separate slot after packet admission, before FOC math.
     * Equal duties impose zero commanded line voltage. STOP wins above. */
    if(r->motor.running && (!r->cfg.encoderless || r->motor.mode==MOT_CURRENT_PROBE || r->electrical.qualified))
    {
      if(!MiniFoc_ResetWindow(&r->foc))return stop(r,RUN_CONFIG);
      r->foc_active=true;
      out->foc.ccr[0]=out->foc.ccr[1]=out->foc.ccr[2]=MINI_FOC_ARR/2U;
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
    r->foc_active=false;r->foc.integral_q12[0]=r->foc.integral_q12[1]=0;return RUN_OK;
  }
  int32_t id_ref=0;
  EncoderlessCommand electrical;
  bool electrical_mode=r->cfg.encoderless;
  if(electrical_mode && (r->motor.mode==MOT_CURRENT_PROBE || r->motor.mode==MOT_OPENLOOP || r->motor.mode==MOT_ALIGN))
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
    if(!electrical.active){r->foc_active=false;return RUN_OK;}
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
  if(!r->foc_active)
  {
    if(!MiniFoc_ResetWindow(&r->foc))return stop(r,RUN_CONFIG);
    r->foc_active=true;
  }
  MiniFocInput current={.adc=adc,.seq=in->seq,.angle_count=sensor.angle,.valid=true,
                        .iq_ref_ma=r->motor.iq,.id_ref_ma=id_ref};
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
  if(music)
  {
    if(out->foc.iq_ma>MOTION_MUSIC_Q_LIMIT_MA || out->foc.iq_ma< -MOTION_MUSIC_Q_LIMIT_MA)
      return stop(r,RUN_MUSIC);
    r->music_saturated=out->foc.saturated?r->music_saturated+1U:0;
    if(r->music_saturated>=MOTION_MUSIC_SATURATED_TICKS)return stop(r,RUN_MUSIC);
  }
  out->valid=true;return RUN_OK;
}
