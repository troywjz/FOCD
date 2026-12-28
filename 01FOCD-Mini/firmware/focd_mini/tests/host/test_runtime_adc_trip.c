#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "motion_runtime.h"
#ifdef _WIN32
#include <windows.h>
#endif

static RuntimeConfig config(void)
{
  RuntimeConfig c={0};c.calibration_valid=true;c.encoderless=true;c.sensor_tracking=true;
  c.adc=(MiniAdcConfig){3300,300,{2048,2048,2048},1};
  c.foc=(MiniFocConfig){.pole_pairs=1,.direction=1,.max_delta_count=128,
    .min_bus_mv=6900,.max_bus_mv=8400,.max_current_ma=150,.max_residual_ma=30,
    .max_voltage_mv=400,.guard_ticks=90,.kp_q12=2458,.ki_step_q12=512};
  c.motion=(MotionConfig){100,3000,10000,12000,10000,-100000,100000,100,3000,4096,512,4};
  return c;
}
static uint8_t crc6(uint32_t v)
{uint8_t c=0;for(int b=17;b>=0;b--){unsigned bit=(v>>(unsigned)b)&1U,top=(c>>5)&1U;c=(uint8_t)((c<<1)&63U);if(top^bit)c^=3U;}return c;}
static void input(RuntimeInput *in,uint32_t n)
{
  *in=(RuntimeInput){.seq=n,.time_us=n*50U,.fresh=true,.driver_ok=true,
    .calibration_valid=true,.ssi_idle_high=true};
  in->adc[0]=in->adc[1]=in->adc[2]=2048;in->adc[3]=725;
  uint32_t payload=100U<<4,frame=(payload<<6)|crc6(payload);
  in->ssi[0]=(uint8_t)(frame>>16);in->ssi[1]=(uint8_t)(frame>>8);in->ssi[2]=(uint8_t)frame;
}
static RuntimeFault trip(uint32_t n,MotionAdcTripReason expected,uint16_t a,uint16_t b,uint16_t c,uint16_t bus)
{
  RuntimeConfig cfg=config();MotionRuntime r;RuntimeInput in;RuntimeOutput out;volatile MotionUpload u={0};
  assert(MotionRuntime_Init(&r,&cfg)==RUN_OK);input(&in,n);
  in.adc[0]=a;in.adc[1]=b;in.adc[2]=c;in.adc[3]=bus;
  RuntimeFault rc=MotionRuntime_Step(&r,&in,&u,&out);
  assert(rc==RUN_ADC&&!out.valid&&((r.adc_fault!=MINI_ADC_OK)==
    (expected==MOTION_ADC_TRIP_CONVERT)));
  assert(motion_adc_trip.magic==0x4D415452U&&motion_adc_trip.reason==(uint32_t)expected);
  assert(motion_adc_trip.seq==n&&motion_adc_trip.time_us==n*50U);
  assert(motion_adc_trip.raw[0]==a&&motion_adc_trip.raw[1]==b&&motion_adc_trip.raw[2]==c&&motion_adc_trip.raw[3]==bus);
  assert(motion_adc_trip.phase_limit==150U&&motion_adc_trip.residual_limit==30U);
  assert(motion_adc_trip.motor_mode==(uint32_t)r.motor.mode);
  return rc;
}
static void test_operating_zero_selection(void)
{
  RuntimeConfig cfg=config();cfg.operating_zero_valid=true;
  cfg.adc.zero[0]=2076U;cfg.adc.zero[1]=2073U;cfg.adc.zero[2]=2077U;
  cfg.operating_zero[0]=2069U;cfg.operating_zero[1]=2068U;cfg.operating_zero[2]=2069U;
  MotionRuntime r;RuntimeInput in;RuntimeOutput out;volatile MotionUpload u={0};
  assert(MotionRuntime_Init(&r,&cfg)==RUN_OK);
  assert(r.adc_prepared.zero[0]==2076U&&r.operating_adc_prepared.zero[0]==2069U);
  input(&in,1);in.adc[0]=2076U;in.adc[1]=2073U;in.adc[2]=2077U;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK);
  assert(motion_adc_trip.magic==0U);
  input(&in,2);in.pwm_active=true;in.adc[0]=2069U;in.adc[1]=2068U;in.adc[2]=2069U;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK);
  assert(motion_adc_trip.magic==0U);
  input(&in,3);in.adc[0]=2076U;in.adc[1]=2073U;in.adc[2]=2077U;
  u.commit=MOTION_STOP;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK&&u.commit==0U);
  assert(motion_adc_trip.magic==0U);

  /* A stale physical flag selects the Hi-Z zeros and trips the existing residual gate. */
  assert(MotionRuntime_Init(&r,&cfg)==RUN_OK);input(&in,1);
  in.pwm_active=false;in.adc[0]=2069U;in.adc[1]=2068U;in.adc[2]=2069U;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_RESIDUAL&&motion_adc_trip.seq==1U);
  assert(motion_adc_trip.current_ma[0]==-19&&motion_adc_trip.current_ma[1]==-13&&
         motion_adc_trip.current_ma[2]==-21&&motion_adc_trip.residual_ma==-53);
  input(&in,2);in.pwm_active=true;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_RESIDUAL&&motion_adc_trip.seq==1U);

  /* The active calibration still uses the same phase threshold. */
  assert(MotionRuntime_Init(&r,&cfg)==RUN_OK);input(&in,1);in.pwm_active=true;
  in.adc[0]=2129U;in.adc[1]=2068U;in.adc[2]=2069U;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_PHASE&&motion_adc_trip.current_ma[0]>150);

  cfg.operating_zero[1]=0U;
  assert(MotionRuntime_Init(&r,&cfg)==RUN_CONFIG&&r.fault==RUN_CONFIG);
  /* Legacy configuration ignores the appended zeros and the physical flag. */
  cfg=config();assert(!cfg.operating_zero_valid);assert(MotionRuntime_Init(&r,&cfg)==RUN_OK);
  input(&in,1);in.pwm_active=true;in.adc[0]=2059U;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK);
}
static uint32_t start_voltage(MotionRuntime *r,RuntimeInput *in,RuntimeOutput *out,
                              volatile MotionUpload *u)
{
  RuntimeConfig cfg=config();cfg.sensor_tracking=false;
  assert(MotionRuntime_Init(r,&cfg)==RUN_OK);
  r->electrical.qualified=true;r->electrical.state=ENCODERLESS_QUALIFIED;
  for(unsigned k=0;k<3;k++){r->electrical.order[k]=(uint8_t)k;r->electrical.polarity[k]=1;}
  *u=(MotionUpload){.commit=MOTION_COMMIT,.session=1,.seq=1,.mode=MOT_VOLTAGE_OPENLOOP,
    .target=(100<<16)|500,.duration_ms=1000,.heartbeat=1};
  u->check=MotionMailbox_Check((const MotionUpload *)u);
  for(uint32_t n=1;n<=80;n++)
  {input(in,n);in->pwm_active=n>23;assert(MotionRuntime_Step(r,in,u,out)==RUN_OK);}
  assert(r->motor.running&&out->valid&&r->electrical_started&&r->foc_active);
  return 80U;
}
static void test_voltage_residual_neutral(void)
{
  MotionRuntime r;RuntimeInput in;RuntimeOutput out;volatile MotionUpload u={0};
  uint32_t n=start_voltage(&r,&in,&out,&u),counter=r.electrical.counter;
  input(&in,++n);in.pwm_active=true;in.adc[1]=2063; /* 40 mA, residual-only mismatch. */
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK&&out.valid&&!out.prime);
  assert(out.foc.ccr[0]==900&&out.foc.ccr[1]==900&&out.foc.ccr[2]==900);
  assert(r.electrical.counter==counter+1&&r.frames==1&&r.voltage_residual_streak==1);
  assert(motion_voltage_residual_events==1&&motion_adc_trip.magic==0);
  input(&in,++n);in.pwm_active=true;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK&&out.valid&&r.voltage_residual_streak==0);
  assert(out.foc.ccr[0]!=out.foc.ccr[1]); /* Valid feedback resumes voltage control. */
  input(&in,++n);in.pwm_active=true;in.adc[1]=2063;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK&&out.valid);
  input(&in,++n);in.pwm_active=true;in.adc[1]=2063;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC&&!out.valid&&!r.motor.running);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_RESIDUAL&&motion_adc_trip.seq==n);

  n=start_voltage(&r,&in,&out,&u);
  input(&in,++n);in.pwm_active=true;in.adc[0]=2105;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC&&!out.valid);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_PHASE&&motion_voltage_residual_events==0);

  n=start_voltage(&r,&in,&out,&u);
  input(&in,++n);in.pwm_active=true;in.adc[1]=2063;in.adc[3]=900;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC&&!out.valid);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_BUS&&motion_voltage_residual_events==0);

  n=start_voltage(&r,&in,&out,&u);u.commit=MOTION_STOP;
  input(&in,++n);in.pwm_active=true;in.adc[1]=2063;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK&&!out.valid&&!r.motor.running);

  /* A bad sample cannot extend the absolute duration, even on expiry frame. */
  n=start_voltage(&r,&in,&out,&u);r.frames=19;r.elapsed_ms=r.motor.started_at+r.motor.duration-1U;
  r.motor.lease_at=r.elapsed_ms;r.motor.last_at=r.elapsed_ms;
  input(&in,++n);in.pwm_active=true;in.adc[1]=2063;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK&&!out.valid&&!r.motor.running);
}
int main(void)
{
#ifdef _WIN32
  SetErrorMode(SEM_FAILCRITICALERRORS|SEM_NOGPFAULTERRORBOX|SEM_NOOPENFILEERRORBOX);
#endif
  test_operating_zero_selection();
  test_voltage_residual_neutral();
  (void)trip(11,MOTION_ADC_TRIP_CONVERT,4095,2048,2048,725);
  (void)trip(12,MOTION_ADC_TRIP_PHASE,2105,2048,2048,725);
  (void)trip(13,MOTION_ADC_TRIP_RESIDUAL,2059,2059,2059,725);
  (void)trip(14,MOTION_ADC_TRIP_BUS,2048,2048,2048,900);
  RuntimeConfig cfg=config();MotionRuntime r;RuntimeInput in;RuntimeOutput out;volatile MotionUpload u={0};
  assert(MotionRuntime_Init(&r,&cfg)==RUN_OK);input(&in,20);
  in.adc[0]=2059;in.adc[1]=2048;in.adc[2]=2048;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK); /* 30 mA boundary passes. */
  input(&in,21);in.adc[0]=2105;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC);
  uint32_t first_seq=motion_adc_trip.seq;
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_PHASE&&first_seq==21U);
  input(&in,22);in.adc[0]=4095;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_PHASE&&motion_adc_trip.seq==first_seq);
  assert(MotionRuntime_Init(&r,&cfg)==RUN_OK&&motion_adc_trip.magic==0U&&
    motion_adc_trip.reason==0U&&motion_adc_trip.seq==0U&&motion_adc_trip.raw[0]==0U);
  /* Replay the retained physical sample using the measured calibration. */
  cfg.adc=(MiniAdcConfig){3250,300,{2074,2072,2074},1};
  assert(MotionRuntime_Init(&r,&cfg)==RUN_OK);input(&in,1);
  in.adc[0]=2068;in.adc[1]=2066;in.adc[2]=2074;in.adc[3]=779;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC);
  assert(motion_adc_trip.reason==MOTION_ADC_TRIP_RESIDUAL);
  assert(motion_adc_trip.current_ma[0]==-16&&motion_adc_trip.current_ma[1]==-16&&
         motion_adc_trip.current_ma[2]==0&&motion_adc_trip.residual_ma==-32);
  puts("PASS: runtime ADC trip captures conversion, phase, residual, bus, boundary, first cause, and init clear");
}
