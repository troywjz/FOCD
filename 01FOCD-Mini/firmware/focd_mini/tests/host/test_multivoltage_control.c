#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "mini_foc.h"
#include "motor_motion.h"
#include "rl_plant.h"

/* Host-only characterization of the existing measured-bus FOC path.
 * It does not change production limits or model a battery/power stage. */
static const uint32_t buses_mv[] = {7400U, 8400U, 11100U, 12600U};

static MiniFocConfig foc_config(void)
{
  return (MiniFocConfig){.pole_pairs=7U,.direction=1,.max_delta_count=64U,
    .min_bus_mv=6900U,.max_bus_mv=13000U,.max_current_ma=120U,
    .max_residual_ma=30U,.max_voltage_mv=400U,.guard_ticks=90U,
    .kp_q12=2458U,.ki_step_q12=512U};
}

static void current_loop_at_bus(uint32_t bus_mv)
{
  MiniFoc f;
  MiniFocConfig cfg=foc_config();
  assert(MiniFoc_Init(&f,&cfg)==MINI_FOC_OK);
  RlPlant plant;
  assert(RlPlant_Init(&plant,2.5,280e-6,bus_mv));
  MiniAdcConfig ac={3300U,300U,{2046U,2051U,2049U},1U};
  MiniAdcPrepared prepared;
  assert(MiniAdc_Prepare(&ac,&prepared)==MINI_ADC_OK);
  int32_t last_iq=0;
  for(uint32_t seq=0;seq<2400U;seq++)
  {
    if(seq==800U)plant.bus_mv=bus_mv<10000U?8400U:12600U;
    if(seq==1600U)plant.bus_mv=bus_mv;
    uint16_t raw[4];
    assert(RlPlant_Sample(&plant,raw));
    MiniAdcSample sample;
    assert(MiniAdc_ConvertPrepared(&prepared,raw,&sample)==MINI_ADC_OK);
    MiniFocInput in={.adc=sample,.seq=seq,.angle_count=0,.valid=true,
      .id_ref_ma=0,.iq_ref_ma=50};
    MiniFocOutput out;
    assert(MiniFoc_Step(&f,&in,&out)==MINI_FOC_OK);
    assert(abs(out.iq_ma)<=cfg.max_current_ma);
    assert(out.vd_mv*out.vd_mv+out.vq_mv*out.vq_mv<=
           (int32_t)cfg.max_voltage_mv*cfg.max_voltage_mv);
    assert(out.ccr[0]<=MINI_FOC_COMPARE_MAX && out.ccr[1]<=MINI_FOC_COMPARE_MAX &&
           out.ccr[2]<=MINI_FOC_COMPARE_MAX);
    assert(RlPlant_Advance(&plant,out.ccr));
    last_iq=out.iq_ma;
  }
  /* Same current target should settle near the same measured current over
   * the full supported two and three cell bus range. */
  assert(last_iq>=42 && last_iq<=58);
  printf("bus=%lu mV iq=%ld mA\n",(unsigned long)bus_mv,(long)last_iq);
}

static void cascaded_modes(uint32_t bus_mv,MotionMode mode)
{
  const MotionConfig cfg={.lease_ms=100U,.max_duration_ms=8000U,
    .max_speed=3000U,.accel=12000U,.current_slew=10000U,
    .min_position=-100000,.max_position=100000,.max_current=100U,
    .max_error=3000U,.position_kp_q12=4096U,.speed_kp_q12=512U,
    .speed_ki_q12=4U};
  MotorMotion m;MotionOutput output;MotionFeedback fb={0,0,true,true,true,true};
  MiniFoc f;MiniFocConfig fc=foc_config();RlPlant plant;
  MiniAdcConfig ac={3300,300,{2046,2051,2049},1};MiniAdcPrepared prepared;
  assert(MotorMotion_Init(&m,&cfg)==MOT_OK);
  assert(MiniFoc_Init(&f,&fc)==MINI_FOC_OK);
  assert(RlPlant_Init(&plant,2.5,280e-6,bus_mv));
  assert(MiniAdc_Prepare(&ac,&prepared)==MINI_ADC_OK);
  const int target=mode==MOT_CURRENT?40:500;
  MotionCommand command={1,mode,target,5000};
  assert(MotorMotion_Command(&m,0,&command,&fb)==MOT_OK);
  double velocity=0,position=0;uint32_t seq=0;int iq=0;
  /* Cascaded 1 kHz mechanics and 20 kHz RL/current model. This checks
   * voltage invariance, without claiming a measured motor/load model. */
  for(unsigned ms=1;ms<=4000;ms++)
  {
    if(ms%25==0)assert(MotorMotion_Heartbeat(&m,ms,1)==MOT_OK);
    assert(MotorMotion_Step(&m,ms,&fb,&output)==MOT_OK&&output.valid);
    for(unsigned k=0;k<20;k++)
    {
      uint16_t raw[4];MiniAdcSample adc;MiniFocOutput out;
      assert(RlPlant_Sample(&plant,raw));
      assert(MiniAdc_ConvertPrepared(&prepared,raw,&adc)==MINI_ADC_OK);
      MiniFocInput in={.adc=adc,.seq=seq++,.angle_count=(uint16_t)fb.position&16383U,
        .valid=true,.iq_ref_ma=output.iq_ma};
      assert(MiniFoc_Step(&f,&in,&out)==MINI_FOC_OK);
      assert(RlPlant_Advance(&plant,out.ccr));iq=out.iq_ma;
    }
    velocity+=(iq*20-velocity)*.02;position+=velocity/1000;
    fb.speed=(int)velocity;fb.position=(int)position;
  }
  if(mode==MOT_CURRENT)assert(abs(iq-target)<12);
  if(mode==MOT_VELOCITY)assert(abs(fb.speed-target)<25);
  if(mode==MOT_POSITION)assert(abs(fb.position-target)<20);
  printf("mode=%u bus=%lu position=%ld speed=%ld iq=%d\n",mode,(unsigned long)bus_mv,
    (long)fb.position,(long)fb.speed,iq);
}

static void bus_rejection_and_output_window(void)
{
  MiniFoc f;MiniFocConfig cfg=foc_config();MiniFocOutput out;
  assert(MiniFoc_Init(&f,&cfg)==MINI_FOC_OK);
  MiniFocInput in={.valid=true,.seq=1U,.angle_count=0U,
    .adc={.ma={0,0,0},.bus_mv=6000U},.iq_ref_ma=40};
  assert(MiniFoc_Step(&f,&in,&out)==MINI_FOC_BUS);
  assert(!f.started && !f.integral_q12[0] && !f.integral_q12[1]);
  assert(MiniFoc_Init(&f,&cfg)==MINI_FOC_OK);
  in.seq=2U;in.adc.bus_mv=13100U;
  assert(MiniFoc_Step(&f,&in,&out)==MINI_FOC_BUS);
  assert(!f.started && !f.integral_q12[0] && !f.integral_q12[1]);
  assert(MINI_FOC_COMPARE_MAX<MINI_FOC_ARR);
}

int main(void)
{
  for(unsigned i=0;i<sizeof buses_mv/sizeof buses_mv[0];i++)
    current_loop_at_bus(buses_mv[i]);
  for(unsigned i=0;i<sizeof buses_mv/sizeof buses_mv[0];i++)
    for(unsigned mode=MOT_CURRENT;mode<=MOT_POSITION;mode++)
      cascaded_modes(buses_mv[i],(MotionMode)mode);
  bus_rejection_and_output_window();
  puts("PASS: measured-bus current loop, outer-loop units, bus trips, CCR bound");
}
