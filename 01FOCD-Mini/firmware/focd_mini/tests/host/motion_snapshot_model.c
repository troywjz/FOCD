/* Native fixture for the production endpoint snapshot handshake.
 * Actuator callbacks only count/track calls; they never touch hardware. */
#include "motion_endpoint.h"
#include "rl_plant.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

static RlPlant plant;
static uint32_t seq;
static bool output_enabled;
static uint32_t apply_count;
static uint16_t compare_state[3]={900,900,900};

static bool model_arm(void) { output_enabled=true; return true; }
static bool model_ready(void) { return output_enabled; }
static bool model_apply(const uint16_t compare[3])
{
  for(unsigned i=0;i<3;i++) if(compare[i]<600U || compare[i]>1200U) return false;
  for(unsigned i=0;i<3;i++) compare_state[i]=compare[i];
  ++apply_count;
  return output_enabled;
}
static void model_off(void) { output_enabled=false; }
static bool model_quiesce(void) { output_enabled=false; return true; }

API void snapshot_model_reset(void)
{
  static const MotionActuator actuator={model_arm,model_ready,model_apply,model_off,model_quiesce};
  const RuntimeConfig config={.calibration_valid=true,
    .foc={.zero_count=211,.pole_pairs=7,.direction=1,.max_delta_count=128,
      .min_bus_mv=6900,.max_bus_mv=8400,.max_current_ma=120,.max_residual_ma=30,
      .max_voltage_mv=300,.guard_ticks=90,.kp_q12=2458,.ki_step_q12=512},
    .adc={3300,300,{2046,2051,2049},1},
    .motion={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
  seq=0; apply_count=0; output_enabled=false;
  compare_state[0]=compare_state[1]=compare_state[2]=900;
  /* Export begins only after a host request; Init performs no snapshot work. */
  motion_snapshot=(MotionSnapshot){.request=0,.ack=0};
  (void)MotionEndpoint_Init(&config,&actuator,true);
  RlPlant_Init(&plant,2.5,280e-6,7600);
}

API void *snapshot_model_buffer(unsigned which)
{
  if(which==0) return (void *)&motion_upload;
  if(which==1) return (void *)&motion_report;
  if(which==2) return (void *)&motion_snapshot;
  if(which==3) return (void *)&motion_music_upload;
  if(which==4) return (void *)&motion_music_report;
  return NULL;
}

API void snapshot_model_tick(unsigned ms)
{
  for(unsigned n=0;n<ms*20U;n++)
  {
    RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,
      .seq=seq,.time_us=seq*50U,.ssi={0x48,0xd0,0x12}};
    (void)RlPlant_Sample(&plant,in.adc);
    MotionEndpoint_Step(&in);
    if(output_enabled) RlPlant_Advance(&plant,compare_state);
    else { const uint16_t zero[3]={900,900,900}; RlPlant_Advance(&plant,zero); }
    MotionEndpoint_Publish();
    ++seq;
  }
}
API uint32_t snapshot_model_frames(void) { return motion_endpoint_report.frames; }
API uint32_t snapshot_model_applies(void) { return apply_count; }
API bool snapshot_model_outputs_enabled(void) { return output_enabled; }
