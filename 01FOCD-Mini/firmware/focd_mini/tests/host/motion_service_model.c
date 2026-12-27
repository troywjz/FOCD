/* Native transport fixture around the actual service and electrical kernel.
 * The shaft is stationary. Movement regression uses a separate mechanical model. */
#include "motion_service.h"
#include "model_config.h"
#include "rl_plant.h"
#include <stddef.h>
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif
static MotionService service;
static RlPlant plant;
static uint32_t seq;
API void service_reset(void)
{
  RuntimeConfig cfg={.calibration_valid=true,.foc=model_config,
    .adc={3300,300,{2046,2051,2049},1},
    .motion={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
  seq=0;
  MotionService_Init(&service,&cfg,false,true);
  RlPlant_Init(&plant,2.5,280e-6,12000);
}
API void *service_buffer(unsigned which)
{ return which==0 ? (void *)&service.upload : which==1 ? (void *)&service.report : NULL; }
API void service_tick(unsigned ms)
{
  for(unsigned n=0;n<ms*20;n++)
  {
    RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,
                    .seq=seq,.time_us=seq*50,.ssi={0x48,0xd0,0x12}};
    RuntimeOutput out;
    RlPlant_Sample(&plant,in.adc);
    MotionService_Step(&service,&in,&out);
    /* Numerical output drives only this synthetic winding, regardless of
     * the physical valid bit, which remains false in compute-only mode. */
    if(service.runtime.motor.running && !service.runtime.fault)
      RlPlant_Advance(&plant,out.foc.ccr);
    else
    {
      const uint16_t zero[3]={900,900,900};
      RlPlant_Advance(&plant,zero);
    }
    ++seq;
  }
}
