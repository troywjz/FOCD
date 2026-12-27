#include "motion_cadence.h"
#include <stddef.h>
#include "mini_foc.h"
bool MotionCadence_Begin(MotionCadence *c,uint16_t now,bool adc,bool down,bool update,uint32_t phase)
{
  if(!c)return false;
  if(c->fault)return false;
  if(c->open || !adc || !down || !update || phase>MINI_FOC_CC4-MINI_FOC_ADC_TICKS || phase<1050U)
  { c->fault=true;return false; }
  if(c->seen)
  {
    uint16_t gap=(uint16_t)(now-c->last_entry);
    if(gap<3480 || gap>3720){c->fault=true;return false;}
    if(!c->min_period || gap<c->min_period)c->min_period=gap;
    if(gap>c->max_period)c->max_period=gap;
  }
  c->budget=phase+1800U-100U;
  if(c->budget>MINI_FOC_PRELOAD_MAX_CYCLES)c->budget=MINI_FOC_PRELOAD_MAX_CYCLES;
  c->last_entry=now;c->open=c->seen=true;return true;
}
bool MotionCadence_End(MotionCadence *c,uint16_t now,bool update,bool adc)
{
  if(!c)return false;
  uint16_t cycles=(uint16_t)(now-c->last_entry);
  c->last_body=cycles;c->last_end_flags=(update?1U:0U)|(adc?2U:0U);
  if(cycles>c->max_body)c->max_body=cycles;
  /* Strict capture path: budget remains tied to actual down-count position
   * with 100 clocks reserved before the next crest update. */
  if(c->fault || !c->open || update || adc || cycles>c->budget)
  {c->fault=true;c->open=false;return false;}
  c->open=false;++c->frames;return true;
}
bool MotionCadence_EndCommitted(MotionCadence *c,uint16_t now,bool update,bool adc,bool complete)
{
  if(!c)return false;
  uint16_t cycles=(uint16_t)(now-c->last_entry);
  c->last_body=cycles;c->last_end_flags=(update?1U:0U)|(adc?2U:0U);
  if(cycles>c->max_body)c->max_body=cycles;
  if(c->fault || !c->open || !complete || adc || cycles>MOTION_FRAME_FINISH_CYCLES)
  {c->fault=true;c->open=false;return false;}
  c->open=false;++c->frames;return true;
}
