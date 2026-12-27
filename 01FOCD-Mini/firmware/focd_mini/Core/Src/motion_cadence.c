#include "motion_cadence.h"
#include <stddef.h>
bool MotionCadence_Begin(MotionCadence *c,uint16_t now,bool adc,bool down,bool update,uint32_t phase)
{
  if(!c)return false;
  if(c->fault)return false;
  if(c->open || !adc || !down || !update || phase>1290U || phase<1050U)
  { c->fault=true;return false; }
  if(c->seen)
  {
    uint16_t gap=(uint16_t)(now-c->last_entry);
    if(gap<3480 || gap>3720){c->fault=true;return false;}
    if(!c->min_period || gap<c->min_period)c->min_period=gap;
    if(gap>c->max_period)c->max_period=gap;
  }
  c->budget=phase+1800U-100U;
  if(c->budget>2900U)c->budget=2900U;
  c->last_entry=now;c->open=c->seen=true;return true;
}
bool MotionCadence_End(MotionCadence *c,uint16_t now,bool update,bool adc)
{
  if(!c)return false;
  uint16_t cycles=(uint16_t)(now-c->last_entry);
  /* Entry is after ADC conversion. 2900 clocks leaves margin to the next
   * crest update from the measured entry-count interval above. */
  if(c->fault || !c->open || update || adc || cycles>c->budget)
  {c->fault=true;c->open=false;return false;}
  if(cycles>c->max_body)c->max_body=cycles;
  c->open=false;++c->frames;return true;
}
