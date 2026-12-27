#undef NDEBUG
#include <assert.h>
#include "motion_cadence.h"
int main(void)
{
  MotionCadence c={0};
  for(unsigned i=0;i<100;i++)
  {
    uint16_t start=(uint16_t)(65000U+i*3600U);
    assert(MotionCadence_Begin(&c,start,true,true,true,1221));
    assert(MotionCadence_End(&c,(uint16_t)(start+2400),false,false));
  }
  assert(c.frames==100 && c.min_period==3600 && c.max_period==3600 && c.max_body==2400);
  for(unsigned f=0;f<8;f++)
  {
    c=(MotionCadence){0};
    if(f<4)
    {
      assert(!MotionCadence_Begin(&c,0,f!=0,f!=1,f!=2,f==3?1800:1221));
    }
    else
    {
      assert(MotionCadence_Begin(&c,0,true,true,true,1221));
      if(f==4)assert(!MotionCadence_Begin(&c,3600,true,true,true,1221));
      if(f==5)assert(!MotionCadence_End(&c,2901,false,false));
      if(f==6)assert(!MotionCadence_End(&c,2400,true,false));
      if(f==7)assert(!MotionCadence_End(&c,2400,false,true));
    }
    assert(c.fault && !MotionCadence_Begin(&c,7200,true,true,true,1221));
  }
  c=(MotionCadence){0};
  assert(MotionCadence_Begin(&c,65500,true,true,true,1050));
  assert(c.budget==2750);
  assert(!MotionCadence_End(&c,(uint16_t)(65500U+2751),false,false));
  c=(MotionCadence){0};
  assert(MotionCadence_Begin(&c,0,true,true,true,1221));
  assert(MotionCadence_End(&c,2400,false,false));
  assert(!MotionCadence_Begin(&c,7200,true,true,true,1221));
}
