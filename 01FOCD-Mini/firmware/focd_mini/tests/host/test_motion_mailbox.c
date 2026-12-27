#undef NDEBUG
#include <assert.h>
#include "motion_mailbox.h"
int main(void)
{
  MotionConfig c={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4};
  MotionFeedback f={0,0,true,true,true,true};
  MotorMotion motor; MotionMailbox box={0};
  volatile MotionUpload input={0}; MotionOutput out;
  assert(!MotorMotion_Init(&motor,&c));
  MotionUpload packet={MOTION_COMMIT,123,1,MOT_CURRENT,40,500,1,0};
  packet.check=MotionMailbox_Check(&packet);
  input=packet;input.commit=0;
  assert(!MotionMailbox_Poll(&box,&motor,0,&input,&f) && !motor.running);
  input.commit=MOTION_COMMIT;
  assert(!MotionMailbox_Poll(&box,&motor,0,&input,&f));
  assert(motor.running && !input.commit && box.accepted==1);
  for(unsigned t=1;t<100;t++)
  {
    if(t%25==0){input.heartbeat++;assert(!MotionMailbox_Poll(&box,&motor,t,&input,&f));}
    assert(!MotorMotion_Step(&motor,t,&f,&out) && out.valid);
  }
  input.commit=MOTION_STOP;
  assert(!MotionMailbox_Poll(&box,&motor,100,&input,0));
  assert(!motor.running && !motor.iq);
  input=packet;input.target=41;
  assert(MotionMailbox_Poll(&box,&motor,101,&input,&f)==MOT_ORDER);
  assert(!motor.running && box.rejected==1);
  input=packet;
  assert(MotionMailbox_Poll(&box,&motor,102,&input,&f)==MOT_ORDER);
  assert(!motor.running);
  assert(!MotorMotion_Init(&motor,&c));box=(MotionMailbox){0};input=packet;
  assert(!MotionMailbox_Poll(&box,&motor,200,&input,&f));
  input.heartbeat++;
  assert(MotionMailbox_Poll(&box,&motor,300,&input,&f)==MOT_EXPIRED);
  assert(!motor.running);
  assert(!MotorMotion_Init(&motor,&c));box=(MotionMailbox){0};input=packet;
  assert(!MotionMailbox_Poll(&box,&motor,400,&input,&f));
  input.session=124;input.heartbeat++;
  assert(MotionMailbox_Poll(&box,&motor,401,&input,&f)==MOT_ORDER && !motor.running);
}
