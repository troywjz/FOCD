/* Compare the bounded 32-bit state to a full-width reference at limits. */
#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include "motor_motion.h"

int main(void)
{
  MotionConfig cfg={100,10000,163840,2000000,1000000,-16777216,16777216,
                    8000,65535,32768,32768,4096};
  for(int sign=-1;sign<=1;sign+=2){
    for(unsigned shift=0;shift<=8;shift++){
      MotorMotion m;
      MotionFeedback feedback={0,-sign*65535,true,true,true,true};
      assert(MotorMotion_Init(&m,&cfg)==MOT_OK);
      MotionCommand c={1,MOT_VELOCITY,0,500};
      assert(MotorMotion_Command(&m,0,&c,&feedback)==MOT_OK);
      m.speed_integral_shift=shift;
      m.integral_q12=sign*8000*4096;
      /* The proportional term and integral combined can exceed INT32_MAX. */
      assert(MotorMotion_Update(&m,1,&feedback)==MOT_OK);
      assert(m.iq==sign*1000 && m.integral_q12==sign*8000*4096);
      feedback.speed=sign*65536;
      assert(MotorMotion_Update(&m,2,&feedback)==MOT_TRACKING && !m.running);
    }
    MotorMotion m;
    MotionFeedback f={-sign*16777216,0,true,true,true,true};
    assert(MotorMotion_Init(&m,&cfg)==MOT_OK);
    MotionCommand cmd={1,MOT_POSITION,sign*16777216,500};
    assert(MotorMotion_Command(&m,0,&cmd,&f)==MOT_OK);
    assert(MotorMotion_Update(&m,1,&f)==MOT_OK && m.velocity==sign*2000);
    assert(m.iq==sign*1000);
  }
  return 0;
}
