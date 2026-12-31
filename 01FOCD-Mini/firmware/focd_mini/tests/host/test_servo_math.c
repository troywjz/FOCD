/* Compare the bounded 32-bit state to a full-width reference at limits. */
#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include "motor_motion.h"
#include "encoderless.h"
#include "servo_stall.h"

int main(void)
{
  for(int soft=0;soft<=1;soft++)for(int f=1;f<=ENCODERLESS_MAX_ELECTRICAL_MHZ;f++){
    Encoderless e={.qualified=true,.soft_start=soft};
    assert(Encoderless_StartRotate(&e,f,100,2000));
    uint64_t turn=(uint64_t)f<<32;
    uint64_t den=40000000ULL*e.ramp_ticks;
    assert(e.phase_denominator*1024ULL==den);
    assert(e.phase_increment_whole==turn/den);
    assert(e.phase_increment_remainder*1024ULL==turn%den);
    assert(e.phase_accel_whole==2*turn/den);
    assert(e.phase_accel_remainder*1024ULL==2*turn%den);
    assert(e.phase_const_whole==turn/20000000U);
    assert(e.phase_const_remainder*1024ULL==turn%20000000U*2*e.ramp_ticks);
  }
  MotionConfig cfg={100,10000,163840,2000000,1000000,-16777216,16777216,
                    8000,65535,32768,32768,4096};
  for(int sign=-1;sign<=1;sign+=2){
    {
      MotorMotion m;
      MotionFeedback f={16380,0,true,true,true,true};
      MotionCommand c={1,MOT_CURRENT,sign*20,200};
      assert(MotorMotion_Init(&m,&cfg)==MOT_OK);
      assert(MotorMotion_Command(&m,0,&c,&f)==MOT_OK);
      f.position+=sign*SERVO_CURRENT_TRAVEL_COUNTS;
      assert(MotorMotion_Update(&m,1,&f)==MOT_OK);
      c.seq++;
      assert(MotorMotion_Command(&m,2,&c,&f)==MOT_OK);
      f.position+=sign;
      assert(MotorMotion_Update(&m,3,&f)==MOT_RANGE && !m.iq && !m.running);
      MotionConfig guarded=cfg;guarded.max_speed=8000;
      assert(MotorMotion_Init(&m,&guarded)==MOT_OK);
      assert(MotorMotion_Command(&m,0,&c,&f)==MOT_OK);
      f.speed=sign*8001;
      assert(MotorMotion_Update(&m,1,&f)==MOT_RANGE && !m.running && !m.iq);
      assert(MotorMotion_Init(&m,&guarded)==MOT_OK);
      f.speed=0;
      assert(MotorMotion_Command(&m,0,&c,&f)==MOT_OK);
      f.speed=sign*(SERVO_CURRENT_SPEED_CPS+1);
      assert(MotorMotion_Update(&m,1,&f)==MOT_RANGE && !m.running && !m.iq);
    }
    {
      ServoStall s={0};
      MotorMotion m={.mode=MOT_VELOCITY,.running=true,.velocity=1000*sign,.target=1500*sign,
                     .cfg.max_current=125,.iq=113*sign};
      for(unsigned ms=0;ms<250;ms++)
        assert(!ServoStall_Check(&s,&m,16380+(int)(ms%9),UINT32_MAX-100U+ms));
      assert(ServoStall_Check(&s,&m,16384,149U)); /* elapsed = 250, across wrap */
      m.iq=112*sign;
      assert(!ServoStall_Check(&s,&m,16384,150U) && !s.direction);
      m.iq=113*sign;
      assert(!ServoStall_Check(&s,&m,16384,151U));
      assert(!ServoStall_Check(&s,&m,16393,401U) && s.since_ms==401U);
      m.iq*=-1;
      assert(!ServoStall_Check(&s,&m,16393,651U) && !s.direction);
      m.iq*=-1;m.mode=MOT_POSITION;
      assert(!ServoStall_Check(&s,&m,16393,652U) && !s.direction);
      m.mode=MOT_VELOCITY;m.velocity=sign*999;
      assert(!ServoStall_Check(&s,&m,16393,653U) && !s.direction);
    }
    {
      MotorMotion h;
      MotionFeedback f={16380,0,true,true,true,true};
      MotionCommand c={1,MOT_HAPTIC,0,500};
      MotionConfig limited=cfg;limited.max_current=20;
      assert(MotorMotion_Init(&h,&limited)==MOT_OK);
      assert(MotorMotion_Command(&h,0,&c,&f)==MOT_OK && h.target==16380);
      f.position+=sign*8;
      assert(MotorMotion_Update(&h,1,&f)==MOT_OK && h.iq==0);
      f.speed=sign*1280;
      assert(MotorMotion_Update(&h,2,&f)==MOT_OK && h.iq==-sign*5);
      f.speed=0;f.position=h.target+sign*2000;
      for(int k=3;k<=9;k++)assert(MotorMotion_Update(&h,k,&f)==MOT_OK);
      assert(h.iq==-sign*20);
      f.position=h.target+sign*4097;
      assert(MotorMotion_Update(&h,10,&f)==MOT_TRACKING && !h.running && !h.iq);
      assert(MotorMotion_Init(&h,&limited)==MOT_OK);
      f.encoder_ok=false;
      assert(MotorMotion_Command(&h,0,&c,&f)==MOT_FEEDBACK);
      assert(MotorMotion_Init(&h,&limited)==MOT_OK);
      f.encoder_ok=true;c.target=sign;
      assert(MotorMotion_Command(&h,0,&c,&f)==MOT_RANGE);
    }
    {
      MotorMotion loop; MotionFeedback f={0,0,true,true,true,true};
      MotionCommand cmd={1,MOT_VELOCITY,1500*sign,500};
      MotionConfig low=cfg;low.speed_kp_q12=80;low.speed_ki_q12=1;
      assert(MotorMotion_Init(&loop,&low)==MOT_OK);
      assert(MotorMotion_Command(&loop,0,&cmd,&f)==MOT_OK);
      loop.integral_q12=sign*100*4096;
      f.speed=sign*5000;
      for(unsigned k=1;k<=4;k++)assert(MotorMotion_Update(&loop,k,&f)==MOT_OK);
      assert(loop.integral_q12*sign>0 && loop.iq*sign<0);
    }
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
