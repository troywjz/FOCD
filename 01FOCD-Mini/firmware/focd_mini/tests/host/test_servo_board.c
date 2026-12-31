/* Use the same simulated peripherals as the motion integration tests. */
#define main legacy_board_tests
#include "test_motion_board.c"
#undef main

int main(void)
{
  test_supply_latch_and_no_battery();
  test_neutral_calibration_faults();
  test_operating_zero_is_candidate_only();
  test_operating_zero_publication();
  test_interleaved_bus_delivery();
  /* A healthy heartbeat cannot keep a motionless high-effort servo alive.
   * The fixture holds the encoder fixed and presents fresh ADC frames. */
  for(int sign=-1;sign<=1;sign+=2){
    fixture();prepare();
    MotionUpload blocked={MOTION_COMMIT,17,1,MOT_VELOCITY,sign*1500,1000,1,0};
    blocked.check=MotionMailbox_Check(&blocked);motion_upload=blocked;
    unsigned i=0;
    for(;i<10000 && motion_board_report.state==MOTION_BOARD_ACTIVE;i++){
      if(i && i%400U==0U)++motion_upload.heartbeat;
      frame(50U);MotionBoard_Poll(&watchdog,ticks);
    }
    assert(i>=5000 && i<10000 && isolated());
    assert(motion_board_report.state==MOTION_BOARD_FAULT);
    assert(motion_report.motion_fault==MOT_STALLED && motion_report.runtime_fault==RUN_MOTION);
  }
  fixture();prepare();
  MotionUpload spring={MOTION_COMMIT,17,1,MOT_HAPTIC,0,100,1,0};
  spring.check=MotionMailbox_Check(&spring);motion_upload=spring;
  for(unsigned i=0;i<61;i++){frame(50);MotionBoard_Poll(&watchdog,ticks);}
  assert(motion_endpoint_report.state==ENDPOINT_ACTIVE && motion_report.mode==MOT_HAPTIC);
  assert(motion_report.iq==0 && motion_report.target==motion_report.position);
  motion_upload.commit=MOTION_STOP;frame(50U);
  assert(running_highz() && !motion_upload.commit);
  fixture();prepare();
  TIM2->CNT=65500U;tim2_high=0;
  last_capture_us=last_bus_us=last_main_us=65500U;
  MotionGuard_Init(&guard,last_capture_us,ticks,motion_board_report.frames);
  TIM2->CCR1=(uint16_t)(65500U+200U);
  for(unsigned i=1;i<=13;i++){
    frame(50U);MotionBoard_Poll(&watchdog,ticks);
    assert(timer_us()==65500U+50U*i && motion_board_report.state==MOTION_BOARD_ACTIVE);
    assert(tim2_high==(i<13?0U:65536U));
  }
  advance(200U);
  assert(motion_board_report.fault==15U && isolated());
  for(unsigned mode=MOT_CURRENT;mode<=MOT_RELATIVE;mode++){
    fixture();prepare();
    MotionUpload u={MOTION_COMMIT,17,1,mode,mode==MOT_POSITION?1244:10,100,1,0};
    u.check=MotionMailbox_Check(&u);motion_upload=u;
    for(unsigned i=0;i<61;i++){frame(50);MotionBoard_Poll(&watchdog,ticks);}
    assert(motion_endpoint_report.state==ENDPOINT_ACTIVE && motion_report.mode==mode);
    motion_upload.commit=MOTION_STOP;
    frame(50U);
    assert(running_highz() && !motion_upload.commit && motion_endpoint_report.state==ENDPOINT_READY);
  }
  fixture();prepare();
  MotionUpload denied={MOTION_COMMIT,17,1,MOT_MUSIC,10,100,1,0};
  denied.check=MotionMailbox_Check(&denied);motion_upload=denied;
  frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && isolated() && !motion_endpoint_report.writes);
  fixture();prepare();
  MotionUpload u={MOTION_COMMIT,17,1,MOT_CURRENT,10,1000,1,0};
  u.check=MotionMailbox_Check(&u);motion_upload=u;
  for(unsigned i=0;i<2000;i++){frame(50U);MotionBoard_Poll(&watchdog,ticks);}
  assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
  frame(50U); /* 100 ms lease still expires on the mailbox boundary. */
  assert(motion_board_report.state==MOTION_BOARD_FAULT && isolated());
  return 0;
}
