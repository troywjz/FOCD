/* Deterministic control workload, no physical peripheral or actuator.
 * Cross-compiled by measure_servo.py with the same simulated board. */
#define main unused_board_main
#include "test_motion_board.c"
#undef main

volatile uint32_t servo_observation[6];

static void observe(unsigned n)
{
  frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(!motion_board_report.fault && !motion_report.motion_fault && !motion_report.runtime_fault);
  servo_observation[0]=TIM1->CCR1;
  servo_observation[1]=TIM1->CCR2;
  servo_observation[2]=TIM1->CCR3;
  servo_observation[3]=TIM1->CCER;
  servo_observation[4]=motion_endpoint_report.state;
  servo_observation[5]=n;
}

int main(void)
{
  fixture();prepare();
  for(unsigned i=0;i<20;i++)observe(i);
  for(unsigned mode=MOT_CURRENT;mode<=MOT_RELATIVE;mode++){
    const int32_t targets[]={0,90,-300,1800,-600};
    MotionUpload u={MOTION_COMMIT,17,mode,mode,targets[mode],100,1,0};
    u.check=MotionMailbox_Check(&u);
    motion_upload=u;
    for(unsigned i=0;i<140;i++){
      /* Include saturation, scheduled SSI, one neutral frame and recovery. */
      int offset=i>=41 && i<90?36:0;
      calibration_raw[0]=2048+offset;
      calibration_raw[1]=2048-offset;
      calibration_raw[2]=2048+(i==98?14:0);
      observe(20+(mode-1)*141+i);
      /* Mailbox period is 20 frames, followed by the neutral arm slot. */
      if(i>22)assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
      if(i==98)assert(TIM1->CCR1==900 && TIM1->CCR2==900 && TIM1->CCR3==900);
    }
    motion_upload.commit=MOTION_STOP;
    observe(19+mode*141);
    assert(running_highz() && !motion_upload.commit);
  }
  return 0;
}
