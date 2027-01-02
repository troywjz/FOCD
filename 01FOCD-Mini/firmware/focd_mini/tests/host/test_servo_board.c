/* Use the same simulated peripherals as the motion integration tests. */
#define main legacy_board_tests
#include "test_motion_board.c"
#undef main

int main(void)
{
  /* Exercise the real fault snapshot consumed by encoder_idle, including
   * the next host read after PWM has been revoked. */
  for(unsigned mg=2;mg<=10;mg+=4){
    fixture();prepare();
    MotionUpload cmd={MOTION_COMMIT,17,1,MOT_CURRENT,10,1000,1,0};
    cmd.check=MotionMailbox_Check(&cmd);motion_upload=cmd;
    for(unsigned i=0;i<60;i++){frame(50);MotionBoard_Poll(&watchdog,ticks);}
    assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
    mock_field_flags=mg;frame(50);
    assert(isolated() && motion_board_report.state==MOTION_BOARD_FAULT);
    assert(motion_board_report.fault==13U && !motion_board_report.spi_result && !motion_board_report.guard_fault);
    ++motion_snapshot.request;
    for(unsigned i=0;i<4;i++)MotionBoard_Poll(&watchdog,ticks);
    assert(motion_snapshot.request==motion_snapshot.ack && isolated());
    assert(!motion_report.mode && !motion_report.motion_fault && !motion_report.capabilities);
    assert(motion_report.runtime_fault==RUN_ENCODER && motion_sensor_report.mg==mg);
    assert(motion_sensor_report.generation==motion_report.generation);
    if(mg!=10)assert(motion_sensor_report.status==MINI_SPI_MAGNET);
  }
#ifdef FOCD_SERVO_MONITOR
  fixture();
  motion_board_report.request=MOTION_BOARD_SUPPLY_REQUEST;
  MotionBoard_Poll(&watchdog,ticks);
  assert(isolated() && !owns_control && servo_idle_env[0]==1 && servo_idle_env[2]==1489U);
  assert((ADC1->SMPR1&(7U<<18))==(7U<<18));
  fixture();enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  ResidualLog *log=&servo_workspace.log;
  assert(runtime_ready && log->magic==0x33434441U && servo_residual_log==log);
  for(uint32_t n=1;n<=25;n++){
    RuntimeInput bad={.seq=10U*n,.pwm_active=true,.adc={2083,2062,2101,1134}};
    motion_voltage_residual_events=n;
    MotionRuntime_RecordResidual(&bad,1234,951);
  }
  assert(log->event[0].seq==10U && log->event[0].raw[2]==2101U);
  assert(log->event[8].seq==250U && log->event[8].phase==951U && log->event[8].angle==1234U);
  fixture();assert(!servo_residual_log && !servo_workspace.log.magic && !servo_idle_env[0]);
#endif
  fixture();
  motion_board_report.request=MOTION_BOARD_SSI_FAST;
  MotionBoard_Poll(&watchdog,ticks);
  assert(!owns_control && isolated() && servo_ssi_idle[0]==1 && !motion_board_report.frames);
  assert(servo_ssi_idle[16]>>10==1234U);
  motion_board_report.request=MOTION_BOARD_SSI_SLOW;
  MotionBoard_Poll(&watchdog,ticks);
  assert(servo_ssi_idle[0]==2 && servo_ssi_idle[16]==15 && isolated() && !owns_control);
  encoder_fault=true;
  motion_board_report.request=MOTION_BOARD_SSI_FAST;
  MotionBoard_Poll(&watchdog,ticks);
  assert(isolated() && servo_ssi_idle[0]==2 && motion_board_report.fault==5);
  fixture();
  supply_input_raw=dma_input_raw=1160U;
  enter_neutral();
  assert((ADC1->SMPR2&0x1ffU)==73U*ADC_SAMPLETIME_13CYCLES_5);
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_STOPPED && isolated());
  assert(!runtime_ready && !runtime_config.operating_zero_valid && !runtime_config.calibration_valid);
  fixture();enter_neutral();
  calibration_raw[0]=2080U;calibration_raw[1]=2016U;
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.fault==8 && isolated() && !runtime_ready);
  /* Different rejection paths must keep the first failure and leave Hi-Z. */
  const unsigned masks[]={1,2,4,8,16,32,64};
  for(unsigned j=0;j<sizeof masks/sizeof masks[0];j++){
    fixture();enter_neutral();
    for(unsigned i=0;i<(j%2?126U:337U);i++)frame(50U);
    if(j==0)calibration_raw[1]=4095U;
    if(j>=1 && j<=3)calibration_raw[j-1]=2400U;
    if(j==4)calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2068U;
    if(j==5)motion_board_report.vbat_raw=400U;
    if(j==6)motion_board_report.vbat_mv=6500U;
    frame(50U);
    assert(isolated() && motion_board_report.fault==17U && !runtime_ready);
    assert((servo_neutral_detail[0] & masks[j]) && servo_zero_trip[3]==(j%2?127U:338U));
    if(j==0)assert(servo_neutral_detail[1]==MINI_ADC_CLIPPED);
    if(j==4)assert(servo_neutral_detail[0]==16 && servo_neutral_detail[5]>30);
    MotionBoard_Poll(&watchdog,ticks);
    assert(isolated() && motion_board_first_fault.code==17U);
  }
  /* Replay the captured frame 147 residual against its own Hi-Z zeros. */
  fixture();enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  for(unsigned i=0;i<146U;i++)frame(50U);
  const MiniAdcConfig captured={3259,1200,{2072,2071,2075},1};
  assert(MiniAdc_Prepare(&captured,&neutral_adc)==MINI_ADC_OK);
  calibration_raw[0]=2060;calibration_raw[1]=2050;calibration_raw[2]=2059;
  frame(50U);
  assert(isolated() && motion_board_report.fault==17U && !runtime_ready);
  assert(servo_zero_trip[3]==147U && servo_neutral_detail[0]==16 &&
         servo_neutral_detail[5]==-33);
#ifdef FOCD_SERVO_MONITOR
  fixture();enter_neutral();
  for(unsigned i=0;i<73U;i++)frame(50U);
  const MiniAdcConfig second={3256,1200,{2074,2073,2075},1};
  assert(MiniAdc_Prepare(&second,&neutral_adc)==MINI_ADC_OK);
  calibration_raw[0]=2052;calibration_raw[1]=2060;calibration_raw[2]=2065;
  frame(50U);
  assert(isolated() && motion_board_report.fault==17U && !runtime_ready && !servo_residual_log);
  assert(servo_zero_trip[3]==74U && servo_neutral_detail[0]==16 && servo_zero_peak[0]==-31);
  /* #39: remounted motor, normal 13.5-cycle window, neutral frame 64. */
  fixture();enter_neutral();
  for(unsigned i=0;i<63U;i++)frame(50U);
  const MiniAdcConfig remount={3254,1200,{2074,2072,2075},1};
  assert(MiniAdc_Prepare(&remount,&neutral_adc)==MINI_ADC_OK);
  calibration_raw[0]=2064;calibration_raw[1]=2052;calibration_raw[2]=2059;
  frame(50U);
  assert(isolated() && motion_board_report.fault==17U && !runtime_ready && !servo_residual_log);
  assert(servo_zero_trip[3]==64U && servo_neutral_detail[0]==16 &&
         servo_neutral_detail[5]==-31 && !runtime_config.operating_zero_valid);
#endif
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
