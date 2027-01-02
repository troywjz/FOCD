#define main unused_board_tests
#include "test_motion_board.c"
#undef main

#ifdef FOCD_SERVO_PAIRED_ADC
static void test_pair_guards(void)
{
  fixture(); /* 2S must stay off, even for a standalone neutral request. */
  motion_board_report.request=MOTION_BOARD_NEUTRAL_DIAG_REQUEST;
  MotionBoard_Poll(&watchdog,ticks);
  assert(isolated() && motion_board_report.fault==4 && !runtime_ready);
  for(unsigned i=1;i<=8;i++){
    fixture();supply_input_raw=dma_input_raw=1160U;
    enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
    frame(50U);
    injected_rank=i;injected_offset=(i&1)?260:-260;frame(50U);
    assert(isolated() && motion_board_report.fault==17 && !runtime_ready);
    assert(!runtime_config.operating_zero_valid && !servo_residual_log);
    assert(servo_pair.log.trip.magic==PAIR_TRIP_MAGIC && servo_pair.log.trip.index==2);
    assert(servo_pair.log.trip.stage==MOTION_BOARD_ZERO_CAPTURE);
    if(i==8)assert(servo_pair.log.trip.flags==(PAIR_MISSING|PAIR_REFERENCED));
    else {
      assert(servo_pair.log.trip.flags==PAIR_REFERENCED);
      assert((int)servo_pair.log.trip.raw[i-1]-servo_pair.log.trip.zero[i-1]==injected_offset);
    }
  }
  for(unsigned i=1;i<=7;i++){
    if(i>1 && i<5)continue;
    fixture();supply_input_raw=dma_input_raw=1160U;
    enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
    for(unsigned j=0;j<SYNC_COUNT;j++){
      if(j==SYNC_COUNT-SYNC_CHECK){injected_rank=i;injected_offset=10;}
      frame(50U);
    }
    MotionBoard_Poll(&watchdog,ticks);
    assert(isolated() && motion_board_report.fault==8 && !runtime_ready);
    assert(!runtime_config.operating_zero_valid && !servo_residual_log);
  }
  fixture();supply_input_raw=dma_input_raw=1160U;enter_neutral();
  for(unsigned i=0;i<3;i++)calibration_raw[i]=2068U;
  frame(50U);
  assert(isolated() && motion_board_report.fault==17 && !runtime_ready);
  assert(servo_pair.log.trip.magic==PAIR_TRIP_MAGIC && servo_pair.log.trip.index==1);
  assert(servo_pair.log.trip.flags==PAIR_REFERENCED && servo_neutral_detail[0]==16);
  assert(servo_neutral_detail[5]>30 && servo_zero_trip[3]==1);
  fixture();supply_input_raw=dma_input_raw=1160U;enter_neutral();
  frame(50U);motion_upload.commit=MOTION_STOP;frame(50U);
  assert(isolated() && motion_zero_report.result==MOTION_STOP && !runtime_ready);
  fixture();supply_input_raw=dma_input_raw=1160U;enter_neutral();
  for(unsigned j=0;j<SYNC_COUNT;j++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(isolated() && motion_board_report.state==MOTION_BOARD_STOPPED && !runtime_ready);
}
#endif

int main(void)
{
#ifdef FOCD_SERVO_PAIRED_ADC
  test_pair_guards();
#endif
  fixture();
  supply_input_raw=dma_input_raw=1160U;
  /* Inject distinct rank values to catch a permutation in the UVW path. */
  calibration_raw[0]=2051U;calibration_raw[1]=2048U;calibration_raw[2]=2045U;
  enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  assert(ADC2->SMPR2==72U*ADC_SAMPLETIME_7CYCLES_5);
  assert((ADC1->SMPR2&511U)==0 && (ADC1->JSQR>>15)==(3U<<5));
  assert((DMA1_Channel1->CCR&DMA_CCR_PSIZE)==DMA_CCR_PSIZE_0);
  assert(ADC2->JSQR==SECOND_JSQR && (ADC2->CR2&ADC_CR2_JEXTTRIG));
  for(unsigned k=0;k<3;k++) {
    assert(((ADC1->JSQR>>(5U*k))&31U)==k);
    assert(((ADC2->JSQR>>(5U*(k+1)))&31U)==(k+2U)%3U);
  }
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE && running_highz());
  assert(correction[0]==-2 && correction[1]==1 && correction[2]==-3);
  assert(correction[3]==4);
  uint16_t u=2051;
  assert(combine_u(&u,2153,2047) && u==2051);
  assert(combine_u(&u,2053,1947) && u==2051);
  u=2151;
  assert(combine_u(&u,2053,2047) && u==2051);
  assert(!combine_u(&u,2053,0) && !combine_u(&u,4095,2047));
  for(unsigned k=0;k<3;k++) {
    uint16_t a=calibration_raw[k],b=a-correction[k];
    assert(runtime_config.operating_zero[k]==a);
    uint16_t v=a+15;
    assert(combine_phase(&v,b-15,k) && v==a);
    for(unsigned x=0;x<=4095U;x++) {
      MiniAdcPrepared p=neutral_adc;
      uint16_t counts[4]={x,2048,2048,1160};
      MiniAdcSample sample;
      int limit=runtime_config.foc.max_current_ma;
      p.zero[0]=a;
      v=x;
      bool valid=MiniAdc_ConvertPrepared(&p,counts,&sample)==MINI_ADC_OK;
      assert(combine_phase(&v,b,k)==(valid && sample.ma[0]>=-limit && sample.ma[0]<=limit));
      if(k==0){
        v=x;
        assert(combine_u(&v,b,a-4U)==(valid && sample.ma[0]>=-limit && sample.ma[0]<=limit));
      }
      p.zero[0]=b;
      v=a;
      valid=MiniAdc_ConvertPrepared(&p,counts,&sample)==MINI_ADC_OK;
      assert(combine_phase(&v,x,k)==(valid && sample.ma[0]>=-limit && sample.ma[0]<=limit));
      if(k==0){
        v=a;
        assert(combine_u(&v,x,a-4U)==(valid && sample.ma[0]>=-limit && sample.ma[0]<=limit));
        p.zero[0]=a-4U;
        valid=MiniAdc_ConvertPrepared(&p,counts,&sample)==MINI_ADC_OK;
        assert(combine_u(&v,b,x)==(valid && sample.ma[0]>=-limit && sample.ma[0]<=limit));
      }
    }
  }
  uint16_t raw[3]={2051,2048,2045};
  ADC2->SR=ADC_SR_JEOC;
  assert(read_pair(raw) && !read_pair(raw));
  TIM2->CNT=65500U;tim2_high=0;
  last_capture_us=last_bus_us=last_main_us=65500U;
#ifdef FOCD_SERVO_PAIRED_ADC
  /* The servo fixture polls the watchdog in main. Move its clock origin
   * with the synthetic TIM2 wrap instead of simulating a lost heartbeat. */
  MotionGuard_Init(&guard,65500U,ticks,motion_board_report.frames);
#endif
  TIM2->CCR1=(uint16_t)(65500U+200U);
#ifdef FOCD_SERVO_PAIRED_ADC
  const unsigned carry_frame=19;
#else
  const unsigned carry_frame=13;
#endif
  for(unsigned n=1;n<=carry_frame;n++) {
    frame(50U);
    if(n==8) {
#ifdef FOCD_SERVO_PAIRED_ADC
      assert(bus_pending && !(DMA1_Channel1->CCR&DMA_CCR_TCIE));
      MotionBoard_Poll(&watchdog,ticks);
#else
      assert(bus_pending && (DMA1_Channel1->CCR&DMA_CCR_TCIE));
      DMA1_Channel1_IRQHandler();
#endif
      assert(!bus_pending && last_bus_us==65500U+7U*50U);
    }
    assert(motion_board_report.state==MOTION_BOARD_ACTIVE);
    assert(last_capture_us==65500U+50U*n && timer_us()==last_capture_us);
    assert(tim2_high==(n<carry_frame?0U:65536U));
  }
  ADC2->JSQR^=1U;
  assert(!sampling_health(MOTION_BOARD_ACTIVE));
#ifdef FOCD_SERVO_PAIRED_ADC
  ADC2->JSQR^=1U;
  /* The active event ring survives the terminal capture and a later IRQ. */
  servo_pair.log.ranks[0][0]=1234;
  injected_rank=8;
  frame(50U);
  assert(isolated() && motion_board_report.fault==17 && servo_pair.log.trip.magic==PAIR_TRIP_MAGIC);
  assert(servo_pair.log.trip.stage==MOTION_BOARD_ACTIVE && servo_pair.log.trip.index==carry_frame+1);
  assert(servo_pair.log.trip.flags&PAIR_MISSING);
  MotionBoard_FaultIRQ();
  assert(servo_pair.log.ranks[0][0]==1234 && servo_pair.log.trip.index==carry_frame+1);

  /* A consecutive residual trip is reported after the endpoint has
   * stopped. Use its real sequence number, not the next ADC IRQ index. */
  fixture();supply_input_raw=dma_input_raw=1160U;
  enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  for(unsigned n=0;n<SYNC_COUNT;n++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(runtime_ready && motion_board_report.state==MOTION_BOARD_ACTIVE);
  motion_adc_trip=(MotionAdcTrip){.magic=0x4d415452U,.seq=126794U,.raw={2181,2076,2053,1099}};
  ADC2->SR=ADC_SR_JEOC;
  set_fault(13U);
  assert(isolated() && servo_pair.log.trip.index==126794 && servo_pair.log.trip.bus==1099);
  assert(servo_pair.log.trip.flags==(PAIR_LATE|PAIR_REFERENCED));
#endif
  return 0;
}
