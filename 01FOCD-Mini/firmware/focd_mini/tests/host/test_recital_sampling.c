#define main unused_board_tests
#include "test_motion_board.c"
#undef main

int main(void)
{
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
  TIM2->CCR1=(uint16_t)(65500U+200U);
  for(unsigned n=1;n<=13;n++) {
    frame(50U);
    if(n==8) {
      assert(bus_pending && (DMA1_Channel1->CCR&DMA_CCR_TCIE));
      DMA1_Channel1_IRQHandler();
      assert(!bus_pending && last_bus_us==65500U+7U*50U);
    }
    assert(motion_board_report.state==MOTION_BOARD_ACTIVE);
    assert(last_capture_us==65500U+50U*n && timer_us()==last_capture_us);
    assert(tim2_high==(n<13?0U:65536U));
  }
  ADC2->JSQR^=1U;
  assert(!sampling_health(MOTION_BOARD_ACTIVE));
  return 0;
}
