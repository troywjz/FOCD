#undef NDEBUG
#include <assert.h>
#include <string.h>
#include "servo_zero.h"

static SyncSamples samples;
static ServoZero compact;
static uint32_t seed=731U;
static uint32_t random_word(void)
{
  seed=seed*1664525U+1013904223U;
  return seed;
}

static SyncState compare(void)
{
  SyncStats expected,actual;
  SyncState state=CurrentStats_Analyze(&samples,&expected);
  ServoZero_Begin(&compact);
  for(unsigned i=0;i<SYNC_COUNT;i++)
    ServoZero_Push(&compact,i,samples.uvw[i],samples.time_us[i],samples.timer[i]);
  assert(ServoZero_Finish(&compact,&actual)==state);
  assert(!memcmp(&actual,&expected,sizeof actual));
  if(state==SYNC_PASS)
    for(unsigned i=0;i<SYNC_CHECK;i++)for(unsigned k=0;k<3;k++)
      assert(ServoZero_Check(&compact,i,k)==samples.uvw[SYNC_DISCARD+SYNC_CAL+i][k]);
  return state;
}

int main(void)
{
  for(unsigned i=0;i<SYNC_COUNT;i++){
    samples.timer[i]=0x8000U|1200U;
    samples.time_us[i]=(uint16_t)(65000U+i*50U);
  }
  /* Exercise every possible byte boundary of a valid 48-code window. */
  for(unsigned lo=1920;lo<=2176;lo++){
    for(unsigned i=0;i<SYNC_COUNT;i++)for(unsigned k=0;k<3;k++)
      samples.uvw[i][k]=i<SYNC_DISCARD?0U:lo;
    samples.uvw[SYNC_COUNT-1U][0]=lo+48;
    assert(compare()==SYNC_PASS);
    samples.uvw[SYNC_COUNT-1U][0]=lo+49;
    assert(compare()==SYNC_UNSTABLE);
  }
  for(int drift=-9;drift<=9;drift++){
    for(unsigned i=0;i<SYNC_COUNT;i++)for(unsigned k=0;k<3;k++)
      samples.uvw[i][k]=2048+(i>=SYNC_DISCARD+SYNC_CAL?drift:0);
    assert(compare()==(drift>=-8 && drift<=8?SYNC_PASS:SYNC_BIAS));
  }
  for(unsigned trial=0;trial<2000;trial++){
    unsigned offset=random_word()&65535U;
    for(unsigned i=0;i<SYNC_COUNT;i++){
      samples.time_us[i]=(uint16_t)(offset+i*50U);
      samples.timer[i]=0x8000U|(1100U+random_word()%201U);
      for(unsigned k=0;k<3;k++)samples.uvw[i][k]=2048+(int)(random_word()%49)-24;
    }
    unsigned j=random_word()%SYNC_COUNT;
    switch(trial%8){
      case 0:samples.timer[j]&=0x7fffU;break;
      case 1:samples.time_us[j]+=5;break;
      case 2:samples.uvw[j][2]=4095;break;
      case 3:samples.uvw[j][1]=0;break;
      case 4:samples.timer[j]=0xffffU;break;
      case 5:samples.uvw[j][0]=2300;break;
    }
    compare();
  }
  return 0;
}
