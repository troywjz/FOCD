#include "encoderless.h"
#undef NDEBUG
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#endif
_Static_assert(sizeof(EncoderlessReport)==64,"report ABI is sixteen words");

static int model_mode;
static void sample_for(unsigned stage,unsigned tick,int32_t raw[3],const unsigned perm[3],int sign) {
  memset(raw,0,3*sizeof(*raw));
  if(tick<20||tick>=40)return;
  unsigned l=stage/2, s=(stage&1U)?-1:1;
  for(unsigned k=0;k<3;k++) { int amp=12; if(model_mode==1)amp=5; if(model_mode==4)amp=(l==1?60:20); if(model_mode==5)amp=80; int p=(k==l?amp:-amp/2); if(model_mode==1&&k!=l)p=-1; if(model_mode==2&&k!=l)p=3; if(model_mode==3&&k!=l)p=-1; raw[perm[k]]=s*sign*p; }
}
/* Independent copy of the pre-optimization evaluator, kept as the exact
 * behavior oracle for bounded and adversarial probe_sum inputs. */
static void reference_trip(Encoderless *e,EncoderlessFault f)
{
  if(e->fault==ENCODERLESS_FAULT_NONE)e->fault=f;
  e->state=ENCODERLESS_FAULT;e->qualified=false;
}
static bool reference_evaluate(Encoderless *e)
{
  int32_t delta[3][3],magnitude[3][3];int primary[3];int common=0;
  int32_t maxp=0,minp=INT_MAX;
  for(unsigned row=0;row<6;row++)for(unsigned ph=0;ph<3;ph++)
    e->matrix[row*3U+ph]=(int32_t)(e->probe_sum[row][ph]/20);
  for(unsigned l=0;l<3;l++)
  {
    int best=0,bestidx=-1;int32_t vals[3];
    for(unsigned p=0;p<3;p++)
    {
      int64_t d=((int64_t)e->matrix[(2*l)*3+p]-e->matrix[(2*l+1)*3+p])/2;
      if(d>INT32_MAX||d<INT32_MIN){reference_trip(e,ENCODERLESS_FAULT_BALANCE);return false;}
      delta[l][p]=(int32_t)d;magnitude[l][p]=(int32_t)(d<0?-d:d);vals[p]=(int32_t)d;
      if(magnitude[l][p]>best){best=magnitude[l][p];bestidx=(int)p;}
    }
    if(best<12){reference_trip(e,ENCODERLESS_FAULT_LOW_SIGNAL);return false;}
    for(unsigned p=0;p<3;p++)if((int)p!=bestidx)
    {
      int32_t lo=best/5,hi=(best*4)/5;
      if((int64_t)vals[p]*delta[l][bestidx]>=0){reference_trip(e,ENCODERLESS_FAULT_SIGN);return false;}
      if(magnitude[l][p]<lo||magnitude[l][p]>hi){reference_trip(e,ENCODERLESS_FAULT_BALANCE);return false;}
    }
    primary[l]=bestidx;int s=delta[l][bestidx]>0?1:-1;
    if(common&&common!=s){reference_trip(e,ENCODERLESS_FAULT_SIGN);return false;}common=s;
    if(best>maxp)maxp=best;
    if(best<minp)minp=best;
  }
  if(primary[0]==primary[1]||primary[0]==primary[2]||primary[1]==primary[2])
  {reference_trip(e,ENCODERLESS_FAULT_DUPLICATE);return false;}
  for(unsigned l=0;l<3;l++)
  {
    int64_t residual=(int64_t)delta[l][0]+delta[l][1]+delta[l][2];
    if(residual<0)residual=-residual;
    if(residual>30){reference_trip(e,ENCODERLESS_FAULT_BALANCE);return false;}
  }
  if((int64_t)maxp>2LL*minp){reference_trip(e,ENCODERLESS_FAULT_GAIN_SKEW);return false;}
  for(unsigned l=0;l<3;l++){e->order[l]=(uint8_t)primary[l];e->polarity[l]=(int8_t)common;}
  e->common_sign=(int8_t)common;e->primary_min_ma=minp;e->primary_max_ma=maxp;
  e->qualified=true;e->state=ENCODERLESS_QUALIFIED;return true;
}
static bool reference_final_step(Encoderless *e,EncoderlessCommand *o)
{
  static const uint16_t phase[6]={0U,32768U,21845U,54613U,43690U,10922U};
  memset(o,0,sizeof(*o));
  const uint32_t local=e->counter%240U;const unsigned stage=e->counter/240U;
  e->probe_stage=(uint8_t)stage;o->phase=phase[stage];o->voltage_mode=true;
  if(local<40U){o->active=true;o->vd_mv=e->probe_voltage_mv;
    if(local>=20U)for(unsigned p=0;p<3;p++)e->probe_sum[stage][p]+=0;}
  ++e->counter;
  if(e->counter>=ENCODERLESS_PROBE_TICKS)
  {e->probe_stage=6U;o->active=false;o->done=true;return reference_evaluate(e);}
  return true;
}
static uint32_t random_state=0x5a17c9e3U;
static uint32_t next_random(void)
{
  random_state^=random_state<<13U;random_state^=random_state>>17U;random_state^=random_state<<5U;
  return random_state;
}
static void compare_evaluate(const int32_t sums[6][3],EncoderlessFault expected)
{
  Encoderless actual,reference;EncoderlessCommand got,want;Encoderless_Init(&actual);
  actual.state=ENCODERLESS_PROBING;actual.counter=ENCODERLESS_PROBE_TICKS-1U;
  actual.probe_stage=5U;actual.probe_voltage_mv=137U;actual.peak_ma=91;
  actual.primary_min_ma=7;actual.primary_max_ma=22;actual.common_sign=-1;
  actual.order[0]=2U;actual.order[1]=0U;actual.order[2]=1U;
  actual.polarity[0]=1;actual.polarity[1]=-1;actual.polarity[2]=1;
  memcpy(actual.probe_sum,sums,sizeof actual.probe_sum);reference=actual;
  int32_t raw[3]={0,0,0};
  const bool got_ok=Encoderless_ProbeStep(&actual,raw,&got);
  const bool want_ok=reference_final_step(&reference,&want);
  if(want_ok) {
    const MiniAdcSample input={.ma={1,2,-3}};
    MiniAdcSample mapped;
    Encoderless_Map(&reference,&input,&mapped);
    reference.identity_map=memcmp(input.ma,mapped.ma,sizeof input.ma)==0;
  }
  assert(got_ok==want_ok);
  assert(memcmp(&actual,&reference,sizeof actual)==0);
  assert(memcmp(&got,&want,sizeof got)==0);
  if(expected!=ENCODERLESS_FAULT_NONE&&expected!=ENCODERLESS_FAULT_CANCELLED)
    assert(actual.fault==expected);
  else if(expected==ENCODERLESS_FAULT_NONE)
    assert(actual.qualified&&actual.state==ENCODERLESS_QUALIFIED);
}
static void set_delta(int32_t sums[6][3],unsigned l,unsigned p,int32_t d)
{
  sums[2U*l][p]=d*20;sums[2U*l+1U][p]=-d*20;
}
static void set_valid_matrix(int32_t sums[6][3],const unsigned order[3],
                             const int32_t primary[3],int sign)
{
  memset(sums,0,6U*3U*sizeof(int32_t));
  for(unsigned l=0;l<3;l++)for(unsigned p=0;p<3;p++)
    set_delta(sums,l,p,p==order[l]?sign*primary[l]:-sign*(primary[l]/2));
}
static void test_evaluate_32bit_reference(void)
{
  int32_t sums[6][3];const unsigned order[3]={0U,1U,2U};
  const int32_t equal[3]={12,12,12};
  set_valid_matrix(sums,order,equal,1);compare_evaluate(sums,ENCODERLESS_FAULT_NONE);
  set_valid_matrix(sums,order,equal,-1);compare_evaluate(sums,ENCODERLESS_FAULT_NONE);
  memset(sums,0,sizeof sums);compare_evaluate(sums,ENCODERLESS_FAULT_LOW_SIGNAL);
  set_valid_matrix(sums,order,equal,1);set_delta(sums,0U,1U,6);set_delta(sums,0U,2U,6);
  compare_evaluate(sums,ENCODERLESS_FAULT_SIGN);
  set_valid_matrix(sums,order,equal,1);set_delta(sums,0U,1U,-1);set_delta(sums,0U,2U,-1);
  compare_evaluate(sums,ENCODERLESS_FAULT_BALANCE);
  const unsigned duplicate[3]={0U,0U,0U};set_valid_matrix(sums,duplicate,equal,1);
  compare_evaluate(sums,ENCODERLESS_FAULT_DUPLICATE);
  const int32_t skew[3]={12,40,12};set_valid_matrix(sums,order,skew,1);
  compare_evaluate(sums,ENCODERLESS_FAULT_GAIN_SKEW);

  /* Reach the later residual/gain operations at the maximum average size,
   * rather than allowing every extreme vector to fail the earlier sign gate. */
  const int32_t largest[3]={107374182,107374182,107374182};
  set_valid_matrix(sums,order,largest,1);compare_evaluate(sums,ENCODERLESS_FAULT_NONE);
  set_valid_matrix(sums,order,largest,-1);compare_evaluate(sums,ENCODERLESS_FAULT_NONE);
  const int32_t extreme_skew[3]={12,107374182,12};
  set_valid_matrix(sums,order,extreme_skew,1);compare_evaluate(sums,ENCODERLESS_FAULT_GAIN_SKEW);
  set_valid_matrix(sums,order,largest,1);
  set_delta(sums,0U,1U,-26843545);set_delta(sums,0U,2U,-26843545);
  compare_evaluate(sums,ENCODERLESS_FAULT_BALANCE);

  /* Integer extrema exercise the proof boundary without manufacturing an
   * impossible delta-range fault; the old evaluator remains the oracle. */
  memset(sums,0,sizeof sums);sums[0][0]=INT32_MAX;sums[1][0]=INT32_MIN;
  sums[2][1]=INT32_MIN;sums[3][1]=INT32_MAX;sums[4][2]=INT32_MAX;sums[5][2]=INT32_MIN;
  compare_evaluate(sums,ENCODERLESS_FAULT_SIGN);
  for(unsigned n=0;n<1024U;n++)
  {
    for(unsigned row=0;row<6U;row++)for(unsigned p=0;p<3U;p++)sums[row][p]=(int32_t)next_random();
    compare_evaluate(sums,ENCODERLESS_FAULT_CANCELLED);
  }
}
static void run_probe(Encoderless *e,const unsigned perm[3],int sign) {
  assert(Encoderless_StartProbe(e,150)); EncoderlessCommand c;
  for(unsigned n=0;n<ENCODERLESS_PROBE_TICKS;n++) {
    int32_t raw[3];sample_for(n/240,n%240,raw,perm,sign);
    bool ok=Encoderless_ProbeStep(e,raw,&c);
    if(n+1<ENCODERLESS_PROBE_TICKS)assert(ok);
  }
  assert(e->qualified&&e->state==ENCODERLESS_QUALIFIED&&c.done&&!c.active);
  for(unsigned l=0;l<3;l++){assert(e->order[l]==perm[l]);assert(e->polarity[l]==sign);}
}
static void expect_probe_fault(EncoderlessFault want) {
  Encoderless e;Encoderless_Init(&e);EncoderlessCommand c;unsigned p[3]={0,1,2};model_mode=(want==ENCODERLESS_FAULT_LOW_SIGNAL)?1:(want==ENCODERLESS_FAULT_SIGN)?2:(want==ENCODERLESS_FAULT_BALANCE)?3:(want==ENCODERLESS_FAULT_GAIN_SKEW)?4:0;assert(Encoderless_StartProbe(&e,120));
  for(unsigned n=0;n<ENCODERLESS_PROBE_TICKS;n++){int32_t raw[3];sample_for(n/240,n%240,raw,p,1);bool ok=Encoderless_ProbeStep(&e,raw,&c);if(n+1<ENCODERLESS_PROBE_TICKS){if(!ok){fprintf(stderr,"early fault wanted=%d got=%d tick=%u\\n",want,e.fault,n);assert(ok);}}else assert(!ok);}
  assert(e.fault==want&&!e.qualified);model_mode=0;
}
static void check_rotate_exact(Encoderless *e,int32_t mhz,uint32_t duration_ms) {
  const uint32_t total=duration_ms*20U,align=5000U,stop=2000U;
  const uint32_t ramp=e->soft_start && (mhz>500 || mhz< -500)?15000U:5000U;
  const uint32_t runend=total-stop;
  const uint64_t denominator=40000000ULL*ramp;
  const uint64_t mag=(uint64_t)(mhz<0?-(int64_t)mhz:mhz);
  uint32_t phase=e->phase_accum;uint64_t remainder=0;EncoderlessCommand c;
  assert(Encoderless_StartRotate(e,mhz,100U,duration_ms));
  for(uint32_t t=0;t<total;t++) {
    assert(Encoderless_RotateStep(e,&c));
    if(t+1U==total) {
      assert(c.done&&!c.active&&c.phase==0U&&c.id_ref_ma==0);
      continue;
    }
    uint16_t want_phase;
    uint32_t want_id;
    if(t<align) {
      want_phase=(uint16_t)(phase>>16);want_id=100U*t/align;
    } else {
      uint32_t elapsed=t-align;
      if(t<runend) {
        uint32_t factor=(elapsed<ramp)?(2U*elapsed+1U):(2U*ramp);
        uint64_t numerator=mag*4294967296ULL*factor+remainder;
        uint32_t delta=(uint32_t)(numerator/denominator);
        remainder=numerator%denominator;
        phase+=mhz<0?0U-delta:delta;
      }
      want_phase=(uint16_t)(phase>>16);
      want_id=t>=runend?100U*(total-t)/stop:100U;
    }
    assert(c.active&&!c.done&&c.phase==want_phase&&c.id_ref_ma==(int32_t)want_id);
    assert(e->phase_accum==phase);
  }
  assert(e->state==ENCODERLESS_DONE);
}
static void qualify_for_rotation(Encoderless *e)
{
  const unsigned p[3]={0U,1U,2U};Encoderless_Init(e);run_probe(e,p,1);
}
static void test_voltage_rotate(void)
{
  Encoderless e;EncoderlessCommand c;Encoderless_Init(&e);
  assert(!Encoderless_StartVoltageRotate(&e,1,100,500));
  assert(e.fault==ENCODERLESS_FAULT_CONFIG);
  const int32_t speeds[]={1,-1,2000,-2000};
  for(unsigned f=0;f<4;f++)for(unsigned edge=0;edge<2;edge++) {
    qualify_for_rotation(&e);const uint16_t mv=edge?ENCODERLESS_MAX_VOLTAGE_MV:100U;const uint32_t ms=edge?3000U:500U;
    Encoderless current=e,voltage=e;
    assert(Encoderless_StartRotate(&current,speeds[f],100U,ms));
    assert(Encoderless_StartVoltageRotate(&voltage,speeds[f],mv,ms));
    assert(voltage.voltage_rotate&&voltage.target_ma==0U&&voltage.probe_voltage_mv==mv);
    for(uint32_t t=0;t<ms*20U;t++) {
      assert(Encoderless_RotateStep(&current,&c));EncoderlessCommand v;
      assert(Encoderless_RotateStep(&voltage,&v));
      assert(v.phase==c.phase&&voltage.phase_accum==current.phase_accum);
      assert(v.voltage_mode&&c.voltage_mode==false&&v.id_ref_ma==0);
      if(t<5000U)assert(v.vd_mv==mv);
      else if(t<ms*20U-2000U)assert(v.vd_mv==mv);
      else if(t<ms*20U-1U)assert(v.vd_mv==(int32_t)((uint32_t)mv*(ms*20U-t)/2000U));
      else assert(v.done&&!v.active&&v.vd_mv==0);
    }
    assert(voltage.state==ENCODERLESS_DONE);
  }
  /* Each invalid request trips config before changing qualified state. */
  const int32_t bad_freq[]={0,2001,-2001};
  for(unsigned i=0;i<3;i++){qualify_for_rotation(&e);assert(!Encoderless_StartVoltageRotate(&e,bad_freq[i],100,500));assert(e.fault==ENCODERLESS_FAULT_CONFIG);}
  const uint16_t bad_mv[]={99U,ENCODERLESS_MAX_VOLTAGE_MV+1U};
  for(unsigned i=0;i<2;i++){qualify_for_rotation(&e);assert(!Encoderless_StartVoltageRotate(&e,1,bad_mv[i],500));assert(e.fault==ENCODERLESS_FAULT_CONFIG);}
  const uint32_t bad_ms[]={499U,3001U};
  for(unsigned i=0;i<2;i++){qualify_for_rotation(&e);assert(!Encoderless_StartVoltageRotate(&e,1,100,bad_ms[i]));assert(e.fault==ENCODERLESS_FAULT_CONFIG);}
  /* Switching modes clears the explicit voltage state and preserves old APIs. */
  qualify_for_rotation(&e);assert(Encoderless_StartVoltageRotate(&e,1,177,500));
  assert(Encoderless_StartRotate(&e,1,37,500));assert(!e.voltage_rotate&&e.probe_voltage_mv==177U&&e.target_ma==37U);
  assert(Encoderless_RotateStep(&e,&c)&&!c.voltage_mode&&c.id_ref_ma==0&&c.vd_mv==0);
  Encoderless_Stop(&e);assert(Encoderless_StartVoltageRotate(&e,-1,177,500));
  Encoderless_Stop(&e);assert(Encoderless_StartAlign(&e,0x4000U,25,500));
  assert(!e.voltage_rotate&&Encoderless_AlignStep(&e,&c)&&!c.voltage_mode&&c.vd_mv==0);
  Encoderless_Stop(&e);assert(Encoderless_StartProbe(&e,123U)&&!e.voltage_rotate);
  int32_t raw[3]={0};assert(Encoderless_ProbeStep(&e,raw,&c)&&c.voltage_mode&&c.vd_mv==123);
}
int main(void) {
#ifdef _WIN32
  SetErrorMode(SEM_FAILCRITICALERRORS|SEM_NOGPFAULTERRORBOX|SEM_NOOPENFILEERRORBOX);
#endif
  test_evaluate_32bit_reference();
  expect_probe_fault(ENCODERLESS_FAULT_LOW_SIGNAL);expect_probe_fault(ENCODERLESS_FAULT_SIGN);expect_probe_fault(ENCODERLESS_FAULT_BALANCE);expect_probe_fault(ENCODERLESS_FAULT_GAIN_SKEW);
  for(unsigned a=0;a<3;a++)for(unsigned b=0;b<3;b++)if(b!=a)for(unsigned c=0;c<3;c++)if(c!=a&&c!=b){
    unsigned p[3]={a,b,c}; Encoderless e;Encoderless_Init(&e);run_probe(&e,p,1);
    MiniAdcSample in={{11,22,33},12000},out;Encoderless_Map(&e,&in,&out);
    assert(out.ma[0]==in.ma[a]&&out.ma[1]==in.ma[b]&&out.ma[2]==in.ma[c]&&out.bus_mv==in.bus_mv);
    Encoderless_Init(&e);run_probe(&e,p,-1);int32_t before[3]={in.ma[0],in.ma[1],in.ma[2]};Encoderless_Map(&e,&in,&in);
    assert(in.ma[0]==-before[a]&&in.ma[1]==-before[b]&&in.ma[2]==-before[c]);
  }
  model_mode=5;for(unsigned a=0;a<3;a++)for(unsigned b=0;b<3;b++)if(b!=a)for(unsigned d=0;d<3;d++)if(d!=a&&d!=b){unsigned p[3]={a,b,d};Encoderless e;Encoderless_Init(&e);run_probe(&e,p,1);}model_mode=0;
  Encoderless e;Encoderless_Init(&e);EncoderlessCommand c;int32_t raw[3]={0};
  assert(Encoderless_StartProbe(&e,100));raw[0]=151;assert(!Encoderless_ProbeStep(&e,raw,&c));
  assert(e.fault==ENCODERLESS_FAULT_CURRENT); /* active current safety threshold */
  for(unsigned edge=0;edge<2;edge++) {
    Encoderless_Init(&e);assert(Encoderless_StartProbe(&e,100));
    raw[0]=edge?INT32_MAX:INT32_MIN;raw[1]=raw[2]=0;
    c=(EncoderlessCommand){.active=true,.vd_mv=123};
    assert(!Encoderless_ProbeStep(&e,raw,&c));
    assert(e.fault==ENCODERLESS_FAULT_CURRENT&&e.counter==0U);
    assert(!c.active&&!c.vd_mv&&!c.phase&&!c.id_ref_ma);
  }
  Encoderless_Stop(&e);assert(e.fault==ENCODERLESS_FAULT_CURRENT&&e.state==ENCODERLESS_FAULT);Encoderless_Init(&e);assert(Encoderless_StartProbe(&e,100));raw[0]=20;raw[1]=20;raw[2]=0;assert(!Encoderless_ProbeStep(&e,raw,&c)&&e.fault==ENCODERLESS_FAULT_CURRENT);
  Encoderless_Init(&e);unsigned p[3]={2,0,1};run_probe(&e,p,-1);
  assert(Encoderless_StartRotate(&e,2000,100,500));Encoderless_Stop(&e);assert(e.state==ENCODERLESS_QUALIFIED&&e.qualified);assert(Encoderless_StartRotate(&e,2000,100,600));uint32_t count=0;int peak=0;uint16_t last=0;uint32_t phase_at_ramp_end=0;
  while(e.state==ENCODERLESS_ROTATING){assert(Encoderless_RotateStep(&e,&c));if(c.id_ref_ma>peak)peak=c.id_ref_ma;if(count<5000)assert(c.phase==0);last=c.phase;if(count==9999U)phase_at_ramp_end=e.phase_accum;count++;}
  assert(count==12000&&peak==100&&c.done&&!c.active&&last==0&&e.state==ENCODERLESS_DONE);assert(phase_at_ramp_end==0x40000000U);
  uint16_t restart=(uint16_t)(e.phase_accum>>16);
  assert(Encoderless_StartRotate(&e,-2000,1,3000));for(unsigned i=0;i<5010;i++)assert(Encoderless_RotateStep(&e,&c));assert((uint16_t)(restart-c.phase)<100U);
  Encoderless_Init(&e);run_probe(&e,p,-1);
  const int32_t speeds[]={1,-1,17,-17,500,-500,1999,-1999,2000,-2000};
  const uint32_t durations[]={500U,1000U,3000U};
  for(unsigned f=0;f<sizeof(speeds)/sizeof(speeds[0]);f++)
    for(unsigned d=0;d<sizeof(durations)/sizeof(durations[0]);d++)
      check_rotate_exact(&e,speeds[f],durations[d]);
  test_voltage_rotate();
  qualify_for_rotation(&e);
  e.soft_start=true;
  check_rotate_exact(&e,2000,10000);
  check_rotate_exact(&e,-2000,10000);
  check_rotate_exact(&e,500,6000);
  check_rotate_exact(&e,-2000,500);
  qualify_for_rotation(&e);
  assert(Encoderless_StartAlign(&e,32768U,180U,500U));Encoderless_Stop(&e);
  assert(Encoderless_StartRotate(&e,2000,180U,30000U));
  for(unsigned t=0;t<600000U;t++)
  {
    assert(Encoderless_RotateStep(&e,&c));
    if(t<5000U)assert(c.phase==32768U);
    assert(c.id_ref_ma>=0&&c.id_ref_ma<=180);
  }
  assert(c.done&&!c.active&&e.state==ENCODERLESS_DONE);
  qualify_for_rotation(&e);assert(!Encoderless_StartRotate(&e,2000,181U,30000U));
  volatile EncoderlessReport r={0};volatile int32_t m[18]={0};Encoderless_Publish(&e,&r,m);assert(r.magic==ENCODERLESS_REPORT_MAGIC&&r.generation==2&&r.abi==1);
  puts("encoderless probe and rotation state machine passed");
}















