#include "encoderless.h"
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
_Static_assert(sizeof(EncoderlessReport)==64,"report ABI is sixteen words");

static int model_mode;
static void sample_for(unsigned stage,unsigned tick,int32_t raw[3],const unsigned perm[3],int sign) {
  memset(raw,0,3*sizeof(*raw));
  if(tick<20||tick>=40)return;
  unsigned l=stage/2, s=(stage&1U)?-1:1;
  for(unsigned k=0;k<3;k++) { int amp=12; if(model_mode==1)amp=5; if(model_mode==4)amp=(l==1?60:20); if(model_mode==5)amp=80; int p=(k==l?amp:-amp/2); if(model_mode==1&&k!=l)p=-1; if(model_mode==2&&k!=l)p=3; if(model_mode==3&&k!=l)p=-1; raw[perm[k]]=s*sign*p; }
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
int main(void) {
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
  Encoderless_Stop(&e);assert(e.fault==ENCODERLESS_FAULT_CURRENT&&e.state==ENCODERLESS_FAULT);Encoderless_Init(&e);assert(Encoderless_StartProbe(&e,100));raw[0]=20;raw[1]=20;raw[2]=0;assert(!Encoderless_ProbeStep(&e,raw,&c)&&e.fault==ENCODERLESS_FAULT_CURRENT);
  Encoderless_Init(&e);unsigned p[3]={2,0,1};run_probe(&e,p,-1);
  assert(Encoderless_StartRotate(&e,2000,100,500));Encoderless_Stop(&e);assert(e.state==ENCODERLESS_QUALIFIED&&e.qualified);assert(Encoderless_StartRotate(&e,2000,100,600));uint32_t count=0;int peak=0;uint16_t last=0;uint32_t phase_at_ramp_end=0;
  while(e.state==ENCODERLESS_ROTATING){assert(Encoderless_RotateStep(&e,&c));if(c.id_ref_ma>peak)peak=c.id_ref_ma;if(count<5000)assert(c.phase==0);last=c.phase;if(count==9999U)phase_at_ramp_end=e.phase_accum;count++;}
  assert(count==12000&&peak==100&&c.done&&!c.active&&last==0&&e.state==ENCODERLESS_DONE);assert(phase_at_ramp_end==0x40000000U);
  assert(Encoderless_StartRotate(&e,-2000,1,3000));for(unsigned i=0;i<5010;i++)assert(Encoderless_RotateStep(&e,&c));assert(c.phase>65000U);
  volatile EncoderlessReport r={0};volatile int32_t m[18]={0};Encoderless_Publish(&e,&r,m);assert(r.magic==ENCODERLESS_REPORT_MAGIC&&r.generation==2&&r.abi==1);
  puts("encoderless probe and rotation state machine passed");
}















