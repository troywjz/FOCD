#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "mini_adc.h"

static MiniAdcConfig config(void)
{
  return (MiniAdcConfig){
      .vdda_mv = 3300U,
      .gain_mv_per_a = 150U,
      .zero = {2048U, 2048U, 2048U},
      .polarity = 1,
  };
}

static void nominal_and_polarity(void)
{
  MiniAdcConfig c = config();
  MiniAdcSample s = {.ma = {7, 8, 9}, .bus_mv = 10U};
  const uint16_t counts[4] = {2048U, 2049U, 1048U, 1145U};
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_OK);
  assert(s.ma[0] == 0 && s.ma[1] == 5 && s.ma[2] == -5372);
  assert(s.bus_mv == 11995U);

  c.polarity = -1;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_OK);
  assert(s.ma[1] == -5 && s.ma[2] == 5372);
}

static void gain_and_boundary(void)
{
  MiniAdcConfig c = config();
  uint16_t counts[4] = {4094U, 2U, 2048U, 2048U};
  MiniAdcSample s = {0};
  const uint16_t gains[] = {150U, 300U, 600U, 1200U};
  const int32_t full_scale_ma[] = {10992, 5496, 2748, 1374};
  for (unsigned i = 0U; i < 4U; ++i)
  {
    c.gain_mv_per_a = gains[i];
    assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_OK);
    assert(s.ma[0] == full_scale_ma[i]);
    assert(s.ma[1] == -full_scale_ma[i]);
  }
  c.gain_mv_per_a = 150U;
  counts[0] = 4095U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CLIPPED && s.ma[0] == 0);
  counts[0] = 1U;
  counts[3] = 0U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CLIPPED && s.bus_mv == 0U);
}

static void calibrate(void)
{
  MiniAdcConfig c = config();
  uint16_t samples[16][3];
  for (unsigned i = 0; i < 16; ++i)
    for (unsigned k = 0; k < 3; ++k) samples[i][k] = 2048 + k + (i & 1U);
  assert(MiniAdc_Zero(&c, samples, 15, 1) == MINI_ADC_INVALID);
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_OK);
  assert(c.zero[0] == 2049 && c.zero[1] == 2050 && c.zero[2] == 2051);
  samples[15][2] += 10U;
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_UNSTABLE);
  assert(!c.zero[0] && !c.zero[1] && !c.zero[2]);
  samples[15][2] = 0;
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_CLIPPED);
  for (unsigned i = 0; i < 16; ++i) samples[i][2] = 10;
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_CONFIG);
}

static void invalid_clears_output(void)
{
  MiniAdcConfig c = config();
  uint16_t counts[4] = {2048U, 2048U, 2048U, 2048U};
  MiniAdcSample s = {.ma = {11, 12, 13}, .bus_mv = 14U};
  assert(MiniAdc_Convert(NULL, counts, &s) == MINI_ADC_INVALID);
  assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
  s = (MiniAdcSample){.ma = {1, 2, 3}, .bus_mv = 4U};
  assert(MiniAdc_Convert(&c, NULL, &s) == MINI_ADC_INVALID);
  assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
  assert(MiniAdc_Convert(&c, counts, NULL) == MINI_ADC_INVALID);

  const int8_t bad_polarities[] = {0, 2, -2};
  for (unsigned i = 0U; i < 3U; ++i)
  {
    c.polarity = bad_polarities[i];
    s = (MiniAdcSample){.ma = {1, 2, 3}, .bus_mv = 4U};
    assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
    assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
  }
  c = config();
  c.gain_mv_per_a = 151U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
  c = config();
  c.zero[1] = 4096U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
  c = config();
  c.vdda_mv = 0U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
  c = config();
  counts[2] = 4096U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_COUNT_RANGE);
  assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
}

static MiniAdcSample reference(const MiniAdcConfig *c,const uint16_t x[4])
{
  MiniAdcSample out={0};
  for(unsigned i=0;i<3;i++)
  {
    int32_t delta=(int32_t)x[i]-(int32_t)c->zero[i];
    uint64_t mag=(uint64_t)(delta<0?-delta:delta);
    uint64_t den=819ULL*c->gain_mv_per_a;
    int32_t ma=(int32_t)((mag*c->vdda_mv*200ULL+den/2U)/den);
    out.ma[i]=(delta<0?-ma:ma)*c->polarity;
  }
  uint64_t bus=(uint64_t)x[3]*c->vdda_mv*13ULL;
  out.bus_mv=(uint32_t)((bus+2047U)/4095U);
  return out;
}
static void prepared_matches_reference_exhaustively(void)
{
  const uint16_t gains[]={150,300,600,1200},vddas[]={2400,3600};
  const int8_t polarities[]={-1,1};
  for(unsigned gi=0;gi<4;gi++)for(unsigned vi=0;vi<2;vi++)
    for(unsigned pi=0;pi<2;pi++)
    {
      MiniAdcConfig c={.vdda_mv=vddas[vi],.gain_mv_per_a=gains[gi],
        .zero={1024,2048,3072},.polarity=polarities[pi]};
      MiniAdcPrepared p;assert(MiniAdc_Prepare(&c,&p)==MINI_ADC_OK);
      assert(p.valid==1U);
      for(unsigned channel=0;channel<4;channel++)for(uint16_t value=1;value<4095;value++)
      {
        uint16_t x[4]={2048,2048,2048,2048};
        x[0]=c.zero[0];x[1]=c.zero[1];x[2]=c.zero[2];x[channel]=value;
        MiniAdcSample got={0};assert(MiniAdc_ConvertPrepared(&p,x,&got)==MINI_ADC_OK);
        MiniAdcSample expected=reference(&c,x);
        assert(got.ma[0]==expected.ma[0]&&got.ma[1]==expected.ma[1]&&
               got.ma[2]==expected.ma[2]&&got.bus_mv==expected.bus_mv);
      }
    }
}
static void prepared_rejects_bad_config_and_counts(void)
{
  MiniAdcConfig c=config();MiniAdcPrepared p;uint16_t x[4]={2048,2048,2048,2048};
  assert(MiniAdc_Prepare(NULL,&p)==MINI_ADC_INVALID&&!p.valid);
  assert(MiniAdc_Prepare(&c,NULL)==MINI_ADC_INVALID);
  const MiniAdcConfig bad[]={
    {.vdda_mv=2399,.gain_mv_per_a=150,.zero={2048,2048,2048},.polarity=1},
    {.vdda_mv=3601,.gain_mv_per_a=150,.zero={2048,2048,2048},.polarity=1},
    {.vdda_mv=3300,.gain_mv_per_a=151,.zero={2048,2048,2048},.polarity=1},
    {.vdda_mv=3300,.gain_mv_per_a=150,.zero={2048,2048,2048},.polarity=0},
    {.vdda_mv=3300,.gain_mv_per_a=150,.zero={1023,2048,2048},.polarity=1},
    {.vdda_mv=3300,.gain_mv_per_a=150,.zero={2048,3073,2048},.polarity=1},
  };
  for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);i++)
  {p=(MiniAdcPrepared){.valid=1};assert(MiniAdc_Prepare(&bad[i],&p)==MINI_ADC_CONFIG);
   assert(!p.valid&&!p.current_mult&&!p.current_den&&!p.bus_mult);}
  assert(MiniAdc_Prepare(&c,&p)==MINI_ADC_OK);
  MiniAdcSample out={.ma={1,2,3},.bus_mv=4};
  assert(MiniAdc_ConvertPrepared(NULL,x,&out)==MINI_ADC_INVALID);
  assert(out.ma[0]==0&&out.ma[1]==0&&out.ma[2]==0&&!out.bus_mv);
  assert(MiniAdc_ConvertPrepared(&p,NULL,&out)==MINI_ADC_INVALID);
  assert(out.ma[0]==0&&out.ma[1]==0&&out.ma[2]==0&&!out.bus_mv);
  for(unsigned channel=0;channel<4;channel++)
  {
    x[0]=x[1]=x[2]=x[3]=2048;x[channel]=0;out=(MiniAdcSample){.ma={1,2,3},.bus_mv=4};
    assert(MiniAdc_ConvertPrepared(&p,x,&out)==MINI_ADC_CLIPPED);
    assert(out.ma[0]==0&&out.ma[1]==0&&out.ma[2]==0&&!out.bus_mv);
    x[channel]=4095;assert(MiniAdc_ConvertPrepared(&p,x,&out)==MINI_ADC_CLIPPED);
    x[channel]=4096;assert(MiniAdc_ConvertPrepared(&p,x,&out)==MINI_ADC_COUNT_RANGE);
    assert(out.ma[0]==0&&out.ma[1]==0&&out.ma[2]==0&&!out.bus_mv);
  }
  p.valid=0;assert(MiniAdc_ConvertPrepared(&p,x,&out)==MINI_ADC_CONFIG);
}

int main(void)
{
  nominal_and_polarity();
  gain_and_boundary();
  calibrate();
  invalid_clears_output();
  prepared_matches_reference_exhaustively();
  prepared_rejects_bad_config_and_counts();
  puts("mini_adc tests passed");
  return 0;
}
