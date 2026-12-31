#include "mini_adc.h"
#include "mini_memory.h"
#include "motion_export.h"

#define MINI_ADC_MAX_COUNT 4095U
#define VBAT_DIVIDER 13U

static int gain_is_supported(uint16_t gain)
{
  return gain == 150U || gain == 300U || gain == 600U || gain == 1200U;
}

/* Board sanity gate around VREF/2, not a substitute for a verified zero-current state. */
static int zero_plausible(uint16_t value)
{
  return value >= 1024U && value <= 3072U;
}

MiniAdcResult MiniAdc_Zero(MiniAdcConfig *config, const uint16_t samples[][3],
                           uint32_t count, uint16_t max_span)
{
  if (!config) return MINI_ADC_INVALID;
  for (unsigned k = 0; k < 3; ++k) config->zero[k] = 0;
  if (!samples || count < 16 || count > 4096 || max_span >= MINI_ADC_MAX_COUNT)
    return MINI_ADC_INVALID;

  uint16_t zero[3];
  for (unsigned k = 0; k < 3; ++k)
  {
    uint32_t sum = 0;
    uint16_t lo = MINI_ADC_MAX_COUNT, hi = 0;
    for (uint32_t n = 0; n < count; ++n)
    {
      uint16_t x = samples[n][k];
      if (x > MINI_ADC_MAX_COUNT) return MINI_ADC_COUNT_RANGE;
      if (x == 0 || x == MINI_ADC_MAX_COUNT) return MINI_ADC_CLIPPED;
      if (x < lo) lo = x;
      if (x > hi) hi = x;
      sum += x;
    }
    if (hi - lo > max_span) return MINI_ADC_UNSTABLE;
    zero[k] = (uint16_t)((sum + count / 2U) / count);
    if (!zero_plausible(zero[k])) return MINI_ADC_CONFIG;
  }
  for (unsigned k = 0; k < 3; ++k) config->zero[k] = zero[k];
  return MINI_ADC_OK;
}

MiniAdcResult MiniAdc_Convert(const MiniAdcConfig *config,
                              const uint16_t counts[4], MiniAdcSample *out)
{
  if (!out) return MINI_ADC_INVALID;
  MiniMemory_Clear(out,sizeof(*out));
  if (!config || !counts) return MINI_ADC_INVALID;

  if (config->vdda_mv < 2400U || config->vdda_mv > 3600U ||
      !gain_is_supported(config->gain_mv_per_a) ||
      (config->polarity != 1 && config->polarity != -1))
  {
    return MINI_ADC_CONFIG;
  }
  for (unsigned i = 0U; i < 3U; ++i)
  {
    if (!zero_plausible(config->zero[i])) return MINI_ADC_CONFIG;
  }
  for (unsigned i = 0U; i < 4U; ++i)
  {
    if (counts[i] > MINI_ADC_MAX_COUNT) return MINI_ADC_COUNT_RANGE;
    if (counts[i] == 0 || counts[i] == MINI_ADC_MAX_COUNT) return MINI_ADC_CLIPPED;
  }

  /* SOx 直连，只有 VBAT 使用 13 倍分压。1000/4095 = 200/819 fits uint32_t. */
  const uint32_t current_den = 819U * config->gain_mv_per_a;
  for (unsigned i = 0U; i < 3U; ++i)
  {
    const int32_t delta = (int32_t)counts[i] - (int32_t)config->zero[i];
    const uint32_t magnitude = (uint32_t)(delta < 0 ? -delta : delta);
    const uint32_t num = magnitude * config->vdda_mv * 200U;
    const int32_t ma = (int32_t)((num + current_den / 2U) / current_den);
    out->ma[i] = (delta < 0 ? -ma : ma) * config->polarity;
  }

  /* Divider ratio is 13:1 per board schematic; use nearest millivolt. */
  const uint32_t bus_num = (uint32_t)counts[3] * config->vdda_mv * VBAT_DIVIDER;
  out->bus_mv = (bus_num + MINI_ADC_MAX_COUNT / 2U) / MINI_ADC_MAX_COUNT;
  return MINI_ADC_OK;
}

MiniAdcResult MiniAdc_Prepare(const MiniAdcConfig *config,MiniAdcPrepared *prepared)
{
  if(!prepared)return MINI_ADC_INVALID;
  MiniMemory_Clear(prepared,sizeof(*prepared));
  if(!config)return MINI_ADC_INVALID;
  if(config->vdda_mv<2400U||config->vdda_mv>3600U||
     !gain_is_supported(config->gain_mv_per_a)||
     (config->polarity!=1&&config->polarity!=-1))return MINI_ADC_CONFIG;
  for(unsigned i=0;i<3U;i++)if(!zero_plausible(config->zero[i]))return MINI_ADC_CONFIG;
  prepared->zero[0]=config->zero[0];prepared->zero[1]=config->zero[1];prepared->zero[2]=config->zero[2];
  prepared->polarity=config->polarity;
  const uint32_t numerator_scale=config->gain_mv_per_a==150U?20U:
      config->gain_mv_per_a==300U?10U:5U;
  prepared->current_mult=(uint32_t)config->vdda_mv*numerator_scale;
  prepared->current_den=config->gain_mv_per_a==1200U?24570U:12285U;
  prepared->bus_mult=(uint32_t)config->vdda_mv*VBAT_DIVIDER;
  prepared->valid=1U;
  return MINI_ADC_OK;
}

#if defined(FOCD_MOTION_CONTROL_DIVIDER) && FOCD_MOTION_CONTROL_DIVIDER == 2 && !defined(FOCD_MOTION_SERVO)
/* Interleaved current control admits ADC guards every 50 us. Avoid Flash
 * wait states on this shared acquisition path without changing its math. */
#if defined(FOCD_MOTION_RAM) && (defined(__arm__) || defined(__thumb__))
__attribute__((section(".RamFunc")))
#endif
#endif
MiniAdcResult MiniAdc_ConvertPrepared(const MiniAdcPrepared *prepared,
                                      const uint16_t counts[4],MiniAdcSample *out)
{
  if(!out)return MINI_ADC_INVALID;
  if(!prepared||!counts){MiniMemory_Clear(out,sizeof(*out));return MINI_ADC_INVALID;}
  if(prepared->valid!=1U){MiniMemory_Clear(out,sizeof(*out));return MINI_ADC_CONFIG;}
  for(unsigned i=0;i<4U;i++)
  {
    if(counts[i]>MINI_ADC_MAX_COUNT){MiniMemory_Clear(out,sizeof(*out));return MINI_ADC_COUNT_RANGE;}
    if(counts[i]==0U||counts[i]==MINI_ADC_MAX_COUNT){MiniMemory_Clear(out,sizeof(*out));return MINI_ADC_CLIPPED;}
  }
  for(unsigned i=0;i<3U;i++)
  {
    const int32_t delta=(int32_t)counts[i]-(int32_t)prepared->zero[i];
    const int32_t numerator=delta*(int32_t)prepared->current_mult;
    const int32_t bias=numerator<0?-(int32_t)(prepared->current_den/2U):
                                      (int32_t)(prepared->current_den/2U);
    out->ma[i]=((numerator+bias)/(int32_t)prepared->current_den)*prepared->polarity;
  }
  const uint32_t bus_num=(uint32_t)counts[3]*prepared->bus_mult;
  out->bus_mv=(bus_num+MINI_ADC_MAX_COUNT/2U)/MINI_ADC_MAX_COUNT;
  return MINI_ADC_OK;
}
