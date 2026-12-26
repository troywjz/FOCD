#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "model_config.h"
#include "mini_spi.h"
#include "mini_tone.h"
#include "rl_plant.h"

/* Synthetic 3-wire, star-connected RL load at standstill. Independent floating
 * point model; no back EMF, switching ripple, dead time, torque or acoustics. */
static const double r_ohm = 0.8, l_h = 0.0004;
static const uint16_t bias[3] = {2046, 2051, 2049};
static const uint8_t encoder[3] = {0x48, 0xD0, 0x12}; /* D=0x1234, Mg=0, CRC=0x12 */

typedef struct {
  MiniFoc ctl;
  MiniAdcConfig adc;
  uint32_t tick;
  RlPlant plant;
} Fixture;

static Fixture setup(void)
{
  Fixture f = {.adc = {.vdda_mv = 3300, .gain_mv_per_a = 300, .polarity = 1}};
  assert(RlPlant_Init(&f.plant, r_ohm, l_h, TEST_BUS_MV));
  uint16_t zero[32][3];
  for (unsigned i = 0; i < 32; ++i)
    for (unsigned k = 0; k < 3; ++k)
      zero[i][k] = bias[k] + ((i & 1U) ? 1 : -1);
  assert(MiniAdc_Zero(&f.adc, zero, 32, 2) == MINI_ADC_OK);
  assert(MiniFoc_Init(&f.ctl, &model_config) == MINI_FOC_OK);
  return f;
}

static MiniFocOutput step(Fixture *f, int32_t d, int32_t q)
{
  /* Synthesize the ADC pins, including the VBAT resistor divider and quantization. */
  uint16_t raw[4];
  assert(RlPlant_Sample(&f->plant, raw));
  MiniFocInput in = {.seq = f->tick++, .id_ref_ma = d, .iq_ref_ma = q};
  Mt6701Sample enc;
  in.valid = Mt6701_Decode(encoder, &enc) == MINI_SPI_OK &&
             MiniAdc_Convert(&f->adc, raw, &in.adc) == MINI_ADC_OK;
  in.angle_count = enc.angle;
  MiniFocOutput out;
  assert(MiniFoc_Step(&f->ctl, &in, &out) == MINI_FOC_OK);
  assert(out.ccr[0] <= 1200 && out.ccr[1] <= 1200 && out.ccr[2] <= 1200);
  assert(RlPlant_Advance(&f->plant, out.ccr));
  return out;
}

static void current_steps(FILE *trace)
{
  Fixture f = setup();
  const int refs[] = {0, 500, -500, 0};
  double peak = 0, worst = 0;
  int clipped = 0;
  for (int n = 0; n < 800; ++n)
  {
    int ref = refs[n/200];
    MiniFocOutput out = step(&f, 0, ref);
    if (out.saturated)
    {
      printf("Transient clamp at tick %d: vd=%ld vq=%ld mV\n", n, (long)out.vd_mv, (long)out.vq_mv);
      ++clipped;
      assert(n >= 400 && n < 405);
    }
    if (abs(out.iq_ma) > peak) peak = abs(out.iq_ma);
    if (n%200 >= 100)
    {
      double err = abs(out.iq_ma-ref);
      if (err > worst) worst = err;
      assert(abs(out.id_ma) < 8);
    }
    if (trace) fprintf(trace, "step,%d,0,%d,%ld,%ld,%u,%u,%u\n", n, ref,
                       (long)out.id_ma, (long)out.iq_ma, out.ccr[0], out.ccr[1], out.ccr[2]);
  }
  printf("Iq steps 0/+500/-500/0 mA: peak %.1f mA, worst late error %.1f mA\n", peak, worst);
  assert(clipped <= 3 && peak < 650 && worst < 8);
}

static void tone_test(unsigned hz, FILE *trace)
{
  Fixture f = setup();
  MiniTone tone;
  assert(MiniTone_Start(&tone, hz * 1000U, 1000, 300));
  double sn = 0, cs = 0, q2 = 0;
  unsigned count = 0, rises = 0;
  int32_t prev = 0;
  for (unsigned n = 0; n < MINI_FOC_HZ + 200; ++n)
  {
    const int32_t ref = MiniTone_Next(&tone);
    MiniFocOutput out = step(&f, ref, 0);
    assert(!out.saturated);
    /* Each independent stimulus has an integer cycle count in the 0.9 s window. */
    if (n >= 1000 && n < 19000)
    {
      double phase = TEST_TAU * hz * n / MINI_FOC_HZ;
      sn += out.id_ma * sin(phase);
      cs += out.id_ma * cos(phase);
      q2 += out.iq_ma * out.iq_ma;
      if (prev <= 0 && out.id_ma > 0) rises++;
      ++count;
    }
    prev = out.id_ma;
    if (trace) fprintf(trace, "tone,%u,%ld,0,%ld,%ld,%u,%u,%u\n", n, (long)ref,
                       (long)out.id_ma, (long)out.iq_ma, out.ccr[0], out.ccr[1], out.ccr[2]);
  }
  double peak = 2.0*hypot(sn, cs)/count;
  double rms = sqrt(q2/count);
  printf("%u Hz Id: %.2f Hz crossings, %.2f mA fundamental peak, %.2f deg phase, "
         "Iq RMS %.2f mA, tail %ld mA\n", hz, (double)rises*MINI_FOC_HZ/count, peak,
         atan2(cs,sn)*360/TEST_TAU, rms, (long)prev);
  assert(rises == hz*9U/10U && rms < 5 && abs(prev) < 8);
  if (hz <= 440U) assert(peak > 270 && peak < 330);
  else assert(peak > 30 && peak < 360);
}

int main(int argc, char **argv)
{
  FILE *trace = NULL;
  if (argc == 2)
  {
    trace = fopen(argv[1], "w");
    assert(trace);
    fputs("scenario,tick,id_ref_ma,iq_ref_ma,id_ma,iq_ma,u_ticks,v_ticks,w_ticks\n", trace);
  }
  current_steps(trace);
  const unsigned sweep[] = {110, 220, 440, 880, 1760, 3520};
  for (unsigned i = 0; i < sizeof sweep / sizeof sweep[0]; ++i)
    tone_test(sweep[i], sweep[i] == 440 ? trace : NULL);
  if (trace) assert(fclose(trace) == 0);
}
