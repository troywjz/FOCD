#include "mini_playback.h"
#include <stddef.h>

/* All terminal states drop the reference and PI memory. Preserve first-fault evidence. */
static MiniPlayState finish(MiniPlayback *p, MiniPlayState state)
{
  p->foc.integral_q12[0] = p->foc.integral_q12[1] = 0;
  p->preview_ma[0] = p->preview_ma[1] = 0;
  p->prepared = false;
  p->pending_id_ma = p->pending_ff_mv = 0;
  for (unsigned v = 0; v < MINI_VOICES; ++v) p->score.voices[v].active = false;
  if (p->score.state == SCORE_PLAYING) p->score.state = SCORE_OFF;
  p->state = state;
  return state;
}

void MiniPlayback_Stop(MiniPlayback *p)
{
  if (p && p->state == PLAY_ACTIVE) finish(p, PLAY_OFF);
}

static MiniPlayState start(MiniPlayback *p, const MiniPlaybackConfig *cfg,
                           const MiniEvent *events, uint32_t count, MiniEventQueue *queue)
{
  if (!p) return PLAY_CONFIG;
  const MiniPlaybackConfig c = cfg ? *cfg : (MiniPlaybackConfig){0};
  *p = (MiniPlayback){.cfg = c, .state = PLAY_CONFIG};
  if (MiniFoc_Init(&p->foc, &c.foc) != MINI_FOC_OK ||
      !c.peak_ma || c.peak_ma > c.foc.max_current_ma ||
      !c.max_iq_ma || c.max_iq_ma > c.foc.max_current_ma ||
      !c.phase_rms_ma || c.phase_rms_ma > c.foc.max_current_ma ||
      !c.max_motion_counts || c.max_motion_counts >= 8192U ||
      (!c.ff_mohm != !c.ff_uh) || c.ff_mohm > 5000U || c.ff_uh > 2500U ||
      !c.max_saturated_ticks || !c.settle_ticks || c.settled_ma > c.max_iq_ma)
    return p->state;
  MiniScoreState status = queue ? MiniScore_StartQueue(&p->score, queue, c.peak_ma)
                                : MiniScore_Start(&p->score, events, count, c.peak_ma);
  if (status != SCORE_PLAYING) return finish(p, PLAY_SCORE);
  if (c.ff_uh)
  {
    p->preview_ma[0] = MiniScore_Next(&p->score);
    p->preview_ma[1] = MiniScore_Next(&p->score);
    if (p->score.state != SCORE_PLAYING && p->score.state != SCORE_DONE)
      return finish(p, PLAY_SCORE);
  }
  p->state = PLAY_ACTIVE;
  return p->state;
}

MiniPlayState MiniPlayback_Start(MiniPlayback *p, const MiniPlaybackConfig *cfg,
                                 const MiniEvent *events, uint32_t count)
{
  return start(p, cfg, events, count, NULL);
}

MiniPlayState MiniPlayback_StartQueue(MiniPlayback *p, const MiniPlaybackConfig *cfg,
                                      MiniEventQueue *queue)
{
  return start(p, cfg, NULL, 0, queue);
}

MiniPlayState MiniPlayback_Prepare(MiniPlayback *p)
{
  if (!p) return PLAY_CONFIG;
  if (p->state != PLAY_ACTIVE || p->prepared) return p->state;
  const MiniPlaybackConfig *c = &p->cfg;
  const int32_t next = MiniScore_Next(&p->score);
  if (p->score.state != SCORE_PLAYING && p->score.state != SCORE_DONE)
    return finish(p, PLAY_SCORE);
  p->pending_id_ma = next;
  p->pending_ff_mv = 0;
  if (c->ff_uh)
  {
    /* One tick of latency: voltage now acts on the interval n+1 to n+2.
     * mV = R[mΩ] * mean(I[mA])/1000 + L[µH] * ΔI[mA] / 50. */
    _Static_assert(MINI_FOC_HZ == 20000U, "recalculate feedforward sampling interval");
    p->pending_id_ma = p->preview_ma[0];
    const int32_t prev = p->preview_ma[1];
    const int32_t mv2000 = c->ff_mohm * (prev + next) + 40 * c->ff_uh * (next - prev);
    p->pending_ff_mv = (mv2000 + (mv2000 < 0 ? -1000 : 1000)) / 2000;
    p->preview_ma[0] = prev;
    p->preview_ma[1] = next;
  }
  p->prepared = true;
  return p->state;
}

static bool outside(int32_t value, int32_t limit)
{
  return value < -limit || value > limit;
}

static MiniPlayState step(MiniPlayback *p, const MiniFeedback *in, MiniCommand *out)
{
  if (!p) return PLAY_CONFIG;
  if (p->state != PLAY_ACTIVE) return p->state;
  if (!in || !out) return finish(p, PLAY_CONFIG);
  const MiniPlaybackConfig *c = &p->cfg;
  if (!in->driver_ok) return finish(p, PLAY_DRIVER);
  if (in->encoder_seq != in->adc_seq || in->vbat_age_ticks > c->max_vbat_age_ticks)
    return finish(p, PLAY_STALE);

  MiniFocInput sample={0};
  sample.seq = in->adc_seq;
  sample.iq_ref_ma = 0;
  p->adc_result = MiniAdc_Convert(&c->adc, in->adc, &sample.adc);
  if (p->adc_result != MINI_ADC_OK) return finish(p, PLAY_ADC);
  Mt6701Sample enc;
  p->encoder_result = Mt6701_Decode(in->ssi, &enc);
  if (p->encoder_result != MINI_SPI_OK) return finish(p, PLAY_ENCODER);
  if (!p->tick && !p->anchor_set) p->start_count = enc.angle;
  unsigned delta = ((unsigned)enc.angle - p->start_count) & 0x3FFFU;
  if (delta > 8192U) delta = 16384U - delta;
  if (delta > c->max_motion_counts) return finish(p, PLAY_MOTION);
  sample.angle_count = enc.angle;
  sample.valid = true;
  if (p->score.queue && p->score.queue->invalid) return finish(p, PLAY_SCORE);
  if (!p->prepared && MiniPlayback_Prepare(p) != PLAY_ACTIVE) return p->state;
  sample.id_ref_ma = p->pending_id_ma;
  sample.vd_ff_mv = p->pending_ff_mv;
  p->prepared = false;
  MiniFocOutput response;
  if (MiniFoc_Step(&p->foc, &sample, &response) != MINI_FOC_OK) return finish(p, PLAY_FOC);
  if (outside(response.iq_ma, c->max_iq_ma)) return finish(p, PLAY_TORQUE);
  if (response.saturated)
  {
    if (++p->saturated_ticks >= c->max_saturated_ticks) return finish(p, PLAY_SATURATION);
  }
  else p->saturated_ticks = 0;

  /* 每相电流平方指数平均，时间常数约 4096 个采样。它不测量温度。 */
  for (unsigned i = 0; i < 3; ++i)
  {
    const int32_t ma = sample.adc.ma[i];
    p->phase_msq[i] -= p->phase_msq[i] >> 12;
    p->phase_msq[i] += (uint32_t)(ma * ma); /* FOC already checked |ma| <= 8000. */
    if (p->phase_msq[i] > ((uint64_t)c->phase_rms_ma * c->phase_rms_ma << 12))
      return finish(p, PLAY_RMS);
  }

  /* After the final event, regulate to zero for a bounded tail before stopping. */
  if (p->tick >= p->score.end_tick + c->settle_ticks)
  {
    if (outside(response.id_ma, c->settled_ma) || outside(response.iq_ma, c->settled_ma))
      return finish(p, PLAY_SETTLE);
    return finish(p, PLAY_DONE);
  }
  out->id_ref_ma = sample.id_ref_ma;
  out->foc = response;
  ++p->tick;
  return PLAY_ACTIVE;
}

MiniPlayState MiniPlayback_Step(MiniPlayback *p, const MiniFeedback *in, MiniCommand *out)
{
  MiniPlayState rc = step(p, in, out);
  if (rc != PLAY_ACTIVE && out) *out = (MiniCommand){0};
  return rc;
}
