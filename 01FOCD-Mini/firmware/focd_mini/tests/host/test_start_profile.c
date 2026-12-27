#undef NDEBUG
#include <assert.h>
#include "start_profile.h"

static StartProfilePrerequisites ready = {true, true, true, true, true, 65530};

int main(void)
{
  StartProfile p;
  StartProfileOutput o;
  StartProfileConfig cfg = {3, 2, 40, 5000, 20000, 5, 1, 64};
  assert(StartProfile_Init(&p, &cfg) == START_PROFILE_OK);
  StartProfilePrerequisites unknown = ready;
  unknown.initial_phase_known = false;
  assert(StartProfile_Start(&p, 0, 65530, &unknown) == START_PROFILE_PRECONDITION);
  assert(p.fault_latched && p.state == START_PROFILE_FAULT);

  assert(StartProfile_Init(&p, &cfg) == START_PROFILE_OK);
  assert(StartProfile_Start(&p, UINT32_MAX - 5U, 65530, &ready) == START_PROFILE_OK);
  assert(StartProfile_Step(&p, UINT32_MAX - 4U, &ready, &o) == START_PROFILE_OK);
  assert(o.valid && o.phase_cmd == 65530 && o.state == START_PROFILE_ALIGN);
  assert(StartProfile_Step(&p, UINT32_MAX - 1U, &ready, &o) == START_PROFILE_OK);
  assert(o.state == START_PROFILE_RUN && o.phase_cmd == 65530);

  uint16_t prev = o.phase_cmd;
  bool crossed_zero = false;
  for (uint32_t i = 1; i < 200 && p.state != START_PROFILE_EXIT; ++i)
  {
    assert(StartProfile_Step(&p, UINT32_MAX - 1U + i, &ready, &o) == START_PROFILE_OK);
    assert(o.valid);
    uint16_t forward = (uint16_t)(o.phase_cmd - prev);
    assert(forward <= 5U); /* bounded per-call command delta */
    if (o.phase_cmd < prev) crossed_zero = true;
    prev = o.phase_cmd;
  }
  assert(p.state == START_PROFILE_EXIT && p.traveled_counts == cfg.travel_counts);
  assert(crossed_zero);
  assert(StartProfile_Step(&p, p.last_ms + 2U, &ready, &o) == START_PROFILE_OK);
  assert(o.done && !p.started && !o.valid);

  assert(StartProfile_Init(&p, &cfg) == START_PROFILE_OK);
  ready.measured_phase = 1234;
  assert(StartProfile_Start(&p, 10, 1234, &ready) == START_PROFILE_OK);
  assert(StartProfile_Step(&p, 11, &ready, &o) == START_PROFILE_OK);
  assert(StartProfile_Step(&p, 20, &ready, &o) == START_PROFILE_BAD_TIME);
  assert(p.fault_latched && !o.valid);

  assert(StartProfile_Init(&p, &cfg) == START_PROFILE_OK);
  assert(StartProfile_Start(&p, 0, 1234, &ready) == START_PROFILE_OK);
  StartProfile_Stop(&p);
  assert(p.fault_latched && StartProfile_Step(&p, 1, &ready, &o) == START_PROFILE_STOPPED);
  assert(!o.valid);
  /* An immobile synthetic shaft must trip instead of following the command. */
  cfg.travel_counts = 65536; cfg.max_speed_counts_s = 98304; cfg.accel_counts_s2 = 393216;
  cfg.max_error = 256; cfg.max_gap_ms = 2;
  assert(StartProfile_Init(&p, &cfg) == START_PROFILE_OK && p.run_ms == 1000);
  assert(StartProfile_Start(&p,0,1234,&ready) == START_PROFILE_OK);
  for (unsigned t=1; t<=100 && !p.fault_latched; ++t)
    StartProfile_Step(&p,t,&ready,&o);
  assert(o.result == START_PROFILE_TRACKING && !o.valid && p.fault_latched);
  cfg.direction = -1;
  assert(StartProfile_Init(&p, &cfg) == START_PROFILE_OK);
  assert(StartProfile_Start(&p,0,1234,&ready) == START_PROFILE_OK);
  for (unsigned t=1; t<=1005; ++t)
  {
    uint16_t last = ready.measured_phase;
    assert(StartProfile_Step(&p,t,&ready,&o) == START_PROFILE_OK);
    assert((uint16_t)(last-o.phase_cmd) <= 99U);
    ready.measured_phase = o.phase_cmd; /* synthetic one-sample tracking lag */
  }
  assert(o.done && p.traveled_counts == 65536 && o.phase_cmd == 1234);
  cfg.travel_counts = 10; cfg.max_speed_counts_s = 10; cfg.accel_counts_s2 = 100;
  assert(StartProfile_Init(&p,&cfg)==START_PROFILE_OK);
  assert(StartProfile_Start(&p,0,1234,&ready)==START_PROFILE_OK);
  for (unsigned t=1;t<=50;t++) assert(StartProfile_Step(&p,t,&ready,&o)==START_PROFILE_OK);
  assert(!p.traveled_counts);
  ready.feedback_valid = false;
  assert(StartProfile_Step(&p,51,&ready,&o)==START_PROFILE_PRECONDITION && !o.valid);
  cfg.travel_counts = UINT32_MAX;
  assert(StartProfile_Init(&p,&cfg)==START_PROFILE_BAD_CONFIG);
}
