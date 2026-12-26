#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "shadow.h"

int main(void)
{
  Shadow_Poll(false);
  assert(shadow_report.state == SHADOW_PENDING);
  Shadow_Poll(true);
  assert(shadow_report.checked == 1 && shadow_report.state == SHADOW_RUNNING);
  Shadow_Poll(false);
  Shadow_Poll(true);
  assert(shadow_report.state == SHADOW_INHIBITED && shadow_report.checked == 1);
  shadow_report = (ShadowReport){0}; /* Host only: simulate a clean restart. */
  for (unsigned i = 0; i < 1000; ++i) Shadow_Poll(true);
  assert(shadow_report.state == SHADOW_MATCH && shadow_report.checked == 901);
  puts("PASS: shadow release gate, sticky stop, 900 numerical frames plus terminal frame");
}
