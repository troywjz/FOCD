#include "motion_supply.h"
#include "motion_supply_config.h"
_Static_assert(MOTION_SUPPLY_2S_MIN_MV<MOTION_SUPPLY_2S_MAX_MV &&
               MOTION_SUPPLY_2S_MAX_MV<MOTION_SUPPLY_3S_MIN_MV &&
               MOTION_SUPPLY_3S_MIN_MV<MOTION_SUPPLY_3S_MAX_MV &&
               MOTION_SUPPLY_3S_MAX_MV<=MOTION_SUPPLY_ABSOLUTE_MAX_MV &&
               MOTION_SUPPLY_ABSOLUTE_MAX_MV<=35000U,"invalid supply windows");

bool MotionSupply_Select(uint32_t mv, MotionSupplySelection *selection)
{
  if (!selection || mv > MOTION_SUPPLY_ABSOLUTE_MAX_MV) return false;
  MotionSupplySelection next;
  if (mv >= MOTION_SUPPLY_2S_MIN_MV && mv <= MOTION_SUPPLY_2S_MAX_MV) {
    next = (MotionSupplySelection){2U, MOTION_SUPPLY_2S_MIN_MV, MOTION_SUPPLY_2S_MAX_MV};
  } else if (mv >= MOTION_SUPPLY_3S_MIN_MV && mv <= MOTION_SUPPLY_3S_MAX_MV) {
    next = (MotionSupplySelection){3U, MOTION_SUPPLY_3S_MIN_MV, MOTION_SUPPLY_3S_MAX_MV};
  } else return false;
  *selection = next;
  return true;
}

bool MotionSupply_Within(const MotionSupplySelection *selection, uint32_t mv)
{
  if(!selection)return false;
  const uint32_t lo=selection->cells==2U?MOTION_SUPPLY_2S_MIN_MV:MOTION_SUPPLY_3S_MIN_MV;
  const uint32_t hi=selection->cells==2U?MOTION_SUPPLY_2S_MAX_MV:MOTION_SUPPLY_3S_MAX_MV;
  return (selection->cells == 2U || selection->cells == 3U) &&
         selection->min_mv>=lo && selection->max_mv<=hi && selection->min_mv < selection->max_mv &&
         mv >= selection->min_mv && mv <= selection->max_mv;
}
