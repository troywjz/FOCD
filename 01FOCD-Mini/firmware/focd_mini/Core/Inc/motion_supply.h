#ifndef MOTION_SUPPLY_H
#define MOTION_SUPPLY_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint8_t cells; /* latched series-cell class: 2 or 3 */
  uint16_t min_mv, max_mv;
} MotionSupplySelection;
/* Independent 32-byte SWD telemetry. Existing report/profile ABIs stay intact. */
typedef struct {
  uint32_t abi,cells,startup_mv,min_mv,max_mv,last_mv,fault,reserved;
} MotionSupplyReport;

/* One boot-time classification; invalid values leave selection untouched. */
bool MotionSupply_Select(uint32_t mv, MotionSupplySelection *selection);
/* Runtime check against the latched range. Never reclassifies or downshifts. */
bool MotionSupply_Within(const MotionSupplySelection *selection, uint32_t mv);
#endif
