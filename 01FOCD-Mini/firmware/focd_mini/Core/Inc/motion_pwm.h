#ifndef MOTION_PWM_H
#define MOTION_PWM_H

#include <stdbool.h>
#include "motion_endpoint.h"

/* Bind board callbacks. Commissioning is a board-owned, explicit decision. */
const MotionActuator *MotionPwm_Bind(bool commissioned);

/* Call once at ADC JEOC entry. This validates the down-count sample window,
 * consumes the preceding timer update, and permits one preload write.
 * quiesce() preserves the high-Z sampling stream after a normal stop.
 * off() is hard shutdown: DRV_OFF high pulls nFAULT low; restarting after
 * off() requires a new explicit preparation, never a direct SampleBegin. */
bool MotionPwm_SampleBegin(void);

/* Install this frame's independently measured TIM3 deadline after Begin.
 * apply checks it immediately before the three preload stores. */
bool MotionPwm_SetDeadline(uint16_t entry,uint16_t budget);

/* EXTI/BKIN software fault path. Sticky until MCU reset; never auto-retried. */
void MotionPwm_Fault(void);

#endif
