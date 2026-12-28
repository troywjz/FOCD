#ifndef MOTION_PWM_H
#define MOTION_PWM_H

#include <stdbool.h>
#include "motion_endpoint.h"

/* Bind board callbacks. Commissioning is a board-owned, explicit decision. */
const MotionActuator *MotionPwm_Bind(bool commissioned);

/* Read-only supervisor check. Board owns TIM/GPIO configuration writes;
 * arm() independently repeats the complete check before enabling outputs. */
bool MotionPwm_ConfigurationValid(void);

/* Call once at ADC JEOC entry. This validates the down-count sample window,
 * consumes the preceding timer update, and permits one preload write.
 * quiesce() preserves the high-Z sampling stream after a normal stop.
 * off() is hard shutdown: DRV_OFF high pulls nFAULT low; restarting after
 * off() requires a new explicit preparation, never a direct SampleBegin. */
bool MotionPwm_SampleBegin(void);
/* Use the JEOC-entry timestamp/window captured before board bookkeeping.
 * Later structure validation must not reinterpret the moving counter as the
 * sampling instant. The independent TIM3 budget still bounds this call. */
bool MotionPwm_SampleBeginAt(uint16_t entry,uint16_t sample_count,
                             bool downcount,bool update_pending);
extern volatile uint32_t motion_pwm_sample_fault;
/* Sticky first callback cause: high 16 bits are reject reason, low 16 bits
 * are elapsed TIM3 cycles from the installed deadline entry. */
extern volatile uint32_t motion_pwm_callback_fault;

/* Install this frame's independently measured TIM3 deadline after Begin.
 * apply checks it immediately before the three preload stores. */
bool MotionPwm_SetDeadline(uint16_t entry,uint16_t budget);
/* A current-frame, deadline-checked preload commit or verified Hi-Z. */
bool MotionPwm_FrameComplete(void);

/* EXTI/BKIN software fault path. Sticky until MCU reset; never auto-retried. */
void MotionPwm_Fault(void);
/* True after any PWM protection path has latched until MCU reset. */
bool MotionPwm_FaultLatched(void);

#endif
