#ifndef MINI_FOC_H
#define MINI_FOC_H

#include <stdbool.h>
#include <stdint.h>
#include "mini_adc.h"

/* Offline current controller. No hardware handles or drive-enable path. */
#define MINI_FOC_HZ 20000U
#define MINI_FOC_ARR 1800U
#define MINI_FOC_CC4 1790U
#define MINI_FOC_COMPARE_MAX 1200U
#define MINI_FOC_PRELOAD_MAX_CYCLES 3100U
/* 3 ranks × (7.5 sample + 12.5 conversion) × (72/12) timer ticks. */
#define MINI_FOC_ADC_TICKS 360U

typedef struct {
  uint16_t zero_count;          /* Calibrated mechanical zero, 0..16383 */
  uint8_t pole_pairs;
  int8_t direction;             /* +1 or -1 */
  uint16_t max_delta_count;     /* Single-tick mechanical motion limit */
  uint16_t min_bus_mv, max_bus_mv;
  uint16_t max_current_ma, max_residual_ma;
  uint16_t max_voltage_mv;
  uint16_t guard_ticks;         /* Additional margin after ADC conversion */
  uint16_t kp_q12, ki_step_q12; /* mV/mA and mV/mA per tick, scaled by 4096 */
} MiniFocConfig;

typedef enum {
  MINI_FOC_OFF, MINI_FOC_OK, MINI_FOC_CONFIG, MINI_FOC_FEEDBACK,
  MINI_FOC_SEQUENCE, MINI_FOC_ANGLE, MINI_FOC_BUS, MINI_FOC_CURRENT,
  MINI_FOC_RESIDUAL, MINI_FOC_REFERENCE, MINI_FOC_WINDOW
} MiniFocResult;

typedef enum {
  MINI_FOC_INPUT_NONE, MINI_FOC_INPUT_MECHANICAL,
  MINI_FOC_INPUT_ELECTRICAL, MINI_FOC_INPUT_VOLTAGE
} MiniFocInputMode;

typedef struct {
  MiniFocConfig cfg;
  MiniFocResult state;
  int32_t integral_q12[2];
  uint32_t last_seq;
  uint16_t last_count;
  uint16_t last_phase;
  MiniFocInputMode input_mode;
  bool started;
  /* Derived once from immutable cfg; the original dynamic limit is retained
   * for ranges where minimum bus voltage cannot cover max_voltage_mv. */
  uint16_t pwm_top;
  bool fixed_voltage_limit;
  int16_t sine_q15, cosine_q15; /* Valid only while started. */
#ifdef FOCD_MOTION_RECITAL
  uint16_t transform_phase; /* Prefetch does not change the admitted last_phase. */
#endif
} MiniFoc;

typedef struct {
  MiniAdcSample adc;
  uint32_t seq;              /* Increment once per fresh sample, including wrap */
  uint16_t angle_count;
  bool valid;                /* Caller checked ADC, encoder CRC/Mg and freshness */
  bool adc_checked;          /* Runtime alone sets after its per-frame current/bus gates. */
  int32_t id_ref_ma, iq_ref_ma;
  int32_t vd_ff_mv;           /* Optional, 0 unless a timed reference is known */
#ifdef FOCD_MOTION_RECITAL
  int8_t vq_ff_mv;            /* Stationary audio projected onto the q axis. */
#elif defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
  int16_t vq_ff_mv;           /* Bounded resistive and switching loss estimate. */
#endif
} MiniFocInput;

typedef struct {
  uint16_t phase;            /* Electrical angle, one turn = 65536 */
  int32_t id_ma, iq_ma;
  int32_t vd_mv, vq_mv;
  uint16_t ccr[3];           /* Calculated U/V/W ticks only, never written to TIM1 */
  bool saturated;
} MiniFocOutput;

int32_t MiniFoc_SinQ15(uint16_t phase);
MiniFocResult MiniFoc_Init(MiniFoc *ctl, const MiniFocConfig *cfg);
/* New normal output window; preserve validated immutable config and faults. */
bool MiniFoc_ResetWindow(MiniFoc *ctl);
/* Faults latch until explicit reinitialization. Discard output unless OK. */
MiniFocResult MiniFoc_Step(MiniFoc *ctl, const MiniFocInput *in, MiniFocOutput *out);
/* Commanded electrical phase; shares current protection, PI and SVPWM math.
 * This is a software command frame and does not report mechanical feedback. */
MiniFocResult MiniFoc_StepElectrical(MiniFoc *ctl, const MiniFocInput *in,
                                     uint16_t commanded_phase, MiniFocOutput *out);
/* Direct bounded voltage vector for offline phase probes. Current trips and
 * sampling-window checks remain active; call Init before changing control mode. */
MiniFocResult MiniFoc_VoltageElectrical(MiniFoc *ctl, const MiniFocInput *in,
                                        uint16_t phase, int32_t vd_mv, int32_t vq_mv,
                                        MiniFocOutput *out);

#endif
