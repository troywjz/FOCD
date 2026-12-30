#ifndef ENCODERLESS_H
#define ENCODERLESS_H
#include <stdbool.h>
#include <stdint.h>
#include "mini_adc.h"

#define ENCODERLESS_REPORT_MAGIC 0x314c504fU
#define ENCODERLESS_REPORT_ABI 1U
#define ENCODERLESS_REPORT_WORDS 16U
#define ENCODERLESS_MATRIX_WORDS 18U
#define ENCODERLESS_TICK_HZ 20000U
#define ENCODERLESS_PROBE_TICKS 1440U
#define ENCODERLESS_MAX_ELECTRICAL_MHZ 2000
#define ENCODERLESS_MAX_DRIVE_MA 180U
#define ENCODERLESS_MAX_ALIGN_MA 180U
#define ENCODERLESS_MAX_VOLTAGE_MV 400U
#define ENCODERLESS_MAX_DURATION_MS 30000U

typedef enum { ENCODERLESS_IDLE=0, ENCODERLESS_PROBING, ENCODERLESS_QUALIFIED,
  ENCODERLESS_ROTATING, ENCODERLESS_DONE, ENCODERLESS_FAULT, ENCODERLESS_ALIGNING=6 } EncoderlessState;
typedef enum { ENCODERLESS_FAULT_NONE=0, ENCODERLESS_FAULT_LOW_SIGNAL,
  ENCODERLESS_FAULT_SIGN, ENCODERLESS_FAULT_BALANCE,
  ENCODERLESS_FAULT_DUPLICATE, ENCODERLESS_FAULT_GAIN_SKEW,
  ENCODERLESS_FAULT_CURRENT, ENCODERLESS_FAULT_CONFIG,
  ENCODERLESS_FAULT_CANCELLED } EncoderlessFault;
typedef struct { uint16_t phase; int32_t id_ref_ma; int32_t vd_mv;
  bool active, done, voltage_mode; } EncoderlessCommand;
/* Exactly 16 words / 64 bytes, stable SWD snapshot schema.
 * peak_ma/primary_min_ma/primary_max_ma retain the last probe statistics. */
typedef struct {
  uint32_t magic, abi, generation, state, fault, qualified;
  int32_t polarity; uint32_t order_packed, counter; int32_t phase, electrical_mhz;
  uint32_t target_ma, probe_stage, peak_ma, primary_min_ma, primary_max_ma;
} EncoderlessReport;
typedef struct {
  EncoderlessState state; EncoderlessFault fault; bool qualified;
  int8_t polarity[3]; uint8_t order[3];
  uint32_t counter; uint16_t probe_voltage_mv; uint8_t probe_stage;
  int32_t probe_sum[6][3]; int32_t matrix[18]; /* 20 samples * <=150 mA. */
  int32_t electrical_mhz; uint32_t target_ma, duration_ticks;
  /* Voltage rotation is explicit; target_ma remains zero in this mode. */
  bool voltage_rotate, soft_start; /* Set once at runtime initialization. */
  bool identity_map; /* Probe established positive U,V,W in ADC order. */
  uint32_t align_ticks, ramp_ticks, stop_ticks; uint32_t phase_accum;
  /* Exact DDS increments. The ramp increment starts at factor 1 and advances
   * by factor 2; the constant increment is the factor 2*ramp_ticks value. */
#ifdef FOCD_MOTION_SERVO
  uint32_t phase_remainder, phase_denominator;
  uint32_t phase_increment_remainder, phase_accel_remainder, phase_const_remainder;
#else
  uint64_t phase_remainder, phase_denominator;
  uint64_t phase_increment_remainder, phase_accel_remainder, phase_const_remainder;
#endif
  uint32_t phase_increment_whole, phase_accel_whole, phase_const_whole;
  int32_t peak_ma, primary_min_ma, primary_max_ma; int8_t common_sign;
} Encoderless;
extern volatile EncoderlessReport encoderless_report;
extern volatile int32_t encoderless_matrix[ENCODERLESS_MATRIX_WORDS];
void Encoderless_Init(Encoderless *e);
bool Encoderless_StartProbe(Encoderless *e, uint16_t voltage_mv);
bool Encoderless_ProbeStep(Encoderless *e, const int32_t raw_ma[3], EncoderlessCommand *out);
bool Encoderless_StartRotate(Encoderless *e, int32_t electrical_mhz, uint16_t drive_ma, uint32_t duration_ms);
bool Encoderless_StartVoltageRotate(Encoderless *e, int32_t electrical_mhz, uint16_t voltage_mv, uint32_t duration_ms);
bool Encoderless_RotateStep(Encoderless *e, EncoderlessCommand *out);
bool Encoderless_StartAlign(Encoderless *e, uint16_t phase, uint16_t drive_ma, uint32_t duration_ms);
bool Encoderless_AlignStep(Encoderless *e, EncoderlessCommand *out);
void Encoderless_Map(const Encoderless *e, const MiniAdcSample *in, MiniAdcSample *out);
void Encoderless_Stop(Encoderless *e);
void Encoderless_Publish(const Encoderless *e, volatile EncoderlessReport *report,
                         volatile int32_t matrix[ENCODERLESS_MATRIX_WORDS]);
/* Publish report metadata only; matrix may be copied in a later bounded group. */
void Encoderless_PublishReport(const Encoderless *e, volatile EncoderlessReport *report);
#endif


