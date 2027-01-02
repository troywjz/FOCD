#ifndef SERVO_CONFIG_H
#define SERVO_CONFIG_H
#include <stdint.h>
#ifndef FOCD_SERVO_RIPPLE_MA
#define FOCD_SERVO_RIPPLE_MA 0
#endif
#if FOCD_SERVO_RIPPLE_MA < 0 || FOCD_SERVO_RIPPLE_MA > 96
#error "Velocity ripple compensation outside the bench range"
#endif
/* Bench fit in the commissioned mechanical encoder coordinate. Keep
 * disabled for other installations unless the map is re-identified. */
#ifdef FOCD_SERVO_REMOUNT
/* New raw = K raw - 2133 (mod 16384). Only the map uses K coordinates.
 * 重装后将原零位和查表坐标一起平移，反馈和行程保持原始编码器坐标。 */
#define FOCD_SERVO_RING_SHIFT 14251U
#else
#define FOCD_SERVO_RING_SHIFT 0U
#endif
#define SERVO_RIPPLE_ZERO_COUNT ((398U+FOCD_SERVO_RING_SHIFT)&16383U)
#ifdef FOCD_SERVO_FIELD
/* One count = 28 electrical phase units on this 7-pair, positive encoder.
 * Keep the 20 kHz DDS independent of the controlled current vector. */
#define FIELD_PHASE_PER_COUNT 28U
#define FIELD_ERROR_LIMIT 16384 /* 90 electrical degrees */
#define FIELD_MAX_MA 125
#define FIELD_SLEW_MA_MS 42
#define FIELD_D_DIV 2    /* phase units/ms per mA */
#define FIELD_ADVANCE_MAX 4096 /* limit lead to 22.5 electrical degrees */
/* FIELD_P_DIV: phase units/mA. FIELD_SPEED_DIV: phase units/ms per mA.
 * FIELD_TAPER_PHASE: electrical lead at which the preview fades to zero. */
#ifdef FOCD_SERVO_REMOUNT
#define FIELD_P_DIV 28
#define FIELD_SPEED_DIV 3
#define FIELD_TAPER_PHASE 1280
/* Remounted ring: positive stall at raw 4866..4870, K coordinates 6999..7003.
 * Preserve the earlier 6720 window in the same lookup sector. */
#define FIELD_FIRST_SLOT 6U
#define FIELD_REMOUNT_CREST 7004
/* Small lookup offsets in counts, by direction and 1/8 turn. */
#define FIELD_MAP_POS { 28, 28, -8, 0, 0, 4, -10, 2 }
#define FIELD_MAP_NEG { 0, 0, -32, -46, -22, -12, -22, -18 }
#else
#define FIELD_FIRST_SLOT 10U
#define FIELD_P_DIV 40
#define FIELD_SPEED_DIV 4
#define FIELD_TAPER_PHASE 2048
#endif
#define FIELD_POS_SECTOR6 6720
#define FIELD_PEAKS_POS { [6]=FIELD_POS_SECTOR6,[10]=10461,[14]=15143 }
/* Reverse travel near zero: avoid the second push that ended abruptly at
 * the 1024-count boundary. Hold through the observed 802-count load. */
#define FIELD_PEAKS_NEG { [0]=788,[6]=6466,[7]=7625,[15]=15827 }
#define FIELD_OPPOSING_MA 24 /* cap only the map, never the PD brake */
#define FIELD_PREVIEW 128 /* counts before peak */
#define FIELD_CREST_LEAD 64 /* mA before the envelope and slew clamps */
#define FIELD_RAMP_SHIFT 28 /* counts farther along the path during acceleration */
#define FIELD_RAMP_BIAS 72 /* mA before PD and the unchanged physical cap */
#define FIELD_KP_Q12 6000
#define FIELD_KI_STEP_Q12 2800
#endif
/* Speed-mode feedforward, bench only. The map is in raw encoder counts,
 * including the measured once-per-turn phase variation. */
#define SERVO_RIPPLE_TAPER_CPS 1000
#define SERVO_DETENT_COUNT 15827
#define SERVO_APPROACH_TAPER_CPS 2300
#define SERVO_CREST_CPS 3600
/* Encoder count, signed assist (mA) and local PI speed (counts/s).
 * Only the commanded travel direction can qualify a sector. */
#define SERVO_CRESTS { [0]={824,-125,3300}, [7]={7625,-125,3350}, \
                       [10]={10461,125,3300}, [15]={SERVO_DETENT_COUNT,-125,SERVO_CREST_CPS} }
#define SERVO_APPROACH_RISE 48
#define SERVO_APPROACH_HOLD 24
#define SERVO_APPROACH_EXIT 20
#define SERVO_APPROACH_DECAY 64
/* Bench fit: ~1.23 mV/mA plus a polarity-dependent loss. Use only a
 * fraction of the observed intercept and interpolate through zero. */
#define SERVO_Q_FF_MV_PER_MA 1
#define SERVO_Q_LOSS_MV 108
#define SERVO_Q_KNEE_MV_PER_MA 6
#if FOCD_SERVO_RIPPLE_MA
static inline int32_t Servo_QFeedforward(int32_t iq_ma)
{
  int32_t loss=iq_ma*SERVO_Q_KNEE_MV_PER_MA;
  if(loss>SERVO_Q_LOSS_MV)loss=SERVO_Q_LOSS_MV;
  if(loss< -SERVO_Q_LOSS_MV)loss= -SERVO_Q_LOSS_MV;
  return iq_ma*SERVO_Q_FF_MV_PER_MA+loss;
}
#endif
/* 16 encoder counts per bin, one entire mechanical revolution in Flash.
 * The offline coefficient and rounding check is in test_servo_resources.py. */
#if FOCD_SERVO_RIPPLE_MA
static const int8_t servo_ripple_table[1024]={
    5, -8,-11, -2, 14, 33, 50, 64, 72, 72, 61, 41, 16, -7,-20,-21,
  -12,  3, 18, 32, 42, 45, 39, 22, -1,-25,-42,-47,-40,-26, -9,  7,
   19, 25, 22,  8,-16,-45,-70,-84,-86,-78,-65,-50,-37,-27,-24,-29,
  -44,-64,-82,-90,-84,-66,-40,-10, 18, 43, 62, 70, 66, 52, 33, 17,
   12, 17, 29, 45, 60, 72, 77, 75, 61, 36,  6,-22,-40,-43,-35,-19,
    0, 19, 35, 44, 44, 32, 12, -9,-24,-27,-18, -1, 19, 38, 54, 64,
   64, 52, 29,  1,-24,-38,-39,-30,-16,  0, 15, 25, 28, 19,  0,-27,
  -51,-67,-70,-61,-44,-25, -6,  9, 18, 16,  2,-22,-48,-68,-76,-72,
  -59,-41,-23, -6,  7, 11,  3,-13,-34,-49,-53,-43,-23,  3, 31, 57,
   79, 91, 90, 77, 55, 33, 18, 15, 20, 31, 44, 56, 64, 65, 55, 33,
    3,-26,-48,-56,-52,-38,-20, -1, 18, 30, 34, 25,  6,-16,-33,-39,
  -33,-20, -3, 15, 31, 41, 42, 31,  8,-19,-43,-56,-57,-49,-35,-18,
   -2, 11, 17, 12, -4,-25,-44,-54,-51,-39,-20,  1, 21, 38, 47, 45,
   30,  7,-17,-32,-37,-33,-22, -8,  6, 19, 26, 24, 10,-10,-30,-42,
  -42,-30,-11, 11, 35, 56, 72, 77, 69, 52, 31, 14,  7,  9, 16, 26,
   36, 44, 47, 41, 24, -3,-31,-53,-64,-63,-54,-41,-25, -9,  3,  8,
    1,-15,-34,-48,-53,-48,-36,-20, -3, 13, 25, 29, 22,  6,-15,-31,
  -38,-35,-24, -9,  7, 24, 37, 44, 39, 25,  7, -7,-13, -9,  3, 17,
   33, 47, 57, 60, 52, 33,  9,-13,-26,-30,-27,-19,-10, -1,  6,  8,
    1,-14,-33,-47,-51,-44,-29,-10, 10, 30, 47, 57, 57, 45, 27, 10,
    0, -1,  3,  9, 15, 20, 22, 18,  5,-17,-43,-65,-78,-79,-71,-59,
  -44,-29,-15, -6, -6,-14,-27,-37,-39,-31,-16,  2, 19, 36, 49, 56,
   53, 41, 23,  8,  0,  2, 11, 23, 35, 46, 55, 58, 52, 37, 18,  1,
   -8, -6,  3, 15, 27, 37, 44, 45, 38, 20, -3,-24,-37,-40,-36,-28,
  -19,-12, -7, -6,-13,-28,-46,-61,-66,-60,-45,-26, -7, 11, 25, 33,
   32, 21,  4,-12,-22,-22,-15, -5,  4, 10, 14, 11,  1,-17,-40,-59,
  -69,-67,-54,-37,-19, -1, 14, 24, 26, 19,  6, -5, -9, -2, 13, 32,
   49, 64, 74, 77, 71, 56, 34, 13,  0, -1,  6, 19, 31, 41, 48, 50,
   43, 27,  6,-14,-25,-25,-15,  0, 15, 28, 36, 38, 31, 13,-11,-36,
  -53,-59,-55,-45,-35,-27,-21,-21,-28,-44,-65,-84,-94,-91,-75,-53,
  -29, -6, 14, 27, 31, 24,  9, -7,-18,-17, -7,  9, 25, 39, 48, 51,
   44, 28,  4,-21,-37,-41,-33,-16,  4, 23, 39, 49, 50, 42, 24,  5,
   -9,-10, -1, 16, 36, 53, 66, 73, 70, 56, 33,  7,-13,-22,-18, -6,
   10, 26, 38, 45, 43, 30,  8,-18,-38,-47,-43,-29,-12,  4, 17, 25,
   23,  9,-15,-45,-70,-84,-86,-77,-63,-48,-35,-26,-24,-32,-49,-70,
  -86,-89,-79,-56,-27,  3, 31, 54, 68, 70, 59, 40, 22, 12, 14, 25,
   41, 57, 69, 77, 76, 63, 39,  9,-20,-39,-43,-35,-19,  1, 20, 36,
   45, 43, 30,  8,-13,-26,-26,-15,  4, 25, 44, 58, 65, 61, 44, 17,
  -11,-32,-40,-35,-23, -7,  9, 21, 28, 24,  8,-17,-44,-64,-70,-64,
  -49,-30,-10,  6, 17, 17,  4,-19,-45,-67,-76,-72,-60,-42,-23, -6,
    7, 11,  3,-15,-35,-50,-52,-41,-20,  7, 35, 61, 82, 92, 88, 72,
   49, 28, 16, 15, 23, 35, 48, 59, 65, 63, 48, 23, -8,-36,-53,-56,
  -47,-31,-12,  8, 24, 33, 31, 17, -5,-25,-37,-37,-27,-11,  7, 24,
   37, 43, 37, 19, -8,-34,-52,-58,-53,-41,-25, -8,  7, 16, 15,  3,
  -18,-39,-52,-53,-44,-27, -6, 15, 33, 46, 47, 36, 14,-10,-29,-37,
  -35,-26,-12,  2, 16, 25, 25, 15, -4,-25,-40,-43,-35,-17,  4, 28,
   50, 68, 77, 73, 58, 37, 18,  8,  7, 13, 23, 33, 42, 47, 44, 31,
    7,-22,-46,-61,-64,-58,-46,-31,-15, -1,  7,  5, -8,-26,-43,-52,
  -51,-41,-27,-10,  6, 20, 29, 27, 14, -5,-24,-36,-38,-30,-17, -1,
   15, 31, 41, 43, 34, 18,  1,-11,-12, -5,  8, 23, 38, 51, 59, 59,
   47, 26,  2,-17,-28,-30,-25,-17, -9,  0,  7,  8, -1,-16,-35,-48,
  -51,-44,-28, -9, 11, 30, 47, 57, 57, 46, 28, 11,  1, -1,  2,  8,
   14, 19, 22, 20,  9,-11,-36,-60,-75,-80,-75,-64,-50,-35,-21, -9,
   -5, -9,-21,-33,-39,-36,-25, -9,  9, 26, 41, 52, 56, 50, 36, 19,
    5, -1,  3, 13, 25, 37, 47, 55, 58, 51, 37, 18,  1, -8, -6,  2,
   13, 25, 36, 43, 46, 40, 25,  3,-19,-34,-40,-38,-31,-23,-15, -9,
   -6, -9,-19,-36,-53,-65,-65,-55,-39,-20, -2, 15, 28, 34, 31, 19,
    2,-14,-22,-21,-14, -5,  4, 10, 14, 12,  3,-14,-36,-56,-68,-68,
  -59,-43,-25, -7,  9, 21, 26, 23, 12,  0, -8, -7,  4, 20, 38, 54,
   67, 75, 77, 69, 52, 31, 11,  0, -1,  7, 19, 31, 41, 48, 50, 45,
   30, 10,-10,-24,-26,-19, -5, 10, 23, 33, 38, 36, 23,  2,-23,-44,
  -57,-58,-52,-42,-33,-25,-21,-21,-30,-46,-67,-85,-94,-91,-76,-54,
  -30, -8, 11, 25, 31, 27, 13, -3,-15,-18,-11,  2, 19, 33, 44, 50,
   49, 38, 19, -6,-28,-40,-40,-29,-11,  8, 26, 41, 50, 50, 41, 23,
};
#endif
/* MotionServo only. Mechanical position uses 16384 counts/revolution.
 * 虚拟弹簧与阻尼共同输出 q 轴电流，机械行程和电流仍受安装参数约束。 */
enum {
  SERVO_CURRENT_TRAVEL_COUNTS = 32,  /* direct-current bench excursion, ~0.70 degrees */
  SERVO_CURRENT_SPEED_CPS = 3000,    /* independent early trip during a short pulse */
  SERVO_STALL_SPEED_CPS = 1000,    /* minimum slewed speed command, counts/s */
  SERVO_STALL_CURRENT_PCT = 90,    /* signed q command vs installed max current */
  SERVO_STALL_WINDOW_MS = 250,
  SERVO_STALL_SPAN = 8,            /* peak-to-peak unwrapped encoder counts */
  SERVO_UNWIND_CPS = 1000,         /* one extra encoder count per 1 ms */
  SERVO_RIPPLE_UNWIND_CPS = 1800,  /* only after reaching a compensated velocity target */
  SERVO_UNWIND_Q12 = 16,           /* unwind 3.9 mA/ms per extra 1000 counts/s */
  SERVO_CENTER_DEADBAND = 8,       /* counts */
  SERVO_SPRING_COUNTS_PER_MA = 32,
  SERVO_DAMPING_CPS_PER_MA = 128,
  SERVO_HAPTIC_MAX_MA = 50,
  SERVO_HAPTIC_SLEW_MA_S = 5000,
  SERVO_HAPTIC_TRAVEL = 4096      /* +/- 90 degrees from captured center */
};
#endif
