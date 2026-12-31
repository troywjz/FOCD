#ifndef SERVO_CONFIG_H
#define SERVO_CONFIG_H
#include <stdint.h>
#ifndef FOCD_SERVO_RIPPLE_MA
#define FOCD_SERVO_RIPPLE_MA 0
#endif
#if FOCD_SERVO_RIPPLE_MA < 0 || FOCD_SERVO_RIPPLE_MA > 40
#error "Velocity ripple compensation outside the bench range"
#endif
/* Bench fit in the commissioned mechanical encoder coordinate. Keep
 * disabled for other installations unless the map is re-identified. */
#define SERVO_RIPPLE_ZERO_COUNT 398U /* commissioned installation identity, counts */
/* 16 equally spaced mechanical sectors, signed encoder counts, periodic.
 * Rounded fit of -30 - 37 sin(theta) - 8 cos(theta) - 7 sin(2 theta).
 * 仅用于本台架前馈相位，换装编码器或电机后重新辨识。 */
#define SERVO_RIPPLE_TRIM_COUNTS {-38,-57,-69,-72,-67,-56,-44,-32,-22,-13,-5,2,7,6,-2,-18}
#define SERVO_RIPPLE_TAPER_CPS 1000 /* Excess speed at which to reduce assist */
/* Even orders repeat every half turn. Coefficients (order, cosine mA,
 * sine mA) are (12,9,-3), (14,24,-2), (24,-13,11), (36,14,10), (84,-37,1).
 * Sample the sum at pi*i/256, round to mA, then clip after interpolation.
 * 实测拟合，去掉直流和方向偏置。仅限此台架，幅度由构建选项限制。 */
#if FOCD_SERVO_RIPPLE_MA
static const int8_t servo_ripple_table[256]={
   -3, 21, 60, 77, 55, 11,-17,-10, 19, 34, 16,-22,-47,-36, -3, 17,
    0,-43,-77,-75,-46,-21,-26,-53,-69,-49,  2, 48, 59, 37, 13, 17,
   45, 70, 60, 20,-21,-28,  0, 34, 41, 17,-12,-13, 16, 49, 52, 18,
  -25,-43,-24,  6, 13,-12,-47,-57,-32,  5, 18, -6,-47,-67,-50,-16,
    3,-10,-37,-43,-11, 42, 76, 72, 42, 21, 31, 59, 70, 44, -5,-41,
  -38, -6, 19, 13,-18,-40,-30,  6, 34, 25,-13,-47,-48,-18, 12, 12,
  -17,-43,-37, -1, 34, 36,  4,-33,-41,-16, 15, 21, -3,-30,-27, 12,
   58, 76, 56, 22,  7, 23, 46, 43,  5,-44,-68,-52,-17,  1,-13,-42,
  -51,-25, 16, 37, 21,-17,-38,-24, 13, 37, 27, -3,-21, -4, 35, 60,
   46,  5,-29,-28, -1, 20, 10,-23,-46,-33,  9, 47, 50, 20,-11,-14,
    9, 28, 15,-28,-69,-75,-45, -8,  4,-15,-37,-31,  6, 47, 58, 32,
   -3,-14, 11, 46, 57, 34,  1, -9, 14, 48, 57, 27,-19,-47,-38,-11,
   -1,-23,-57,-70,-44,  3, 33, 25, -6,-27,-16, 14, 29,  8,-34,-63,
  -52,-13, 21, 23,  0,-15,  2, 44, 76, 71, 35,  1, -1, 27, 53, 49,
   15,-18,-20,  8, 35, 29,-12,-56,-71,-52,-26,-24,-51,-78,-75,-34,
   15, 38, 23, -5,-12, 11, 43, 48, 18,-23,-40,-18, 23, 45, 34,  6,
};
#endif
/* MotionServo only. Mechanical position uses 16384 counts/revolution.
 * 虚拟弹簧与阻尼共同输出 q 轴电流，机械行程和电流仍受安装参数约束。 */
enum {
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
