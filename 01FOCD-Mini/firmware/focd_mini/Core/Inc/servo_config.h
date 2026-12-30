#ifndef SERVO_CONFIG_H
#define SERVO_CONFIG_H
/* MotionServo only. Mechanical position uses 16384 counts/revolution.
 * 虚拟弹簧与阻尼共同输出 q 轴电流，机械行程和电流仍受安装参数约束。 */
enum {
  SERVO_UNWIND_CPS = 1000,         /* one extra encoder count per 1 ms */
  SERVO_UNWIND_Q12 = 16,           /* unwind 3.9 mA/ms per extra 1000 counts/s */
  SERVO_CENTER_DEADBAND = 8,       /* counts */
  SERVO_SPRING_COUNTS_PER_MA = 32,
  SERVO_DAMPING_CPS_PER_MA = 128,
  SERVO_HAPTIC_MAX_MA = 50,
  SERVO_HAPTIC_SLEW_MA_S = 5000,
  SERVO_HAPTIC_TRAVEL = 4096      /* +/- 90 degrees from captured center */
};
#endif
