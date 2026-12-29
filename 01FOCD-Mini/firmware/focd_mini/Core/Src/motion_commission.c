#include "motion_commission.h"
#include "mini_recital.h"
#include "motion_supply_config.h"
#include <stddef.h>

bool MotionCommission_Config(const MotionCommission *p,RuntimeConfig *out)
{
  if(!out)return false;
  *out=(RuntimeConfig){0};
  if(!p || p->version!=COMMISSION_VERSION || p->verified!=COMMISSION_ALL ||
      p->vdda_mv<3000 || p->vdda_mv>3550 ||
      (p->gain_mv_a!=150 && p->gain_mv_a!=300 && p->gain_mv_a!=600 && p->gain_mv_a!=1200) ||
      p->zero_u<1920 || p->zero_u>2176 || p->zero_v<1920 || p->zero_v>2176 ||
      p->zero_w<1920 || p->zero_w>2176 || p->pole_pairs!=RECITAL_POLE_PAIRS ||
      p->electrical_zero>=16384 || !p->encoder_direction || p->encoder_direction>2 ||
      !p->current_direction || p->current_direction>2 ||
      p->bus_min_mv<MOTION_SUPPLY_2S_MIN_MV || p->bus_max_mv>MOTION_SUPPLY_ABSOLUTE_MAX_MV || p->bus_min_mv>=p->bus_max_mv ||
      p->phase_limit_ma==0 || p->phase_limit_ma>200 || p->residual_limit_ma>p->phase_limit_ma ||
      p->voltage_limit_mv==0 || p->voltage_limit_mv>400 || p->max_delta==0 || p->max_delta>128 ||
      p->guard_ticks<90 || p->guard_ticks>200 || p->kp_q12>32768 || p->ki_q12>4096 ||
      p->outer.max_current>p->phase_limit_ma)return false;
  RuntimeConfig c={.calibration_valid=true,.motion=p->outer,
    .adc={(uint16_t)p->vdda_mv,(uint16_t)p->gain_mv_a,
          {(uint16_t)p->zero_u,(uint16_t)p->zero_v,(uint16_t)p->zero_w},p->current_direction==1?1:-1},
    .foc={.zero_count=(uint16_t)p->electrical_zero,.pole_pairs=(uint8_t)p->pole_pairs,
          .direction=p->encoder_direction==1?1:-1,.max_delta_count=(uint16_t)p->max_delta,
          .min_bus_mv=(uint16_t)p->bus_min_mv,.max_bus_mv=(uint16_t)p->bus_max_mv,
          .max_current_ma=(uint16_t)p->phase_limit_ma,.max_residual_ma=(uint16_t)p->residual_limit_ma,
          .max_voltage_mv=(uint16_t)p->voltage_limit_mv,.guard_ticks=(uint16_t)p->guard_ticks,
          .kp_q12=(uint16_t)p->kp_q12,.ki_step_q12=(uint16_t)p->ki_q12}};
  MotorMotion outer;
  MiniFoc current;
  if(MotorMotion_Init(&outer,&c.motion)!=MOT_OK || MiniFoc_Init(&current,&c.foc)!=MINI_FOC_OK)
    return false;
  *out=c;return true;
}
