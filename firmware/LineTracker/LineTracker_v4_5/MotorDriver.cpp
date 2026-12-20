/* ============================================================================
 *  MotorDriver.cpp —— 干净直驱 + 可选死区跳过 L298N 驱动实现 (v4.5 基于 v4.3 标定固化版)
 * ----------------------------------------------------------------------------
 *  物理引脚映射（2026-12-20 实车架空 3 步实证，修复 D5/D6 与 D8-D11 交叉配对）：
 *    CH_A（逻辑槽 L，保持走 D6 使能以 100% 兼容 v4.3 寻迹与 GL/GR/P1~P4；实车为物理右轮）：
 *         EN=D6, IN1=D10, IN2=D11，前进 D10=LOW, D11=HIGH
 *    CH_B（逻辑槽 R，保持走 D5 使能以 100% 兼容 v4.3 寻迹与 GL/GR/P1~P4；实车为物理左轮）：
 *         EN=D5, IN1=D8,  IN2=D9， 前进 D8=HIGH, D9=LOW
 *
 *  实测验证通过的默认参数（v4.3 报告固化）：
 *    trimL=0, trimR=0, gainL=256, gainR=293, minPwm=38
 *    swapLR = false, invL = true, invR = true
 *    -> 新左轮走通道 A，前进 IN1=HIGH, IN2=LOW
 *    -> 新右轮走通道 B，前进 IN3=LOW,  IN4=HIGH
 * ==========================================================================*/

#include "MotorDriver.h"

namespace {
  // ★ 2026-12-20 实车架空 3 步实证（彻底修复 D5/D6 与 D8-D11 交叉配对导致单轮全死的 bug）：
  //   CH_A（逻辑槽 L，保持走 D6 使能以 100% 兼容 v4.3 寻迹与 GL/GR/P1~P4；实车为物理右轮）：
  //        EN=D6, IN1=D10, IN2=D11，正转 D10=LOW, D11=HIGH（invL=true 时 true!=true -> false）
  //   CH_B（逻辑槽 R，保持走 D5 使能以 100% 兼容 v4.3 寻迹与 GL/GR/P1~P4；实车为物理左轮）：
  //        EN=D5, IN1=D8,  IN2=D9， 正转 D8=HIGH, D9=LOW （invR=true 时 false!=true -> true）
  const uint8_t CH_A_EN           = 6;
  const uint8_t CH_A_IN1          = 10;
  const uint8_t CH_A_IN2          = 11;
  const bool    CH_A_OLD_FWD_HIGH = true;

  const uint8_t CH_B_EN           = 5;
  const uint8_t CH_B_IN1          = 8;
  const uint8_t CH_B_IN2          = 9;
  const bool    CH_B_OLD_FWD_HIGH = false;

  const uint16_t BRAKE_RELEASE_MS = 220;
  const uint8_t  COAST_DEADBAND   = 22; // 绝对值低于此值直接释放 0，不闷响发热
}

MotorDriver::MotorDriver()
  : _outL(0), _outR(0), _braking(false), _brakeStartMs(0)
{
  setDefaults();
}

void MotorDriver::setDefaults()
{
  // ★ v4.3 实测跑通标定值固化
  _cfg.trimL  = 0;
  _cfg.trimR  = 0;
  _cfg.gainL  = 256;
  _cfg.gainR  = 293;
  _cfg.minPwm = 38;
  // ★ 实车验证通过的方向配置（SW=0, IL=1, IR=1），开机即正确寻迹！
  _cfg.swapLR = false;
  _cfg.invL   = true;
  _cfg.invR   = true;
}

void MotorDriver::begin()
{
  pinMode(CH_A_IN1, OUTPUT);
  pinMode(CH_A_IN2, OUTPUT);
  pinMode(CH_A_EN,  OUTPUT);
  pinMode(CH_B_IN1, OUTPUT);
  pinMode(CH_B_IN2, OUTPUT);
  pinMode(CH_B_EN,  OUTPUT);
  coast();
}

uint8_t MotorDriver::mapDuty(uint8_t mag, uint8_t trim, uint16_t gain) const
{
  if (mag == 0) { return 0; }

  uint32_t eff = mag;
  if (_cfg.minPwm > 0) {
    if (mag < COAST_DEADBAND) { return 0; }
    if (eff < _cfg.minPwm)    { eff = _cfg.minPwm; }
  }

  uint32_t duty = eff + (uint32_t)trim;
  if (gain != 256) {
    duty = (duty * (uint32_t)gain + 128UL) / 256UL;
  }
  if (duty > 255UL) { duty = 255UL; }
  return (uint8_t)duty;
}

void MotorDriver::writeChannel(uint8_t pinGo, uint8_t pinBack, uint8_t pinEn,
                               int8_t dir, bool goHighOnForward, uint8_t duty)
{
  if (dir == 0 || duty == 0) {
    digitalWrite(pinGo,   LOW);
    digitalWrite(pinBack, LOW);
    analogWrite(pinEn,    0);
    return;
  }

  const bool forward  = (dir > 0);
  const bool goIsHigh = forward ? goHighOnForward : !goHighOnForward;

  digitalWrite(pinGo,   goIsHigh ? HIGH : LOW);
  digitalWrite(pinBack, goIsHigh ? LOW  : HIGH);
  analogWrite(pinEn,    duty);
}

void MotorDriver::drive(int16_t leftCmd, int16_t rightCmd)
{
  if (leftCmd  >  255) { leftCmd  =  255; }
  if (leftCmd  < -255) { leftCmd  = -255; }
  if (rightCmd >  255) { rightCmd =  255; }
  if (rightCmd < -255) { rightCmd = -255; }

  if (leftCmd == 0 && rightCmd == 0) {
    brake();
    return;
  }

  _braking = false;

  const int8_t  dirL = (leftCmd  > 0) ? +1 : ((leftCmd  < 0) ? -1 : 0);
  const int8_t  dirR = (rightCmd > 0) ? +1 : ((rightCmd < 0) ? -1 : 0);
  const uint8_t magL = (uint8_t)((leftCmd  < 0) ? -leftCmd  : leftCmd);
  const uint8_t magR = (uint8_t)((rightCmd < 0) ? -rightCmd : rightCmd);

  const uint8_t pwmL = mapDuty(magL, _cfg.trimL, _cfg.gainL);
  const uint8_t pwmR = mapDuty(magR, _cfg.trimR, _cfg.gainR);

  _outL = (int16_t)dirL * (int16_t)pwmL;
  _outR = (int16_t)dirR * (int16_t)pwmR;

  if (_cfg.swapLR) {
    const bool fwdHighL = ((!CH_B_OLD_FWD_HIGH) != _cfg.invL);
    const bool fwdHighR = ((!CH_A_OLD_FWD_HIGH) != _cfg.invR);
    writeChannel(CH_B_IN1, CH_B_IN2, CH_B_EN, dirL, fwdHighL, pwmL);
    writeChannel(CH_A_IN1, CH_A_IN2, CH_A_EN, dirR, fwdHighR, pwmR);
  } else {
    const bool fwdHighL = (CH_A_OLD_FWD_HIGH != _cfg.invL);
    const bool fwdHighR = (CH_B_OLD_FWD_HIGH != _cfg.invR);
    writeChannel(CH_A_IN1, CH_A_IN2, CH_A_EN, dirL, fwdHighL, pwmL);
    writeChannel(CH_B_IN1, CH_B_IN2, CH_B_EN, dirR, fwdHighR, pwmR);
  }
}

void MotorDriver::brake()
{
  _outL = 0;
  _outR = 0;
  digitalWrite(CH_A_IN1, LOW);
  digitalWrite(CH_A_IN2, LOW);
  digitalWrite(CH_B_IN1, LOW);
  digitalWrite(CH_B_IN2, LOW);
  analogWrite(CH_A_EN, 255);
  analogWrite(CH_B_EN, 255);
  _braking      = true;
  _brakeStartMs = millis();
}

void MotorDriver::coast()
{
  _outL    = 0;
  _outR    = 0;
  _braking = false;
  digitalWrite(CH_A_IN1, LOW);
  digitalWrite(CH_A_IN2, LOW);
  digitalWrite(CH_B_IN1, LOW);
  digitalWrite(CH_B_IN2, LOW);
  analogWrite(CH_A_EN, 0);
  analogWrite(CH_B_EN, 0);
}

void MotorDriver::service()
{
  if (_braking && (uint32_t)(millis() - _brakeStartMs) >= BRAKE_RELEASE_MS) {
    coast();
  }
}

void MotorDriver::setGains(uint16_t gl, uint16_t gr)
{
  if (gl < 150) { gl = 150; }
  if (gl > 400) { gl = 400; }
  if (gr < 150) { gr = 150; }
  if (gr > 400) { gr = 400; }
  _cfg.gainL = gl;
  _cfg.gainR = gr;
}

void MotorDriver::setTrims(uint8_t tl, uint8_t tr)
{
  if (tl > 80) { tl = 80; }
  if (tr > 80) { tr = 80; }
  _cfg.trimL = tl;
  _cfg.trimR = tr;
}

void MotorDriver::setMinPwm(uint8_t minPwm)
{
  if (minPwm > 110) { minPwm = 110; }
  _cfg.minPwm = minPwm;
}

void MotorDriver::setSwapLR(bool swap)
{
  _cfg.swapLR = swap;
}

void MotorDriver::setInvert(bool invL, bool invR)
{
  _cfg.invL = invL;
  _cfg.invR = invR;
}
