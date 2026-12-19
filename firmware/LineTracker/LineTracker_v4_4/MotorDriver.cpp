/* ============================================================================
 *  MotorDriver.cpp —— 独立左右轮深度平衡校准版 L298N 驱动实现 (v4.4)
 * ----------------------------------------------------------------------------
 *  物理引脚映射（实车 2026-12-19 实证）：
 *    物理通道 A：EN=D6, IN1=D8,  IN2=D9   (掉头180°后为新左轮)
 *    物理通道 B：EN=D5, IN3=D10, IN4=D11  (掉头180°后为新右轮)
 *
 *  实测验证通过的默认方向：swapLR = false, invL = true, invR = true
 * ==========================================================================*/

#include "MotorDriver.h"

namespace {
  const uint8_t CH_A_EN           = 6;
  const uint8_t CH_A_IN1          = 8;
  const uint8_t CH_A_IN2          = 9;
  const bool    CH_A_OLD_FWD_HIGH = false;

  const uint8_t CH_B_EN           = 5;
  const uint8_t CH_B_IN1          = 10;
  const uint8_t CH_B_IN2          = 11;
  const bool    CH_B_OLD_FWD_HIGH = true;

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
  _cfg.trimL   = 0;
  _cfg.trimR   = 0;
  _cfg.gainL   = 256;
  _cfg.gainR   = 256;
  _cfg.minPwmL = 65;
  _cfg.minPwmR = 65;
  // ★ 实车验证通过的方向配置（SW=0, IL=1, IR=1）
  _cfg.swapLR  = false;
  _cfg.invL    = true;
  _cfg.invR    = true;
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

uint8_t MotorDriver::mapDuty(uint8_t mag, uint8_t minPwm, uint8_t trim, uint16_t gain) const
{
  if (mag == 0) { return 0; }

  uint32_t eff = mag;
  if (minPwm > 0) {
    if (mag < COAST_DEADBAND) { return 0; }
    if (eff < minPwm)         { eff = minPwm; }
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

void MotorDriver::applyChannels(int8_t dirL, uint8_t pwmL, int8_t dirR, uint8_t pwmR)
{
  _braking = false;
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

  const int8_t  dirL = (leftCmd  > 0) ? +1 : ((leftCmd  < 0) ? -1 : 0);
  const int8_t  dirR = (rightCmd > 0) ? +1 : ((rightCmd < 0) ? -1 : 0);
  const uint8_t magL = (uint8_t)((leftCmd  < 0) ? -leftCmd  : leftCmd);
  const uint8_t magR = (uint8_t)((rightCmd < 0) ? -rightCmd : rightCmd);

  const uint8_t pwmL = mapDuty(magL, _cfg.minPwmL, _cfg.trimL, _cfg.gainL);
  const uint8_t pwmR = mapDuty(magR, _cfg.minPwmR, _cfg.trimR, _cfg.gainR);

  applyChannels(dirL, pwmL, dirR, pwmR);
}

void MotorDriver::driveRaw(int16_t leftRaw, int16_t rightRaw)
{
  if (leftRaw  >  255) { leftRaw  =  255; }
  if (leftRaw  < -255) { leftRaw  = -255; }
  if (rightRaw >  255) { rightRaw =  255; }
  if (rightRaw < -255) { rightRaw = -255; }

  if (leftRaw == 0 && rightRaw == 0) {
    brake();
    return;
  }

  const int8_t  dirL = (leftRaw  > 0) ? +1 : ((leftRaw  < 0) ? -1 : 0);
  const int8_t  dirR = (rightRaw > 0) ? +1 : ((rightRaw < 0) ? -1 : 0);
  const uint8_t pwmL = (uint8_t)((leftRaw  < 0) ? -leftRaw  : leftRaw);
  const uint8_t pwmR = (uint8_t)((rightRaw < 0) ? -rightRaw : rightRaw);

  applyChannels(dirL, pwmL, dirR, pwmR);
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
  if (gl < 100) { gl = 100; }
  if (gl > 450) { gl = 450; }
  if (gr < 100) { gr = 100; }
  if (gr > 450) { gr = 450; }
  _cfg.gainL = gl;
  _cfg.gainR = gr;
}

void MotorDriver::setTrims(uint8_t tl, uint8_t tr)
{
  if (tl > 120) { tl = 120; }
  if (tr > 120) { tr = 120; }
  _cfg.trimL = tl;
  _cfg.trimR = tr;
}

void MotorDriver::setMinPwm(uint8_t minL, uint8_t minR)
{
  if (minL > 140) { minL = 140; }
  if (minR > 140) { minR = 140; }
  _cfg.minPwmL = minL;
  _cfg.minPwmR = minR;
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
