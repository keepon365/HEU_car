/* ============================================================================
 *  MotorDriver.h —— 独立左右轮深度平衡校准版 L298N 驱动模块 (v4.4)
 * ----------------------------------------------------------------------------
 *  专治“左右马达阻力差异极大”（如右轮阻力远大于左轮）：
 *    - 拆分左右轮独立死区/起转底限：minPwmL / minPwmR (0..140，默认 65/65)；
 *    - 放宽补偿范围：TL/TR 扩至 0..120，GL/GR 扩至 100..450 (256=1.00x)；
 *    - 新增 driveRaw() 裸 PWM 接口（绕过全部补偿与死区），用于精确测绘裸起转门槛；
 *    - 固化实车验证通过的方向映射：SW=0, IL=1, IR=1。
 * ==========================================================================*/

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>

struct MotorConfig {
  uint8_t  trimL;    // 左轮加法加力 (0..120，默认 0)
  uint8_t  trimR;    // 右轮加法加力 (0..120，默认 0)
  uint16_t gainL;    // 左轮倍率 (100..450，256=1.00x，默认 256)
  uint16_t gainR;    // 右轮倍率 (100..450，256=1.00x，默认 256)
  uint8_t  minPwmL;  // 左轮独立起转底限 (0..140，默认 65；0=关闭)
  uint8_t  minPwmR;  // 右轮独立起转底限 (0..140，默认 65；0=关闭)
  bool     swapLR;   // false: 实车验证正确映射（CH_A=新左轮, CH_B=新右轮）
  bool     invL;     // true:  180°掉头后左轮前进极性取反（实测默认）
  bool     invR;     // true:  180°掉头后右轮前进极性取反（实测默认）
};

class MotorDriver {
public:
  MotorDriver();

  void begin();
  void service();

  // 常规驱动（套用 MINL/MINR + TL/TR + GL/GR 补偿）：-255..+255
  void drive(int16_t leftCmd, int16_t rightCmd);

  // 裸 PWM 驱动（仅套用 SW/IL/IR 方向，完全绕过所有补偿与死区，用于测裸起转门槛）
  void driveRaw(int16_t leftRaw, int16_t rightRaw);

  // 主动短路刹车（220ms 后自动释放）
  void brake();

  // 完全断电释放
  void coast();

  MotorConfig       &config()       { return _cfg; }
  const MotorConfig &config() const { return _cfg; }
  void setDefaults();
  void setGains(uint16_t gl, uint16_t gr);
  void setTrims(uint8_t tl, uint8_t tr);
  void setMinPwm(uint8_t minL, uint8_t minR);
  void setSwapLR(bool swap);
  void setInvert(bool invL, bool invR);

  int16_t outLeft()  const { return _outL; }
  int16_t outRight() const { return _outR; }
  bool    isMoving() const { return (_outL != 0 || _outR != 0); }

private:
  uint8_t mapDuty(uint8_t mag, uint8_t minPwm, uint8_t trim, uint16_t gain) const;
  void    applyChannels(int8_t dirL, uint8_t pwmL, int8_t dirR, uint8_t pwmR);
  void    writeChannel(uint8_t pinGo, uint8_t pinBack, uint8_t pinEn,
                       int8_t dir, bool goHighOnForward, uint8_t duty);

  MotorConfig _cfg;
  int16_t     _outL;
  int16_t     _outR;
  bool        _braking;
  uint32_t    _brakeStartMs;
};

#endif // MOTOR_DRIVER_H
