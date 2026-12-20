/* ============================================================================
 *  MotorDriver.h —— 干净直驱版 L298N 驱动模块（含可选死区跳过，无隐形扣力）
 * ----------------------------------------------------------------------------
 *  设计原则：
 *    - v4.5 基于 v4.3 实车标定值固化默认值（TL=0, TR=0, GL=256, GR=293, MIN=38）；
 *    - 已固化实车验证通过的 180° 方向映射：SW=0, IL=1, IR=1；
 *    - 可选死区跳过 minPwm（默认 38，设 0 关闭）：
 *        |cmd| < 22        -> 0（干净释放不发热）
 *        22 <= |cmd| < min -> 抬至 minPwm（确保转弯内轮真正滚起来不卡顿）
 * ==========================================================================*/

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>

struct MotorConfig {
  uint8_t  trimL;   // 左轮加法加力 (0..80，默认 0)
  uint8_t  trimR;   // 右轮加法加力 (0..80，默认 0)
  uint16_t gainL;   // 左轮倍率 (150..400，256=1.00x，默认 256)
  uint16_t gainR;   // 右轮倍率 (150..400，256=1.00x，默认 293)
  uint8_t  minPwm;  // 死区跳过底限 (0..110，默认 38；0=关闭)
  bool     swapLR;  // false: 实车验证正确映射（CH_A=新左轮, CH_B=新右轮）
  bool     invL;    // true:  180°掉头后左轮前进极性取反（实测默认）
  bool     invR;    // true:  180°掉头后右轮前进极性取反（实测默认）
};

class MotorDriver {
public:
  MotorDriver();

  void begin();
  void service();

  // 独立左右轮有符号速度驱动：-255..+255
  void drive(int16_t leftCmd, int16_t rightCmd);

  // 主动短路刹车（220ms 后自动释放）
  void brake();

  // 完全断电释放
  void coast();

  MotorConfig       &config()       { return _cfg; }
  const MotorConfig &config() const { return _cfg; }
  void setDefaults();
  void setGains(uint16_t gl, uint16_t gr);
  void setTrims(uint8_t tl, uint8_t tr);
  void setMinPwm(uint8_t minPwm);
  void setSwapLR(bool swap);
  void setInvert(bool invL, bool invR);

  int16_t outLeft()  const { return _outL; }
  int16_t outRight() const { return _outR; }
  bool    isMoving() const { return (_outL != 0 || _outR != 0); }

private:
  uint8_t mapDuty(uint8_t mag, uint8_t trim, uint16_t gain) const;
  void    writeChannel(uint8_t pinGo, uint8_t pinBack, uint8_t pinEn,
                       int8_t dir, bool goHighOnForward, uint8_t duty);

  MotorConfig _cfg;
  int16_t     _outL;
  int16_t     _outR;
  bool        _braking;
  uint32_t    _brakeStartMs;
};

#endif // MOTOR_DRIVER_H
