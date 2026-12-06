/* ============================================================================
 *  ArmDriver.cpp —— 机械臂混合舵机（2×180° + 2×360°）非阻塞驱动实现
 * ==========================================================================*/

#include "ArmDriver.h"

ArmDriver::ArmDriver()
{
  _cfg.stepDeg         = 5;
  _cfg.stepMs          = 45;
  _cfg.overshootDeg    = 5;
  _cfg.overshootHoldMs = 120;
  _cfg.detachDelayMs   = 450;
  _cfg.brakeHoldMs     = 120;

  // B(底座): 360° 连续旋转，默认停后自动泄力，温柔速度偏移 120us
  _joints[ARM_BASE] = {
    'B', "Base(底座360°)", "J1/D2", 2, ARM_TYPE_360, true, ARM_ST_OFF, 0,
    90, 0, 180, 90, 90, 0, false,
    1500, 120, 1500, 0, 0
  };

  // S(右大臂): 180° 位置舵机，承重默认保持上力
  _joints[ARM_SHOULDER] = {
    'S', "Shoulder(右臂180°)", "J2/D7", 7, ARM_TYPE_180, false, ARM_ST_OFF, 0,
    90, 0, 180, 90, 90, 0, false,
    1500, 0, 1500, 0, 0
  };

  // E(左前臂): 180° 位置舵机，承重默认保持上力
  _joints[ARM_ELBOW] = {
    'E', "Elbow(左臂180°)", "J3/D12", 12, ARM_TYPE_180, false, ARM_ST_OFF, 0,
    90, 0, 180, 90, 90, 0, false,
    1500, 0, 1500, 0, 0
  };

  // G(夹爪): 360° 连续旋转，默认停后自动泄力，更低速偏移 100us 防拧爆爪子
  _joints[ARM_GRIPPER] = {
    'G', "Gripper(夹爪360°)", "J9/D3", 3, ARM_TYPE_360, true, ARM_ST_OFF, 0,
    60, 0, 180, 60, 60, 0, false,
    1500, 100, 1500, 0, 0
  };
}

void ArmDriver::begin(uint8_t pinBase, uint8_t pinShoulder,
                      uint8_t pinElbow, uint8_t pinGripper)
{
  _joints[ARM_BASE].pin     = pinBase;
  _joints[ARM_SHOULDER].pin = pinShoulder;
  _joints[ARM_ELBOW].pin    = pinElbow;
  _joints[ARM_GRIPPER].pin  = pinGripper;

  detachAll();
}

/* ---------------------------------------------------------------------------
 *  180° 位置轴内部辅助
 * -------------------------------------------------------------------------*/
uint8_t ArmDriver::clampToLimits(uint8_t idx, int16_t deg) const
{
  const ArmJointInfo &j = _joints[idx];
  if (deg < (int16_t)j.minDeg) { return j.minDeg; }
  if (deg > (int16_t)j.maxDeg) { return j.maxDeg; }
  return (uint8_t)deg;
}

void ArmDriver::writeDeg180(uint8_t idx, uint8_t deg)
{
  _joints[idx].curDeg = deg;
  _servos[idx].write(deg);
}

void ArmDriver::enterOvershootOrSettle(uint8_t idx, uint32_t now)
{
  ArmJointInfo &j = _joints[idx];

  if (_cfg.overshootDeg > 0 && j.moveDir != 0) {
    const int16_t rawOver = (int16_t)j.targetDeg
                          + (int16_t)j.moveDir * (int16_t)_cfg.overshootDeg;
    const uint8_t overDeg = clampToLimits(idx, rawOver);

    if (overDeg != j.targetDeg) {
      writeDeg180(idx, overDeg);
      j.state   = ARM_ST_OVERSHOOT;
      j.timerMs = now;
      return;
    }
  }

  writeDeg180(idx, j.targetDeg);
  j.state   = ARM_ST_SETTLE;
  j.timerMs = now;
}

bool ArmDriver::moveTo(uint8_t idx, int16_t rawDeg)
{
  if (idx >= ARM_JOINTS) { return false; }
  ArmJointInfo &j = _joints[idx];
  if (j.type != ARM_TYPE_180) { return false; } // 严禁对 360° 舵机发绝对角度

  const uint8_t target = clampToLimits(idx, rawDeg);
  const uint32_t now   = millis();

  // 首次激活：先写目标再 attach，防止猛甩
  if (!j.hasKnownPos) {
    j.targetDeg   = target;
    j.moveDir     = 0;
    j.curDeg      = target;
    j.hasKnownPos = true;
    _servos[idx].write(target);
    _servos[idx].attach(j.pin);
    j.state       = ARM_ST_SETTLE;
    j.timerMs     = now;
    return true;
  }

  if (j.state == ARM_ST_OFF) {
    _servos[idx].write(j.curDeg);
    _servos[idx].attach(j.pin);
  }

  j.targetDeg = target;

  if (target > j.curDeg)      { j.moveDir = +1; }
  else if (target < j.curDeg) { j.moveDir = -1; }
  else {
    j.moveDir = 0;
    writeDeg180(idx, target);
    j.state   = ARM_ST_SETTLE;
    j.timerMs = now;
    return true;
  }

  if (_cfg.stepDeg == 0 || _cfg.stepMs == 0) {
    enterOvershootOrSettle(idx, now);
    return true;
  }

  const uint8_t dist = (uint8_t)((target > j.curDeg) ? (target - j.curDeg)
                                                     : (j.curDeg - target));
  if (dist <= _cfg.stepDeg) {
    enterOvershootOrSettle(idx, now);
  } else {
    const uint8_t nextDeg = (uint8_t)((int16_t)j.curDeg
                                    + (int16_t)j.moveDir * (int16_t)_cfg.stepDeg);
    writeDeg180(idx, nextDeg);
    j.state   = ARM_ST_STEPPING;
    j.timerMs = now;
  }
  return true;
}

bool ArmDriver::kick(uint8_t idx, int8_t dir)
{
  if (idx >= ARM_JOINTS) { return false; }
  ArmJointInfo &j = _joints[idx];
  if (j.type != ARM_TYPE_180 || !j.hasKnownPos) { return false; }

  const uint32_t now = millis();
  if (j.state == ARM_ST_OFF) {
    _servos[idx].write(j.targetDeg);
    _servos[idx].attach(j.pin);
  }

  if (dir != 0)          { j.moveDir = (dir > 0) ? +1 : -1; }
  else if (j.moveDir == 0) { j.moveDir = +1; }

  enterOvershootOrSettle(idx, now);
  return true;
}

void ArmDriver::move180Mid()
{
  for (uint8_t i = 0; i < ARM_JOINTS; i++) {
    if (_joints[i].type == ARM_TYPE_180) {
      moveTo(i, _joints[i].safeMid);
    } else {
      stop360(i);
    }
  }
}

/* ---------------------------------------------------------------------------
 *  360° 连续旋转轴控制
 * -------------------------------------------------------------------------*/
void ArmDriver::writeUs360(uint8_t idx, uint16_t us)
{
  if (us < 500)  { us = 500; }
  if (us > 2500) { us = 2500; }
  _joints[idx].curUs = us;
  _servos[idx].writeMicroseconds(us);
}

bool ArmDriver::run360(uint8_t idx, int8_t dir, uint16_t durMs)
{
  if (idx >= ARM_JOINTS) { return false; }
  ArmJointInfo &j = _joints[idx];
  if (j.type != ARM_TYPE_360) { return false; }

  if (dir == 0) {
    return stop360(idx);
  }

  // 安全限时钳位：单次指令最长 3000ms，彻底防断连飞车
  if (durMs < 20)   { durMs = 20; }
  if (durMs > 3000) { durMs = 3000; }

  const int8_t d = (dir > 0) ? +1 : -1;
  int32_t us = (int32_t)j.stopUs + (int32_t)d * (int32_t)j.speedUs;
  if (us < 600)  { us = 600; }
  if (us > 2400) { us = 2400; }

  if (!_servos[idx].attached()) {
    _servos[idx].writeMicroseconds((uint16_t)us);
    _servos[idx].attach(j.pin);
  } else {
    _servos[idx].writeMicroseconds((uint16_t)us);
  }

  j.curUs    = (uint16_t)us;
  j.runDir   = d;
  j.runDurMs = durMs;
  j.state    = ARM_ST_RUN;
  j.timerMs  = millis();
  return true;
}

bool ArmDriver::stop360(uint8_t idx)
{
  if (idx >= ARM_JOINTS) { return false; }
  ArmJointInfo &j = _joints[idx];
  if (j.type != ARM_TYPE_360) { return false; }

  j.runDir   = 0;
  j.runDurMs = 0;

  if (!_servos[idx].attached()) {
    j.curUs = j.stopUs;
    j.state = ARM_ST_OFF;
    return true;
  }

  // 先写 stopUs 主动电刹车，再等 brakeHoldMs 决定泄力还是保持停转
  writeUs360(idx, j.stopUs);
  j.state   = ARM_ST_BRAKE;
  j.timerMs = millis();
  return true;
}

bool ArmDriver::set360Params(uint8_t idx, uint16_t stopUs, uint16_t speedUs)
{
  if (idx >= ARM_JOINTS) { return false; }
  ArmJointInfo &j = _joints[idx];
  if (j.type != ARM_TYPE_360) { return false; }

  if (stopUs < 1350)  { stopUs = 1350; }
  if (stopUs > 1650)  { stopUs = 1650; }
  if (speedUs < 20)   { speedUs = 20; }
  if (speedUs > 500)  { speedUs = 500; }

  j.stopUs  = stopUs;
  j.speedUs = speedUs;

  // 若当前处于停转保持态，立即更新中位脉宽，方便用户实时校准零漂
  if (j.state == ARM_ST_HOLD || j.state == ARM_ST_BRAKE) {
    writeUs360(idx, j.stopUs);
  } else if (j.state == ARM_ST_OFF) {
    j.curUs = j.stopUs;
  }
  return true;
}

/* ---------------------------------------------------------------------------
 *  泄力与急停
 * -------------------------------------------------------------------------*/
void ArmDriver::detachJoint(uint8_t idx)
{
  if (idx >= ARM_JOINTS) { return; }
  ArmJointInfo &j = _joints[idx];
  if (_servos[idx].attached()) {
    if (j.type == ARM_TYPE_360) {
      _servos[idx].writeMicroseconds(j.stopUs);
      j.curUs  = j.stopUs;
      j.runDir = 0;
    }
    _servos[idx].detach();
  }
  j.state   = ARM_ST_OFF;
  j.moveDir = 0;
  j.runDir  = 0;
}

void ArmDriver::detachAll()
{
  for (uint8_t i = 0; i < ARM_JOINTS; i++) {
    detachJoint(i);
  }
}

/* ---------------------------------------------------------------------------
 *  非阻塞主循环推进
 * -------------------------------------------------------------------------*/
bool ArmDriver::service()
{
  const uint32_t now = millis();
  bool changed = false;

  for (uint8_t i = 0; i < ARM_JOINTS; i++) {
    ArmJointInfo &j = _joints[i];

    switch (j.state) {
      case ARM_ST_OFF:
      case ARM_ST_HOLD:
        break;

      // ---- 180° 位置轴状态 ----
      case ARM_ST_STEPPING: {
        if ((uint32_t)(now - j.timerMs) < (uint32_t)_cfg.stepMs) { break; }
        j.timerMs = now;

        const uint8_t dist = (uint8_t)((j.targetDeg > j.curDeg)
                                       ? (j.targetDeg - j.curDeg)
                                       : (j.curDeg - j.targetDeg));
        if (_cfg.stepDeg == 0 || dist <= _cfg.stepDeg) {
          enterOvershootOrSettle(i, now);
        } else {
          const uint8_t nextDeg = (uint8_t)((int16_t)j.curDeg
                                          + (int16_t)j.moveDir * (int16_t)_cfg.stepDeg);
          writeDeg180(i, nextDeg);
        }
        changed = true;
        break;
      }

      case ARM_ST_OVERSHOOT: {
        if ((uint32_t)(now - j.timerMs) < (uint32_t)_cfg.overshootHoldMs) { break; }
        writeDeg180(i, j.targetDeg);
        j.state   = ARM_ST_SETTLE;
        j.timerMs = now;
        changed   = true;
        break;
      }

      case ARM_ST_SETTLE: {
        if ((uint32_t)(now - j.timerMs) < (uint32_t)_cfg.detachDelayMs) { break; }
        if (j.autoDetach) {
          _servos[i].detach();
          j.state   = ARM_ST_OFF;
          j.moveDir = 0;
        } else {
          j.state   = ARM_ST_HOLD;
          j.moveDir = 0;
        }
        changed = true;
        break;
      }

      // ---- 360° 连续轴状态 ----
      case ARM_ST_RUN: {
        if ((uint32_t)(now - j.timerMs) < (uint32_t)j.runDurMs) { break; }
        // 限时到期：自动切入电刹车，防止飞车
        j.runDir   = 0;
        j.runDurMs = 0;
        writeUs360(i, j.stopUs);
        j.state    = ARM_ST_BRAKE;
        j.timerMs  = now;
        changed    = true;
        break;
      }

      case ARM_ST_BRAKE: {
        if ((uint32_t)(now - j.timerMs) < (uint32_t)_cfg.brakeHoldMs) { break; }
        if (j.autoDetach) {
          _servos[i].detach();
          j.state = ARM_ST_OFF;
        } else {
          j.state = ARM_ST_HOLD;
        }
        changed = true;
        break;
      }
    }
  }

  return changed;
}

/* ---------------------------------------------------------------------------
 *  参数配置与辅助查询
 * -------------------------------------------------------------------------*/
void ArmDriver::setStepDeg(uint8_t deg)         { _cfg.stepDeg = (deg > 30) ? 30 : deg; }
void ArmDriver::setStepMs(uint16_t ms)          { _cfg.stepMs  = (ms > 300) ? 300 : ms; }
void ArmDriver::setOvershootDeg(uint8_t deg)    { _cfg.overshootDeg = (deg > 15) ? 15 : deg; }

void ArmDriver::setOvershootHoldMs(uint16_t ms)
{
  if (ms < 20)  { ms = 20; }
  if (ms > 600) { ms = 600; }
  _cfg.overshootHoldMs = ms;
}

void ArmDriver::setDetachDelayMs(uint16_t ms)
{
  if (ms < 100)  { ms = 100; }
  if (ms > 3000) { ms = 3000; }
  _cfg.detachDelayMs = ms;
}

void ArmDriver::setAutoDetach(uint8_t idx, bool enabled)
{
  if (idx >= ARM_JOINTS) { return; }
  ArmJointInfo &j = _joints[idx];
  j.autoDetach = enabled;
  if (enabled && j.state == ARM_ST_HOLD) {
    j.state   = (j.type == ARM_TYPE_360) ? ARM_ST_BRAKE : ARM_ST_SETTLE;
    j.timerMs = millis();
  }
}

bool ArmDriver::setLimits(uint8_t idx, uint8_t minDeg, uint8_t maxDeg)
{
  if (idx >= ARM_JOINTS || _joints[idx].type != ARM_TYPE_180) { return false; }
  if (minDeg > 180) { minDeg = 180; }
  if (maxDeg > 180) { maxDeg = 180; }
  if (minDeg > maxDeg) {
    uint8_t t = minDeg; minDeg = maxDeg; maxDeg = t;
  }
  _joints[idx].minDeg = minDeg;
  _joints[idx].maxDeg = maxDeg;
  return true;
}

int8_t ArmDriver::findByKey(char key) const
{
  if (key >= 'a' && key <= 'z') { key = (char)(key - 32); }
  for (uint8_t i = 0; i < ARM_JOINTS; i++) {
    if (_joints[i].key == key) { return (int8_t)i; }
  }
  return -1;
}

const char *ArmDriver::stateTag(ArmJointState st)
{
  switch (st) {
    case ARM_ST_OFF:       return "OFF";
    case ARM_ST_STEPPING:  return "MOVE";
    case ARM_ST_OVERSHOOT: return "OVER";
    case ARM_ST_SETTLE:    return "SETL";
    case ARM_ST_HOLD:      return "HOLD";
    case ARM_ST_RUN:       return "RUN";
    case ARM_ST_BRAKE:     return "BRAK";
    default:               return "?";
  }
}
