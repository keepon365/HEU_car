/* ============================================================================
 *  ArmDriver.h —— 机械臂混合舵机非阻塞驱动模块（2×180° 位置 + 2×360° 连续）
 * ----------------------------------------------------------------------------
 *  硬件实况（ZYV6 扩展板）：
 *    [B] Base     (J1 / D2)  —— 360° 连续旋转舵机（无角度反馈，脉宽控方向/速度）
 *    [S] Shoulder (J2 / D7)  —— 180° 位置舵机（抗静摩擦：大步长缓动 + 过冲回拉）
 *    [E] Elbow    (J3 / D12) —— 180° 位置舵机（抗静摩擦：大步长缓动 + 过冲回拉）
 *    [G] Gripper  (J9 / D3)  —— 360° 连续旋转舵机（短脉冲/按住点动 + 看门狗防拧爆）
 *
 *  180° 位置轴核心策略：
 *    1) 大步长缓动（默认 5° / 45ms）：避开模拟舵机 1° 弱力死区
 *    2) 末端过冲回拉（默认 +5° 保持 120ms 再回拉）：冲破亚克力连杆静摩擦
 *    3) 软限位保护：普通移动与过冲均严格钳位在 [minDeg, maxDeg]
 *
 *  360° 连续旋转轴核心策略：
 *    1) writeMicroseconds() 驱动：stopUs(≈1500us) 停转，±speedUs 控制方向与转速
 *    2) 所有转动命令必须带限时 runMs（看门狗兜底），到点自动停转，绝不飞车拧断夹爪
 *    3) 停转后默认短暂制动 120ms 再自动 detach()，彻底消除零漂蠕动与堵转发热
 * ==========================================================================*/

#ifndef ARM_DRIVER_H
#define ARM_DRIVER_H

#include <Arduino.h>
#include <Servo.h>

enum ArmJointId : uint8_t {
  ARM_BASE     = 0,  // J1 -> D2   360° 底座
  ARM_SHOULDER = 1,  // J2 -> D7   180° 右侧大臂
  ARM_ELBOW    = 2,  // J3 -> D12  180° 左侧前臂
  ARM_GRIPPER  = 3,  // J9 -> D3   360° 前端夹爪
  ARM_JOINTS   = 4
};

enum ArmServoType : uint8_t {
  ARM_TYPE_180 = 0,  // 180° 位置舵机
  ARM_TYPE_360 = 1   // 360° 连续旋转舵机
};

enum ArmJointState : uint8_t {
  ARM_ST_OFF = 0,     // 已泄力 (detached)
  // 180° 专用阶段
  ARM_ST_STEPPING,    // 大步长缓动逼近中
  ARM_ST_OVERSHOOT,   // 末端过冲加力保持中
  ARM_ST_SETTLE,      // 已回拉到目标角，等待稳定/泄力
  ARM_ST_HOLD,        // 稳态上力保持
  // 360° 专用阶段
  ARM_ST_RUN,         // 限时连续旋转中（到点自动刹车）
  ARM_ST_BRAKE        // 已写 stopUs 制动，等待自动泄力或保持停转
};

struct ArmMotionConfig {
  uint8_t  stepDeg;         // 180° 大步长角度（0 = 直达，默认 5°）
  uint16_t stepMs;          // 180° 步进间隔（ms，0 = 直达，默认 45ms）
  uint8_t  overshootDeg;    // 180° 末端过冲角度（0 = 关闭，默认 5°）
  uint16_t overshootHoldMs; // 180° 过冲保持时长（ms，默认 120ms）
  uint16_t detachDelayMs;   // 180° 到位自动泄力延时（ms，默认 450ms）
  uint16_t brakeHoldMs;     // 360° 刹车停稳后再泄力的保持时长（ms，默认 120ms）
};

struct ArmJointInfo {
  char          key;         // 'B' / 'S' / 'E' / 'G'
  const char   *name;        // 显示名称
  const char   *portLabel;   // ZYV6 丝印
  uint8_t       pin;         // Arduino 引脚
  ArmServoType  type;        // 180° 或 360°
  bool          autoDetach;  // 停稳后是否自动泄力
  ArmJointState state;       // 当前状态机阶段
  uint32_t      timerMs;     // 阶段计时器

  // ---- 180° 位置轴字段 ----
  uint8_t       safeMid;     // 参考中位角
  uint8_t       minDeg;      // 软限位下限
  uint8_t       maxDeg;      // 软限位上限
  uint8_t       curDeg;      // 当前输出角度
  uint8_t       targetDeg;   // 最终目标角度
  int8_t        moveDir;     // 移动方向 (-1 / 0 / +1)
  bool          hasKnownPos; // 上电后是否已有已知基准位

  // ---- 360° 连续轴字段 ----
  uint16_t      stopUs;      // 停转中位脉宽（默认 1500us）
  uint16_t      speedUs;     // 转动脉宽偏移量（默认 100~120us）
  uint16_t      curUs;       // 当前输出脉宽
  int8_t        runDir;      // 当前旋转方向 (-1 / 0 / +1)
  uint16_t      runDurMs;    // 本次限时转动时长 (ms)
};

class ArmDriver {
public:
  ArmDriver();

  void begin(uint8_t pinBase = 2, uint8_t pinShoulder = 7,
             uint8_t pinElbow = 12, uint8_t pinGripper = 3);

  // 非阻塞主循环推进；任一轴状态或输出变化时返回 true
  bool service();

  // ---- 180° 位置轴接口（对 360° 轴自动拒绝，返回 false 防误操）----
  bool moveTo(uint8_t idx, int16_t rawDeg);
  bool kick(uint8_t idx, int8_t dir = 0);
  void move180Mid(); // 仅 180° 轴回中位，360° 轴安全停转

  // ---- 360° 连续轴接口（对 180° 轴自动拒绝，返回 false 防误操）----
  // dir: -1 / +1 / 0(停); durMs: 本次最多转多久（自动钳位 20~3000ms，看门狗兜底）
  bool run360(uint8_t idx, int8_t dir, uint16_t durMs);
  bool stop360(uint8_t idx);
  bool set360Params(uint8_t idx, uint16_t stopUs, uint16_t speedUs);

  // ---- 通用安全控制 ----
  void detachJoint(uint8_t idx);
  void detachAll();

  // ---- 策略配置（实时生效）----
  void setStepDeg(uint8_t deg);
  void setStepMs(uint16_t ms);
  void setOvershootDeg(uint8_t deg);
  void setOvershootHoldMs(uint16_t ms);
  void setDetachDelayMs(uint16_t ms);
  void setAutoDetach(uint8_t idx, bool enabled);
  bool setLimits(uint8_t idx, uint8_t minDeg, uint8_t maxDeg);

  // ---- 状态查询 ----
  const ArmMotionConfig &config() const { return _cfg; }
  const ArmJointInfo    &joint(uint8_t idx) const { return _joints[idx]; }
  int8_t                 findByKey(char key) const;
  static const char     *stateTag(ArmJointState st);

private:
  uint8_t clampToLimits(uint8_t idx, int16_t deg) const;
  void    enterOvershootOrSettle(uint8_t idx, uint32_t now);
  void    writeDeg180(uint8_t idx, uint8_t deg);
  void    writeUs360(uint8_t idx, uint16_t us);

  ArmMotionConfig _cfg;
  ArmJointInfo    _joints[ARM_JOINTS];
  Servo           _servos[ARM_JOINTS];
};

#endif // ARM_DRIVER_H
