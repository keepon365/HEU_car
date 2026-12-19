/* ============================================================================
 *  HEU_car —— 四路寻迹与左右轮平衡专调二合一固件 (LineTracker v4.4)
 * ----------------------------------------------------------------------------
 *  ★ 硬件接口铁律（已实测跑通锁定，严禁擅自改动！）：
 *    - 探头接口 100% 沿用 v4.1 跑通映射：{ 4(D4), A0(TR), A4(红外), A1(EC) }，黑线=LOW
 *    - 电机方向 100% 固化实测正确值：SW=0, IL=1, IR=1
 *    - 红色按键 S1=A2（外接 4.7K 下拉，INPUT，按下=HIGH）
 *
 *  v4.4 相对 v4.3 的核心升级（专治右轮阻力比左轮高很多、快速调平直行）：
 *    1. 拆分独立左右轮起转底限 MINL / MINR (0..140)，互不拖累；
 *    2. 大幅放宽补偿区间：TL/TR 扩至 0..120，GL/GR 扩至 100..450 (256=1.00x)；
 *    3. 新增 `RAWDRV <L> <R> <ms>` 裸 PWM 驱动（完全绕过全部补偿与死区），
 *       配合工作台一键测出左/右轮各自的真实裸起转门槛；
 *    4. 新增 `RUNS <spd> <ms>` 指定速度档位定时直跑（慢/巡航/中/快一键对比），
 *       调平后直接点「存盘 (W)」即可无缝带着平衡参数上黑线跑全程！
 * ==========================================================================*/

#include <Arduino.h>
#include <EEPROM.h>
#include "MotorDriver.h"

/* ---- ★ 探头引脚定义（锁定 v4.1 实测跑通版本，严禁擅改！）---- */
const uint8_t PIN_X3 = A4;
const uint8_t TRACK_PINS[4] = {
  4,      // 最左 (D4 PJ1)
  A0,     // 中左 (CSB1-TR)
  PIN_X3, // 中右 (红外口 A4)
  A1      // 最右 (CSB1-EC)
};

const uint8_t PIN_S1   = A2;  // 红色按键 S1（外接 4.7K 下拉，按下为 HIGH）
const uint8_t PIN_BUZZ = A3;  // 蜂鸣器（软件方波）
const uint8_t PIN_LED  = 13;  // 板载指示灯

/* ---- 状态机与历史区定义 ---- */
enum TrackState : uint8_t {
  ST_IDLE = 0,       // 待机（停稳，等待 S1 或电脑指令）
  ST_WAIT_START,     // 按下 S1 后等待 3s 倒计时
  ST_TRACK,          // 正常自动寻迹（监听停点）
  ST_PAUSE,          // 到达停点 1..4，驻留等待 3s
  ST_LEAVE_STOP,     // 离开当前停点横线（抢跑 -> 预调转向 -> 直行脱线遇1000/0001或兜底）
  ST_DONE,           // 遇到第 5 个停点，任务完成停稳（再按 S1 重新开始）
  ST_MANUAL          // 工作台手动调试 / 多速直跑 / 裸测 / 原地停点演练
};

enum LastZone : uint8_t {
  ZONE_CENTER = 0,
  ZONE_SOFT_L,
  ZONE_SOFT_R,
  ZONE_TURN_L,
  ZONE_TURN_R
};

/* ---- 全部可调参数（持久化存 EEPROM）---- */
struct TrackConfig {
  uint8_t  baseSpeed;      // 中央走廊直行速度 SPD (50..200, 默认 100)
  uint8_t  softOut;        // 1100/0011 轻柔修正外轮 S1O (60..230, 默认 128)
  int16_t  softIn;         // 1100/0011 轻柔修正内轮 S1I (-150..180, 默认 78)
  uint8_t  turnOut;        // 1000/0001 温和转向外轮 S2O (60..240, 默认 152)
  int16_t  turnIn;         // 1000/0001 温和转向内轮 S2I (-150..180, 默认 65)
  uint16_t ctrlPeriodMs;   // 寻迹决策窗口周期 DT ms (20..150, 默认 50)
  uint8_t  minHitFrames;   // 窗口内有效压黑最少命中帧数 HIT (1..8, 默认 2)
  uint8_t  whiteMode;      // 0000 策略 WMOD: 1=走廊直行/弯道续转(默认), 0=一律直行
  uint8_t  kickPwm;        // 静止/停点再起步破静摩脉冲力度 KICK (80..230, 默认 155)
  uint16_t kickMs;         // 破静摩脉冲时长 KMS ms (0..400, 默认 150)
  uint16_t leaveMaxMs;     // 离点彻底脱线后直行兜底超时 LVMS ms (0=仅等1000/0001, 默认 1400)
  uint16_t waitStartMs;    // 按 S1 后启动等待时长 WMS ms (默认 3000)
  uint16_t stopPauseMs;    // 停点停留时长 PMS ms (默认 3000)
  uint8_t  stopTarget;     // 目标停点总数 TGT (默认 5)
  uint8_t  stopMinProbes;  // 停点最少压黑路数 MINP (3 或 4, 默认 3)
  uint16_t stopConfirmMs;  // 停点横线漏桶确认阈值 CFMS ms (默认 40)
  uint16_t lostTimeoutMs;  // 持续全白自动停机保护 LOST ms (0=关闭, 默认 2500)
  bool     blackIsLow;     // true: 压黑线=LOW(0)（实测默认）; false: 黑线=HIGH(1)
  bool     buzzerOn;       // true: 蜂鸣器提示音开

  // 方案 1：前 4 个停点再起步预调转向（索引 0..3 对应停点 1..4）
  int8_t   stopTurnDir[4]; // -1=左转, 0=关闭(纯直行), +1=右转
  uint16_t stopTurnMs[4];  // 预调转向时长 ms (0..1000, 默认 200)
  uint8_t  leaveTurnOut;   // 预调转向外轮力度 LTO (80..240, 默认 165)
  int16_t  leaveTurnIn;    // 预调转向内轮力度 LTI (-150..180, 默认 45)

  // 方案 2：起步单轮提前启动补偿（治右轮阻力大起步右偏）
  uint8_t  leadSide;       // 0=关闭, 1=左轮先启, 2=右轮先启 (默认 0=关闭)
  uint16_t leadMs;         // 提前启动时长 ms (0..250, 默认 60)
  uint8_t  leadPwm;        // 提前启动力度 PWM (80..230, 默认 165)
};

/* ---- EEPROM 存档结构（v11: 独立 MINL/MINR + 大范围补偿）---- */
const int      EE_BASE_ADDR = 32;
const uint16_t EE_MAGIC     = 0x544Cu;
const uint8_t  EE_VERSION   = 11;

struct EePayload {
  uint16_t    magic;
  uint8_t     version;
  MotorConfig motorCfg;
  TrackConfig trackCfg;
  uint8_t     checksum;
};

/* ---- 全局对象与状态 ---- */
MotorDriver motor;
TrackConfig cfg;

TrackState  state            = ST_IDLE;
uint32_t    stateStartMs     = 0;
uint8_t     stopCount        = 0;

// 传感器实时采样 & 5ms 窗口直方图统计（与 v4.1 一致）
uint8_t  rawMask             = 0;
uint8_t  blkMask             = 0;
uint8_t  filteredMask        = 0;
uint8_t  winHist[16];
uint16_t winSamples          = 0;
uint32_t lastSample5Ms       = 0;

int8_t   curErr              = 0;
LastZone lastZone            = ZONE_CENTER;
int16_t  lastDriveL          = 100;
int16_t  lastDriveR          = 100;

uint32_t lastTick10Ms        = 0;
uint32_t lastCtrlMs          = 0;
uint32_t launchMs            = 0;
uint16_t stopBucketMs        = 0;
uint32_t lostStartMs         = 0;

// 起步序列缓存（抢跑 -> 停点预调 -> Kick）
uint16_t activeLeadMs        = 0;
uint8_t  activeLeadSide      = 0;
int8_t   activeTurnDir       = 0;
uint16_t activeTurnMs        = 0;
bool     activeUseKick       = false;
bool     launchSeqActive     = false;

// 离点阶段状态
bool     leaveBarCleared     = false;
uint32_t leaveClearStartMs   = 0;
uint32_t leaveClearedAtMs    = 0;
const uint16_t LEAVE_CLEAR_CONFIRM_MS = 120;

uint8_t  lastCountdownSec    = 0;

// S1 按键消抖状态（外接 4.7K 下拉，按下 = HIGH）
bool     s1RawPrev           = false;
bool     s1Stable            = false;
uint32_t s1BounceMs          = 0;

// 手动调试 / 多速直跑 / 裸测 / 原地停点演练模式状态
bool     manualTimed         = false;
uint32_t manualExpireMs      = 0;
int16_t  manualL             = 0;
int16_t  manualR             = 0;
bool     manualUseLaunch     = false;
bool     manualRawMode       = false; // true: 绕过补偿直接输出裸 PWM

// 遥测流控（10 段单行 <=52B < UNO 63B 串口缓冲，零阻塞）
bool     telemetryOn         = true;
uint32_t lastTelMs           = 0;
const uint16_t TEL_INTERVAL_MS = 80;

char     cmdBuf[48];
uint8_t  cmdLen              = 0;

/* ============================================================================
 *  非阻塞蜂鸣器（A3，软件方波，不用 tone()）
 * ==========================================================================*/
struct BuzzNote { uint16_t freq; uint16_t ms; };

uint8_t     calcChecksum(const EePayload &p);
const char *stateName(TrackState st);
void        buzzPlay(const BuzzNote *seq, uint8_t n);

const BuzzNote SEQ_TICK[]    PROGMEM = { { 1200, 45 } };
const BuzzNote SEQ_LAUNCH[]  PROGMEM = { { 1400, 70 }, { 0, 25 }, { 1900, 110 } };
const BuzzNote SEQ_STOP_PT[] PROGMEM = { { 1600, 65 }, { 0, 35 }, { 1600, 65 } };
const BuzzNote SEQ_DONE[]    PROGMEM = { { 1300, 80 }, { 0, 30 }, { 1650, 80 }, { 0, 30 }, { 2100, 180 } };
const BuzzNote SEQ_ABORT[]   PROGMEM = { { 520, 180 } };
const BuzzNote SEQ_ALARM[]   PROGMEM = { { 900, 120 }, { 0, 60 }, { 600, 180 } };

const BuzzNote *buzzSeq    = nullptr;
uint8_t         buzzLen    = 0;
uint8_t         buzzPos    = 0;
uint16_t        buzzHalfUs = 0;
uint32_t        buzzEndUs  = 0;
uint32_t        buzzTogUs  = 0;
bool            buzzHigh   = false;

static inline uint16_t readNoteFreq(const BuzzNote *p, uint8_t i)
{
  return pgm_read_word((const uint16_t *)p + (uint16_t)i * 2u);
}

static inline uint16_t readNoteMs(const BuzzNote *p, uint8_t i)
{
  return pgm_read_word((const uint16_t *)p + (uint16_t)i * 2u + 1u);
}

void buzzPlay(const BuzzNote *seq, uint8_t n)
{
  if (!cfg.buzzerOn || n == 0) { return; }
  buzzSeq = seq;
  buzzLen = n;
  buzzPos = 0;
  const uint32_t nowUs = micros();
  const uint16_t f0    = readNoteFreq(seq, 0);
  buzzEndUs  = nowUs + (uint32_t)readNoteMs(seq, 0) * 1000UL;
  buzzHalfUs = (f0 == 0) ? 0 : (uint16_t)(500000UL / f0);
  buzzTogUs  = nowUs;
  buzzHigh   = false;
  digitalWrite(PIN_BUZZ, LOW);
}

void serviceBuzzer()
{
  if (!buzzSeq) { return; }
  const uint32_t nowUs = micros();
  if ((int32_t)(nowUs - buzzEndUs) >= 0) {
    digitalWrite(PIN_BUZZ, LOW);
    buzzHigh = false;
    buzzPos++;
    if (buzzPos >= buzzLen) {
      buzzSeq    = nullptr;
      buzzHalfUs = 0;
      return;
    }
    const uint16_t f = readNoteFreq(buzzSeq, buzzPos);
    buzzEndUs  = nowUs + (uint32_t)readNoteMs(buzzSeq, buzzPos) * 1000UL;
    buzzHalfUs = (f == 0) ? 0 : (uint16_t)(500000UL / f);
    buzzTogUs  = nowUs;
    return;
  }
  if (buzzHalfUs == 0) { return; }
  if ((int32_t)(nowUs - buzzTogUs) >= 0) {
    buzzHigh = !buzzHigh;
    digitalWrite(PIN_BUZZ, buzzHigh ? HIGH : LOW);
    buzzTogUs = nowUs + buzzHalfUs;
  }
}

/* ============================================================================
 *  默认配置与 EEPROM 持久化
 * ==========================================================================*/
void setTrackDefaults()
{
  cfg.baseSpeed      = 100;
  cfg.softOut        = 128;
  cfg.softIn         = 78;
  cfg.turnOut        = 152;
  cfg.turnIn         = 65;
  cfg.ctrlPeriodMs   = 50;
  cfg.minHitFrames   = 2;
  cfg.whiteMode      = 1;
  cfg.kickPwm        = 155;
  cfg.kickMs         = 150;
  cfg.leaveMaxMs     = 1400;
  cfg.waitStartMs    = 3000;
  cfg.stopPauseMs    = 3000;
  cfg.stopTarget     = 5;
  cfg.stopMinProbes  = 3;
  cfg.stopConfirmMs  = 40;
  cfg.lostTimeoutMs  = 2500;
  cfg.blackIsLow     = true;
  cfg.buzzerOn       = true;

  cfg.stopTurnDir[0] = +1;
  cfg.stopTurnDir[1] = -1;
  cfg.stopTurnDir[2] = +1;
  cfg.stopTurnDir[3] = -1;
  cfg.stopTurnMs[0]  = 200;
  cfg.stopTurnMs[1]  = 200;
  cfg.stopTurnMs[2]  = 200;
  cfg.stopTurnMs[3]  = 200;
  cfg.leaveTurnOut   = 165;
  cfg.leaveTurnIn    = 45;

  cfg.leadSide       = 0;
  cfg.leadMs         = 60;
  cfg.leadPwm        = 165;
}

uint8_t calcChecksum(const EePayload &p)
{
  const uint8_t *bytes = (const uint8_t *)&p;
  const size_t   len   = sizeof(EePayload) - 1;
  uint8_t acc = 0x5Au;
  for (size_t i = 0; i < len; i++) {
    acc ^= bytes[i];
    acc = (uint8_t)((acc << 1) | (acc >> 7));
  }
  return acc;
}

bool loadFromEeprom()
{
  EePayload p;
  EEPROM.get(EE_BASE_ADDR, p);
  if (p.magic != EE_MAGIC || p.version != EE_VERSION) { return false; }
  if (calcChecksum(p) != p.checksum) { return false; }

  if (p.motorCfg.gainL < 100 || p.motorCfg.gainL > 450) { return false; }
  if (p.motorCfg.gainR < 100 || p.motorCfg.gainR > 450) { return false; }
  if (p.motorCfg.trimL > 120 || p.motorCfg.trimR > 120) { return false; }
  if (p.motorCfg.minPwmL > 140 || p.motorCfg.minPwmR > 140) { return false; }
  if (p.trackCfg.baseSpeed < 50 || p.trackCfg.baseSpeed > 220) { return false; }
  if (p.trackCfg.ctrlPeriodMs < 20 || p.trackCfg.ctrlPeriodMs > 200) { return false; }
  if (p.trackCfg.minHitFrames < 1 || p.trackCfg.minHitFrames > 10) { return false; }
  if (p.trackCfg.stopTarget < 1 || p.trackCfg.stopTarget > 10) { return false; }
  if (p.trackCfg.leadSide > 2) { return false; }

  motor.config() = p.motorCfg;
  cfg            = p.trackCfg;
  return true;
}

void saveToEeprom()
{
  EePayload p;
  p.magic    = EE_MAGIC;
  p.version  = EE_VERSION;
  p.motorCfg = motor.config();
  p.trackCfg = cfg;
  p.checksum = calcChecksum(p);
  EEPROM.put(EE_BASE_ADDR, p);
}

void clearEeprom()
{
  EEPROM.write(EE_BASE_ADDR, 0x00);
  EEPROM.write(EE_BASE_ADDR + 1, 0x00);
}

/* ============================================================================
 *  传感器采样与 5ms 窗口众数滤波（严格沿用 v4.1）
 * ==========================================================================*/
void clearWindowHist()
{
  for (uint8_t i = 0; i < 16; i++) {
    winHist[i] = 0;
  }
  winSamples = 0;
}

void sampleSensors()
{
  const uint32_t now = millis();
  uint8_t raw = 0;
  uint8_t blk = 0;
  for (uint8_t i = 0; i < 4; i++) {
    const uint8_t v      = (digitalRead(TRACK_PINS[i]) == HIGH) ? 1u : 0u;
    const uint8_t bitPos = (uint8_t)(3u - i);
    if (v) { raw |= (uint8_t)(1u << bitPos); }
    const bool isBlack = cfg.blackIsLow ? (v == 0u) : (v != 0u);
    if (isBlack) { blk |= (uint8_t)(1u << bitPos); }
  }
  rawMask = raw;
  blkMask = blk;

  if ((uint32_t)(now - lastSample5Ms) >= 5UL) {
    lastSample5Ms = now;
    if (winHist[blk & 0x0Fu] < 255u) {
      winHist[blk & 0x0Fu]++;
    }
    winSamples++;
  }
}

uint8_t resolveWindowPattern()
{
  if (winSamples == 0) {
    winHist[blkMask & 0x0Fu] = 1;
    winSamples = 1;
  }

  uint8_t bestMask  = 0;
  uint8_t bestVotes = 0;
  for (uint8_t m = 1; m < 16; m++) {
    if (m == 0b0101u || m == 0b1010u) { continue; }
    if (winHist[m] > bestVotes) {
      bestVotes = winHist[m];
      bestMask  = m;
    }
  }

  uint8_t needHit = cfg.minHitFrames;
  if (needHit < 1u) { needHit = 1u; }
  if (winSamples < (uint16_t)needHit) { needHit = (uint8_t)winSamples; }

  uint8_t result;
  if (bestVotes >= needHit) {
    result = bestMask;
  } else {
    const uint16_t whiteVotes = (uint16_t)winHist[0b0000u];
    const uint16_t noiseVotes = (uint16_t)winHist[0b0101u] + (uint16_t)winHist[0b1010u];
    if (noiseVotes > whiteVotes) {
      result = 0b0101u;
    } else {
      result = 0b0000u;
    }
  }

  clearWindowHist();
  filteredMask = result;
  return result;
}

uint8_t countBits4(uint8_t m)
{
  uint8_t n = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (m & (uint8_t)(1u << i)) { n++; }
  }
  return n;
}

bool isStopBarPattern(uint8_t m)
{
  const uint8_t cnt       = countBits4(m);
  const bool    bothOuter = ((m & 0b1001u) == 0b1001u);
  if (cfg.stopMinProbes >= 4) {
    return (cnt == 4u) || bothOuter;
  }
  return (cnt >= 3u) || bothOuter;
}

/* ============================================================================
 *  遥测与配置同步输出
 * ==========================================================================*/
const char *stateName(TrackState st)
{
  switch (st) {
    case ST_IDLE:       return "IDLE";
    case ST_WAIT_START: return "WAIT";
    case ST_TRACK:      return "TRACK";
    case ST_PAUSE:      return "PAUSE";
    case ST_LEAVE_STOP: return "LEAVE";
    case ST_DONE:       return "DONE";
    case ST_MANUAL:     return "MANUAL";
    default:            return "?";
  }
}

uint32_t remainingMs()
{
  const uint32_t elapsed = millis() - stateStartMs;
  if (state == ST_WAIT_START) {
    return (elapsed < cfg.waitStartMs) ? (cfg.waitStartMs - elapsed) : 0;
  }
  if (state == ST_PAUSE) {
    return (elapsed < cfg.stopPauseMs) ? (cfg.stopPauseMs - elapsed) : 0;
  }
  if (state == ST_MANUAL && manualTimed) {
    const uint32_t now = millis();
    return ((int32_t)(manualExpireMs - now) > 0) ? (manualExpireMs - now) : 0;
  }
  return 0;
}

void print4Bits(uint8_t m)
{
  for (int8_t b = 3; b >= 0; b--) {
    Serial.print((m & (uint8_t)(1u << b)) ? '1' : '0');
  }
}

void printTrackLine()
{
  Serial.print(F("[TRK] "));  Serial.print(stateName(state));
  Serial.print(' ');          Serial.print(stopCount);
  Serial.print('/');          Serial.print(cfg.stopTarget);
  Serial.print(' ');          Serial.print(remainingMs());
  Serial.print(' ');          print4Bits(rawMask);
  Serial.print(' ');          print4Bits(blkMask);
  Serial.print(' ');          print4Bits(filteredMask);
  Serial.print(' ');          Serial.print(curErr);
  Serial.print(' ');          Serial.print(motor.outLeft());
  Serial.print(' ');          Serial.print(motor.outRight());
  Serial.print(' ');          Serial.println(s1Stable ? '1' : '0');
  lastTelMs = millis();
}

void printMotorLine()
{
  const MotorConfig &m = motor.config();
  Serial.print(F("[MOT] TL="));    Serial.print(m.trimL);
  Serial.print(F(" TR="));         Serial.print(m.trimR);
  Serial.print(F(" GL="));         Serial.print(m.gainL);
  Serial.print(F(" GR="));         Serial.print(m.gainR);
  Serial.print(F(" MINL="));       Serial.print(m.minPwmL);
  Serial.print(F(" MINR="));       Serial.print(m.minPwmR);
  Serial.print(F(" SW="));         Serial.print(m.swapLR ? '1' : '0');
  Serial.print(F(" IL="));         Serial.print(m.invL   ? '1' : '0');
  Serial.print(F(" IR="));         Serial.print(m.invR   ? '1' : '0');
  Serial.print(F(" POL="));        Serial.println(cfg.blackIsLow ? '1' : '0');
}

void printCfgLine()
{
  Serial.print(F("[CFG] SPD="));  Serial.print(cfg.baseSpeed);
  Serial.print(F(" S1O="));       Serial.print(cfg.softOut);
  Serial.print(F(" S1I="));       Serial.print(cfg.softIn);
  Serial.print(F(" S2O="));       Serial.print(cfg.turnOut);
  Serial.print(F(" S2I="));       Serial.print(cfg.turnIn);
  Serial.print(F(" DT="));        Serial.print(cfg.ctrlPeriodMs);
  Serial.print(F(" HIT="));       Serial.print(cfg.minHitFrames);
  Serial.print(F(" WMOD="));      Serial.print(cfg.whiteMode);
  Serial.print(F(" KICK="));      Serial.print(cfg.kickPwm);
  Serial.print(F(" KMS="));       Serial.print(cfg.kickMs);
  Serial.print(F(" LVMS="));      Serial.print(cfg.leaveMaxMs);
  Serial.print(F(" WMS="));       Serial.print(cfg.waitStartMs);
  Serial.print(F(" PMS="));       Serial.print(cfg.stopPauseMs);
  Serial.print(F(" TGT="));       Serial.print(cfg.stopTarget);
  Serial.print(F(" MINP="));      Serial.print(cfg.stopMinProbes);
  Serial.print(F(" CFMS="));      Serial.print(cfg.stopConfirmMs);
  Serial.print(F(" LOST="));      Serial.print(cfg.lostTimeoutMs);
  Serial.print(F(" BUZ="));       Serial.print(cfg.buzzerOn ? '1' : '0');
  Serial.print(F(" TEL="));       Serial.println(telemetryOn ? '1' : '0');
}

void printLaunchLine()
{
  Serial.print(F("[LCH] D1="));   Serial.print(cfg.stopTurnDir[0]);
  Serial.print(F(" T1="));        Serial.print(cfg.stopTurnMs[0]);
  Serial.print(F(" D2="));        Serial.print(cfg.stopTurnDir[1]);
  Serial.print(F(" T2="));        Serial.print(cfg.stopTurnMs[1]);
  Serial.print(F(" D3="));        Serial.print(cfg.stopTurnDir[2]);
  Serial.print(F(" T3="));        Serial.print(cfg.stopTurnMs[2]);
  Serial.print(F(" D4="));        Serial.print(cfg.stopTurnDir[3]);
  Serial.print(F(" T4="));        Serial.print(cfg.stopTurnMs[3]);
  Serial.print(F(" LTO="));       Serial.print(cfg.leaveTurnOut);
  Serial.print(F(" LTI="));       Serial.print(cfg.leaveTurnIn);
  Serial.print(F(" LEAD="));      Serial.print(cfg.leadSide);
  Serial.print(F(" LDMS="));      Serial.print(cfg.leadMs);
  Serial.print(F(" LDPW="));      Serial.println(cfg.leadPwm);
}

void printAllSync()
{
  printMotorLine();
  printCfgLine();
  printLaunchLine();
  printTrackLine();
}

void printHelp()
{
  Serial.println(F("=================================================="));
  Serial.println(F(" HEU_car 左右轮平衡专调+四路寻迹固件 (LineTracker v4.4)"));
  Serial.println(F(" 锁定v4.1接口: D4/A0/A4/A1 | 固化方向: SW=0 IL=1 IR=1"));
  Serial.println(F(" 平衡专调: TL/TR(0..120) GL/GR(100..450) CMINL/CMINR(0..140)"));
  Serial.println(F(" 实测命令: RAWDRV <L> <R> <ms> 裸测 | RUNS <spd> <ms> 多速直跑"));
  Serial.println(F(" 起步补偿: CSTD/CSTT/CLTO/CLTI/TESTP | CLEAD/CLDMS/CLDPW"));
  Serial.println(F("=================================================="));
  printAllSync();
}

/* ============================================================================
 *  起步补偿时间轴统一求解器（抢跑 -> 停点预调 -> 双轮 Kick）
 * ==========================================================================*/
static void applyDualWheelKick(int16_t &leftCmd, int16_t &rightCmd, uint8_t kickPwm)
{
  const int16_t kFull = (int16_t)kickPwm;
  const int16_t kMin  = (int16_t)((kickPwm > 105) ? (kickPwm - 40) : 95);

  if (leftCmd == 0 && rightCmd == 0) {
    leftCmd  = kFull;
    rightCmd = kFull;
    return;
  }
  if (leftCmd == 0 && rightCmd > 0) {
    leftCmd  = kMin;
    rightCmd = (rightCmd < kFull) ? kFull : rightCmd;
    return;
  }
  if (rightCmd == 0 && leftCmd > 0) {
    rightCmd = kMin;
    leftCmd  = (leftCmd < kFull) ? kFull : leftCmd;
    return;
  }
  if (leftCmd > 0 && rightCmd > 0) {
    if (leftCmd >= rightCmd) {
      if (leftCmd  < kFull) { leftCmd  = kFull; }
      if (rightCmd < kMin)  { rightCmd = kMin; }
    } else {
      if (rightCmd < kFull) { rightCmd = kFull; }
      if (leftCmd  < kMin)  { leftCmd  = kMin; }
    }
    return;
  }
  if (leftCmd > 0 && leftCmd < kFull)   { leftCmd  = kFull; }
  if (leftCmd < 0 && -leftCmd < kMin)   { leftCmd  = -kMin; }
  if (rightCmd > 0 && rightCmd < kFull) { rightCmd = kFull; }
  if (rightCmd < 0 && -rightCmd < kMin) { rightCmd = -kMin; }
}

void beginLaunchSequence(uint32_t now, bool allowLead, int8_t turnDir, uint16_t turnMs, bool allowKick)
{
  launchMs        = now;
  activeLeadSide  = (allowLead && cfg.leadMs > 0) ? cfg.leadSide : 0u;
  activeLeadMs    = (activeLeadSide != 0u) ? cfg.leadMs : 0u;
  activeTurnDir   = (turnMs > 0) ? turnDir : 0;
  activeTurnMs    = (activeTurnDir != 0) ? turnMs : 0u;
  activeUseKick   = allowKick && (cfg.kickMs > 0) && (activeTurnMs == 0u);
  launchSeqActive = (activeLeadMs > 0u) || (activeTurnMs > 0u) || activeUseKick;
}

bool applyLaunchOverlay(uint32_t now, int16_t &leftCmd, int16_t &rightCmd, int8_t &errOut)
{
  if (!launchSeqActive) { return false; }

  const uint32_t dt = now - launchMs;

  if (activeLeadMs > 0u && dt < (uint32_t)activeLeadMs) {
    if (activeLeadSide == 1u) {
      leftCmd  = (int16_t)cfg.leadPwm;
      rightCmd = 0;
    } else {
      leftCmd  = 0;
      rightCmd = (int16_t)cfg.leadPwm;
    }
    return true;
  }

  const uint32_t turnEnd = (uint32_t)activeLeadMs + (uint32_t)activeTurnMs;
  if (activeTurnMs > 0u && dt < turnEnd) {
    if (activeTurnDir < 0) {
      leftCmd  = cfg.leaveTurnIn;
      rightCmd = (int16_t)cfg.leaveTurnOut;
      errOut   = -30;
    } else {
      leftCmd  = (int16_t)cfg.leaveTurnOut;
      rightCmd = cfg.leaveTurnIn;
      errOut   = +30;
    }
    return true;
  }

  const uint32_t kickEnd = turnEnd + (activeUseKick ? (uint32_t)cfg.kickMs : 0UL);
  if (activeUseKick && dt < kickEnd) {
    applyDualWheelKick(leftCmd, rightCmd, cfg.kickPwm);
    return true;
  }

  launchSeqActive = false;
  return false;
}

/* ============================================================================
 *  状态切换辅助
 * ==========================================================================*/
void enterIdle(bool playAbortBeep)
{
  motor.brake();
  state           = ST_IDLE;
  stateStartMs    = millis();
  stopBucketMs    = 0;
  lostStartMs     = 0;
  leaveBarCleared = false;
  launchSeqActive = false;
  manualTimed     = false;
  manualUseLaunch = false;
  manualRawMode   = false;
  clearWindowHist();
  if (playAbortBeep) {
    buzzPlay(SEQ_ABORT, sizeof(SEQ_ABORT) / sizeof(SEQ_ABORT[0]));
  }
  printTrackLine();
}

void enterWaitStart()
{
  motor.brake();
  stopCount        = 0;
  stopBucketMs     = 0;
  lostStartMs      = 0;
  leaveBarCleared  = false;
  launchSeqActive  = false;
  curErr           = 0;
  lastZone         = ZONE_CENTER;
  lastDriveL       = (int16_t)cfg.baseSpeed;
  lastDriveR       = (int16_t)cfg.baseSpeed;
  clearWindowHist();
  state            = ST_WAIT_START;
  stateStartMs     = millis();
  lastCountdownSec = (uint8_t)((cfg.waitStartMs + 999UL) / 1000UL);
  buzzPlay(SEQ_TICK, sizeof(SEQ_TICK) / sizeof(SEQ_TICK[0]));
  Serial.println(F("[流程] S1 触发，3s 倒计时..."));
  printTrackLine();
}

void enterTracking(bool resetCounter)
{
  const uint32_t now = millis();
  if (resetCounter) {
    stopCount = 0;
  }
  curErr          = 0;
  lastZone        = ZONE_CENTER;
  lastDriveL      = (int16_t)cfg.baseSpeed;
  lastDriveR      = (int16_t)cfg.baseSpeed;
  stopBucketMs    = 0;
  lostStartMs     = 0;
  leaveBarCleared = false;
  clearWindowHist();
  state           = ST_TRACK;
  stateStartMs    = now;
  lastTick10Ms    = now;
  lastCtrlMs      = now - (uint32_t)cfg.ctrlPeriodMs;

  beginLaunchSequence(now, true, 0, 0, true);

  buzzPlay(SEQ_LAUNCH, sizeof(SEQ_LAUNCH) / sizeof(SEQ_LAUNCH[0]));
  Serial.println(F("[流程] 起点起步，开始 v4.4 寻迹！"));
  printTrackLine();
}

void enterPause()
{
  motor.brake();
  stopBucketMs    = 0;
  lostStartMs     = 0;
  launchSeqActive = false;
  clearWindowHist();
  state           = ST_PAUSE;
  stateStartMs    = millis();
  buzzPlay(SEQ_STOP_PT, sizeof(SEQ_STOP_PT) / sizeof(SEQ_STOP_PT[0]));
  Serial.print(F("[停点] 第 "));
  Serial.print(stopCount);
  Serial.print('/');
  Serial.print(cfg.stopTarget);
  Serial.println(F(" 停点，停 3s..."));
  printTrackLine();
}

void enterLeaveStop()
{
  const uint32_t now = millis();
  curErr            = 0;
  lastZone          = ZONE_CENTER;
  lastDriveL        = (int16_t)cfg.baseSpeed;
  lastDriveR        = (int16_t)cfg.baseSpeed;
  stopBucketMs      = 0;
  lostStartMs       = 0;
  leaveBarCleared   = false;
  leaveClearStartMs = 0;
  leaveClearedAtMs  = 0;
  clearWindowHist();
  state             = ST_LEAVE_STOP;
  stateStartMs      = now;
  lastTick10Ms      = now;
  lastCtrlMs        = now - (uint32_t)cfg.ctrlPeriodMs;

  int8_t   tDir = 0;
  uint16_t tMs  = 0;
  if (stopCount >= 1u && stopCount <= 4u) {
    const uint8_t idx = (uint8_t)(stopCount - 1u);
    tDir = cfg.stopTurnDir[idx];
    tMs  = cfg.stopTurnMs[idx];
  }
  beginLaunchSequence(now, true, tDir, tMs, true);

  buzzPlay(SEQ_TICK, sizeof(SEQ_TICK) / sizeof(SEQ_TICK[0]));
  Serial.print(F("[流程] 停点 "));
  Serial.print(stopCount);
  Serial.print(F(" 离点起步 (抢跑="));
  Serial.print(activeLeadSide);
  Serial.print('/');
  Serial.print(activeLeadMs);
  Serial.print(F("ms, 预调="));
  Serial.print((activeTurnDir < 0) ? F("左") : ((activeTurnDir > 0) ? F("右") : F("直")));
  Serial.print('/');
  Serial.print(activeTurnMs);
  Serial.println(F("ms)"));
  printTrackLine();
}

void enterDone()
{
  motor.brake();
  stopBucketMs    = 0;
  lostStartMs     = 0;
  launchSeqActive = false;
  clearWindowHist();
  state           = ST_DONE;
  stateStartMs    = millis();
  buzzPlay(SEQ_DONE, sizeof(SEQ_DONE) / sizeof(SEQ_DONE[0]));
  Serial.print(F("[完成] 到达第 "));
  Serial.print(stopCount);
  Serial.println(F(" 个停止点，结束！再按 S1 重来。"));
  printTrackLine();
}

/* ============================================================================
 *  S1 红色按钮检测（A2，外接 4.7K 下拉，按下 = HIGH）
 * ==========================================================================*/
void serviceButtonS1()
{
  const uint32_t now = millis();
  const bool rawPressed = (digitalRead(PIN_S1) == HIGH);

  if (rawPressed != s1RawPrev) {
    s1RawPrev  = rawPressed;
    s1BounceMs = now;
  }

  if ((uint32_t)(now - s1BounceMs) >= 35UL && rawPressed != s1Stable) {
    s1Stable = rawPressed;
    if (s1Stable) {
      if (state == ST_IDLE || state == ST_DONE) {
        if (cfg.waitStartMs == 0) { enterTracking(true); }
        else                      { enterWaitStart(); }
      } else {
        Serial.println(F("[按键] S1 急停"));
        enterIdle(true);
      }
    }
  }
}

/* ============================================================================
 *  核心停点漏桶 + 窗口众数滤波寻迹 + 10ms 起步时间轴
 * ==========================================================================*/
bool serviceStopAndLeave10ms(uint32_t now)
{
  const bool barHit = isStopBarPattern(blkMask);

  if (state == ST_TRACK) {
    if (barHit) {
      if (stopBucketMs < 500u) { stopBucketMs += 10u; }
      if (stopBucketMs >= cfg.stopConfirmMs) {
        stopCount++;
        if (stopCount >= cfg.stopTarget) { enterDone(); }
        else                             { enterPause(); }
        return true;
      }
    } else {
      stopBucketMs = (stopBucketMs >= 10u) ? (uint16_t)(stopBucketMs - 10u) : 0u;
    }
    return false;
  }

  const uint32_t preEnd = (uint32_t)activeLeadMs + (uint32_t)activeTurnMs;
  if ((uint32_t)(now - launchMs) < preEnd) {
    return false;
  }

  if (!leaveBarCleared) {
    if (!barHit) {
      if (leaveClearStartMs == 0) {
        leaveClearStartMs = now;
      } else if ((uint32_t)(now - leaveClearStartMs) >= (uint32_t)LEAVE_CLEAR_CONFIRM_MS
                 && (uint32_t)(now - stateStartMs) >= preEnd + 120UL) {
        leaveBarCleared  = true;
        leaveClearedAtMs = now;
        Serial.println(F("[流程] 已脱离横线，保持直行等待1000/0001..."));
      }
    } else {
      leaveClearStartMs = 0;
    }
    return false;
  }

  if (cfg.leaveMaxMs > 0 && (uint32_t)(now - leaveClearedAtMs) >= (uint32_t)cfg.leaveMaxMs) {
    state        = ST_TRACK;
    stateStartMs = now;
    stopBucketMs = 0;
    Serial.println(F("[流程] 离点直行兜底超时，自动恢复寻迹与停点计数"));
    printTrackLine();
  }

  return false;
}

void runWindowTrackDecision(uint32_t now)
{
  const uint8_t m = resolveWindowPattern();

  if (state == ST_LEAVE_STOP) {
    if (leaveBarCleared && (m == 0b1000u || m == 0b0001u)) {
      state           = ST_TRACK;
      stateStartMs    = now;
      stopBucketMs    = 0;
      launchSeqActive = false;
      Serial.print(F("[流程] 遇外侧弯线 "));
      print4Bits(m);
      Serial.println(F("，恢复转弯与停点计数"));
    } else {
      curErr      = 0;
      lastZone    = ZONE_CENTER;
      lostStartMs = 0;
      int16_t l   = (int16_t)cfg.baseSpeed;
      int16_t r   = (int16_t)cfg.baseSpeed;
      lastDriveL  = l;
      lastDriveR  = r;
      applyLaunchOverlay(now, l, r, curErr);
      motor.drive(l, r);
      return;
    }
  }

  int16_t leftCmd  = lastDriveL;
  int16_t rightCmd = lastDriveR;

  if (m == 0b0000u) {
    if (lostStartMs == 0) {
      lostStartMs = now;
    }
    const uint32_t lostDur = now - lostStartMs;
    if (cfg.lostTimeoutMs > 0 && lostDur >= (uint32_t)cfg.lostTimeoutMs) {
      Serial.println(F("[保护] 持续全白超时，自动刹车"));
      motor.brake();
      state           = ST_IDLE;
      stateStartMs    = now;
      launchSeqActive = false;
      buzzPlay(SEQ_ALARM, sizeof(SEQ_ALARM) / sizeof(SEQ_ALARM[0]));
      printTrackLine();
      return;
    }

    if (cfg.whiteMode == 0 || lastZone == ZONE_CENTER) {
      curErr   = 0;
      leftCmd  = (int16_t)cfg.baseSpeed;
      rightCmd = (int16_t)cfg.baseSpeed;
    } else if (lastZone == ZONE_SOFT_L) {
      curErr   = -15;
      leftCmd  = cfg.softIn;
      rightCmd = (int16_t)cfg.softOut;
    } else if (lastZone == ZONE_SOFT_R) {
      curErr   = +15;
      leftCmd  = (int16_t)cfg.softOut;
      rightCmd = cfg.softIn;
    } else if (lastZone == ZONE_TURN_L) {
      curErr   = -30;
      leftCmd  = cfg.turnIn;
      rightCmd = (int16_t)cfg.turnOut;
    } else {
      curErr   = +30;
      leftCmd  = (int16_t)cfg.turnOut;
      rightCmd = cfg.turnIn;
    }
  } else if (m == 0b0101u || m == 0b1010u) {
    lostStartMs = 0;
    leftCmd     = lastDriveL;
    rightCmd    = lastDriveR;
  } else {
    lostStartMs = 0;

    switch (m) {
      case 0b1000u:
        curErr   = -30;
        leftCmd  = cfg.turnIn;
        rightCmd = (int16_t)cfg.turnOut;
        lastZone = ZONE_TURN_L;
        break;

      case 0b0001u:
        curErr   = +30;
        leftCmd  = (int16_t)cfg.turnOut;
        rightCmd = cfg.turnIn;
        lastZone = ZONE_TURN_R;
        break;

      case 0b1100u:
        curErr   = -15;
        leftCmd  = cfg.softIn;
        rightCmd = (int16_t)cfg.softOut;
        lastZone = ZONE_SOFT_L;
        break;

      case 0b0011u:
        curErr   = +15;
        leftCmd  = (int16_t)cfg.softOut;
        rightCmd = cfg.softIn;
        lastZone = ZONE_SOFT_R;
        break;

      case 0b0110u:
      case 0b0100u:
      case 0b0010u:
      case 0b1111u:
      case 0b1110u:
      case 0b0111u:
      case 0b1001u:
      default:
        curErr   = 0;
        leftCmd  = (int16_t)cfg.baseSpeed;
        rightCmd = (int16_t)cfg.baseSpeed;
        lastZone = ZONE_CENTER;
        break;
    }
  }

  lastDriveL = leftCmd;
  lastDriveR = rightCmd;
  applyLaunchOverlay(now, leftCmd, rightCmd, curErr);
  motor.drive(leftCmd, rightCmd);
}

void serviceStateMachine()
{
  const uint32_t now = millis();

  switch (state) {
    case ST_IDLE:
    case ST_DONE:
      if ((uint32_t)(now - lastCtrlMs) >= 100UL) {
        lastCtrlMs = now;
        resolveWindowPattern();
      }
      break;

    case ST_WAIT_START: {
      const uint32_t elapsed = now - stateStartMs;
      if (elapsed >= (uint32_t)cfg.waitStartMs) {
        enterTracking(true);
        break;
      }
      const uint8_t remSec = (uint8_t)(((uint32_t)cfg.waitStartMs - elapsed + 999UL) / 1000UL);
      if (remSec < lastCountdownSec && remSec > 0) {
        lastCountdownSec = remSec;
        buzzPlay(SEQ_TICK, sizeof(SEQ_TICK) / sizeof(SEQ_TICK[0]));
      }
      break;
    }

    case ST_PAUSE: {
      if ((uint32_t)(now - stateStartMs) >= (uint32_t)cfg.stopPauseMs) {
        enterLeaveStop();
      }
      break;
    }

    case ST_TRACK:
    case ST_LEAVE_STOP: {
      if ((uint32_t)(now - lastTick10Ms) >= 10UL) {
        lastTick10Ms = now;
        if (serviceStopAndLeave10ms(now)) {
          break;
        }
        if (launchSeqActive) {
          int16_t l = lastDriveL;
          int16_t r = lastDriveR;
          int8_t  e = curErr;
          if (!applyLaunchOverlay(now, l, r, e) && state == ST_LEAVE_STOP) {
            e = 0;
          }
          curErr = e;
          motor.drive(l, r);
        }
      }

      if ((uint32_t)(now - lastCtrlMs) >= (uint32_t)cfg.ctrlPeriodMs) {
        lastCtrlMs = now;
        runWindowTrackDecision(now);
      }
      break;
    }

    case ST_MANUAL: {
      if ((int32_t)(now - manualExpireMs) >= 0) {
        motor.brake();
        state           = ST_IDLE;
        manualTimed     = false;
        manualUseLaunch = false;
        manualRawMode   = false;
        launchSeqActive = false;
        printTrackLine();
      } else if ((uint32_t)(now - lastCtrlMs) >= 10UL) {
        lastCtrlMs = now;
        if (manualRawMode) {
          curErr = 0;
          motor.driveRaw(manualL, manualR);
        } else {
          int16_t l = manualL;
          int16_t r = manualR;
          int8_t  e = 0;
          if (manualUseLaunch) {
            applyLaunchOverlay(now, l, r, e);
          }
          curErr = e;
          motor.drive(l, r);
        }
      }
      break;
    }
  }
}

void serviceLed()
{
  const uint32_t now = millis();
  switch (state) {
    case ST_WAIT_START:
    case ST_PAUSE:
      digitalWrite(PIN_LED, ((now / 250UL) & 1UL) ? HIGH : LOW);
      break;
    case ST_TRACK:
    case ST_LEAVE_STOP:
    case ST_MANUAL:
      digitalWrite(PIN_LED, HIGH);
      break;
    case ST_DONE:
      digitalWrite(PIN_LED, ((now / 800UL) & 1UL) ? HIGH : LOW);
      break;
    default:
      digitalWrite(PIN_LED, (blkMask != 0) ? HIGH : LOW);
      break;
  }
}

/* ============================================================================
 *  串口命令解析（USB / HC-05 蓝牙通用，9600 8N1）
 * ==========================================================================*/
char toUpperAscii(char c)
{
  return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
}

bool parseSignedInt(const char *s, int32_t &outVal)
{
  if (!s || *s == '\0') { return false; }
  bool neg = false;
  if (*s == '+')      { s++; }
  else if (*s == '-') { neg = true; s++; }
  if (*s == '\0') { return false; }

  int32_t acc = 0;
  while (*s != '\0') {
    if (*s < '0' || *s > '9') { return false; }
    acc = acc * 10L + (*s - '0');
    if (acc > 100000L) { return false; }
    s++;
  }
  outVal = neg ? -acc : acc;
  return true;
}

char *nextToken(char *&cursor)
{
  while (*cursor == ' ' || *cursor == '\t' || *cursor == ',') { cursor++; }
  if (*cursor == '\0') { return nullptr; }
  char *start = cursor;
  while (*cursor != '\0' && *cursor != ' ' && *cursor != '\t' && *cursor != ',') {
    cursor++;
  }
  if (*cursor != '\0') {
    *cursor = '\0';
    cursor++;
  }
  return start;
}

void startManualDrive(int16_t lCmd, int16_t rCmd, uint16_t durMs, bool timed,
                      bool allowLead, int8_t turnDir, uint16_t turnMs, bool allowKick,
                      bool rawMode = false)
{
  const bool wasStopped = !motor.isMoving();
  const uint32_t now    = millis();
  state           = ST_MANUAL;
  stateStartMs    = now;
  lastCtrlMs      = now;
  manualL         = lCmd;
  manualR         = rCmd;
  manualTimed     = timed;
  manualExpireMs  = now + (uint32_t)durMs;
  manualRawMode   = rawMode;
  manualUseLaunch = (!rawMode) && (allowLead || turnMs > 0u || allowKick);

  if (rawMode) {
    launchSeqActive = false;
    curErr = 0;
    motor.driveRaw(lCmd, rCmd);
    printTrackLine();
    return;
  }

  if (wasStopped && manualUseLaunch) {
    beginLaunchSequence(now, allowLead, turnDir, turnMs, allowKick);
  } else if (!manualUseLaunch) {
    launchSeqActive = false;
  }

  int16_t l = lCmd;
  int16_t r = rCmd;
  int8_t  e = 0;
  if (manualUseLaunch) {
    applyLaunchOverlay(now, l, r, e);
  }
  curErr = e;
  motor.drive(l, r);
  printTrackLine();
}

void handleCmd()
{
  cmdBuf[cmdLen] = '\0';
  char *p = cmdBuf;
  while (*p == ' ' || *p == '\t') { p++; }
  int len = (int)strlen(p);
  while (len > 0 && (p[len - 1] == ' ' || p[len - 1] == '\t')) { p[--len] = '\0'; }
  if (len == 0) { return; }

  if (len == 1 && p[0] == '!') {
    Serial.println(F("#OK"));
    return;
  }

  char *cursor = p;
  char *tok0   = nextToken(cursor);
  if (!tok0) { return; }

  char head[12];
  uint8_t hlen = 0;
  while (tok0[hlen] != '\0' && hlen < sizeof(head) - 1) {
    head[hlen] = toUpperAscii(tok0[hlen]);
    hlen++;
  }
  head[hlen] = '\0';

  int32_t v1 = 0, v2 = 0, v3 = 0;

  if (strcmp(head, "X") == 0 || strcmp(head, "STOP") == 0 || strcmp(head, "S") == 0) {
    Serial.println(F("[急停] 电脑下发急停指令"));
    enterIdle(true);
    return;
  }
  if (strcmp(head, "S1") == 0 || strcmp(head, "AUTO") == 0) {
    if (cfg.waitStartMs == 0) { enterTracking(true); }
    else                      { enterWaitStart(); }
    return;
  }
  if (strcmp(head, "GO") == 0 || strcmp(head, "START") == 0) {
    enterTracking(true);
    return;
  }
  if (strcmp(head, "Q") == 0) { printAllSync(); return; }
  if (strcmp(head, "?") == 0) { printHelp();    return; }

  const int16_t spd  = (int16_t)cfg.baseSpeed;
  const int16_t spin = 120;
  if (strcmp(head, "MF")  == 0) { startManualDrive(+spd,  +spd,  450, false, true,  0, 0, true);  return; }
  if (strcmp(head, "MB")  == 0) { startManualDrive(-spd,  -spd,  450, false, false, 0, 0, true);  return; }
  if (strcmp(head, "ML")  == 0) { startManualDrive(-spin, +spin, 450, false, false, 0, 0, true);  return; }
  if (strcmp(head, "MR")  == 0) { startManualDrive(+spin, -spin, 450, false, false, 0, 0, true);  return; }
  if (strcmp(head, "MFL") == 0) { startManualDrive(+spin,     0, 450, false, false, 0, 0, false); return; }
  if (strcmp(head, "MFR") == 0) { startManualDrive(    0, +spin, 450, false, false, 0, 0, false); return; }

  // 定时直跑（使用当前 SPD）
  if (strcmp(head, "RUN") == 0) {
    char *tMs = nextToken(cursor);
    v1 = 2000;
    if (tMs && !parseSignedInt(tMs, v1)) {
      Serial.println(F("[错误] 用法: RUN 2000 (200~5000ms)"));
      return;
    }
    if (v1 < 200)  { v1 = 200; }
    if (v1 > 5000) { v1 = 5000; }
    Serial.print(F("[平衡测试] SPD=")); Serial.print(spd);
    Serial.print(F(" 定时直跑 ")); Serial.print(v1); Serial.println(F("ms"));
    startManualDrive(+spd, +spd, (uint16_t)v1, true, true, 0, 0, true);
    return;
  }

  // ★ v4.4 新增：指定速度档位定时直跑（慢/巡航/中/快一键对比直行平衡）
  if (strcmp(head, "RUNS") == 0) {
    char *tSpd = nextToken(cursor);
    char *tMs  = nextToken(cursor);
    if (tSpd && parseSignedInt(tSpd, v1)) {
      v2 = 2000;
      if (tMs) { parseSignedInt(tMs, v2); }
      if (v1 < 50)   { v1 = 50; }
      if (v1 > 220)  { v1 = 220; }
      if (v2 < 200)  { v2 = 200; }
      if (v2 > 5000) { v2 = 5000; }
      Serial.print(F("[平衡测试] 档位直跑 SPD=")); Serial.print(v1);
      Serial.print(' '); Serial.print(v2); Serial.println(F("ms"));
      startManualDrive((int16_t)v1, (int16_t)v1, (uint16_t)v2, true, true, 0, 0, true);
    } else {
      Serial.println(F("[错误] 用法: RUNS <速度50..220> <时长ms>"));
    }
    return;
  }

  // ★ v4.4 新增：裸 PWM 驱动（完全绕过 TL/TR/GL/GR/MINL/MINR，用于精确测裸起转门槛）
  if (strcmp(head, "RAWDRV") == 0) {
    char *tL = nextToken(cursor);
    char *tR = nextToken(cursor);
    char *tM = nextToken(cursor);
    if (tL && tR && parseSignedInt(tL, v1) && parseSignedInt(tR, v2)) {
      v3 = 450;
      if (tM) { parseSignedInt(tM, v3); }
      if (v1 < -255) { v1 = -255; }
      if (v1 >  255) { v1 =  255; }
      if (v2 < -255) { v2 = -255; }
      if (v2 >  255) { v2 =  255; }
      if (v3 <  100) { v3 =  100; }
      if (v3 > 5000) { v3 = 5000; }
      startManualDrive((int16_t)v1, (int16_t)v2, (uint16_t)v3, (tM != nullptr), false, 0, 0, false, true);
    } else {
      Serial.println(F("[错误] 用法: RAWDRV <左PWM> <右PWM> [时长ms]"));
    }
    return;
  }

  // 原地演练停点 1..4 再起步
  if (strcmp(head, "TESTP") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    if (v1 < 1 || v1 > 4) {
      Serial.println(F("[错误] 用法: TESTP 1..4"));
      return;
    }
    const uint8_t idx = (uint8_t)(v1 - 1);
    const int8_t  td  = cfg.stopTurnDir[idx];
    const uint16_t tm = cfg.stopTurnMs[idx];
    const uint16_t ld = (cfg.leadSide != 0u) ? cfg.leadMs : 0u;
    uint16_t totalMs  = (uint16_t)(ld + tm + 500u);
    if (totalMs > 4000u) { totalMs = 4000u; }
    Serial.print(F("[演练] 停点 ")); Serial.print(v1);
    Serial.print(F(" 再起步 (抢跑=")); Serial.print(cfg.leadSide); Serial.print('/'); Serial.print(ld);
    Serial.print(F("ms, 预调=")); Serial.print((td < 0) ? F("左") : ((td > 0) ? F("右") : F("直")));
    Serial.print('/'); Serial.print(tm); Serial.println(F("ms + 500ms直行)"));
    startManualDrive(+spd, +spd, totalMs, true, true, td, tm, true);
    return;
  }

  if (strcmp(head, "MDRV") == 0) {
    char *tL = nextToken(cursor);
    char *tR = nextToken(cursor);
    char *tM = nextToken(cursor);
    if (tL && tR && parseSignedInt(tL, v1) && parseSignedInt(tR, v2)) {
      v3 = 1000;
      if (tM) { parseSignedInt(tM, v3); }
      if (v1 < -255) { v1 = -255; }
      if (v1 >  255) { v1 =  255; }
      if (v2 < -255) { v2 = -255; }
      if (v2 >  255) { v2 =  255; }
      if (v3 <  100) { v3 =  100; }
      if (v3 > 5000) { v3 = 5000; }
      startManualDrive((int16_t)v1, (int16_t)v2, (uint16_t)v3, true, false, 0, 0, false);
    } else {
      Serial.println(F("[错误] 用法: MDRV 100 100 2000"));
    }
    return;
  }

  // ---- 电机偏置/倍率/独立左右起转底限 ----
  if (strcmp(head, "GL") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setGains((uint16_t)v1, motor.config().gainR); printMotorLine(); return;
  }
  if (strcmp(head, "GR") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setGains(motor.config().gainL, (uint16_t)v1); printMotorLine(); return;
  }
  if (strcmp(head, "TL") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setTrims((uint8_t)((v1 < 0) ? 0 : v1), motor.config().trimR); printMotorLine(); return;
  }
  if (strcmp(head, "TR") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setTrims(motor.config().trimL, (uint8_t)((v1 < 0) ? 0 : v1)); printMotorLine(); return;
  }
  if (strcmp(head, "CMINL") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setMinPwm((uint8_t)((v1 < 0) ? 0 : v1), motor.config().minPwmR); printMotorLine(); return;
  }
  if (strcmp(head, "CMINR") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setMinPwm(motor.config().minPwmL, (uint8_t)((v1 < 0) ? 0 : v1)); printMotorLine(); return;
  }
  if (strcmp(head, "CMIN") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    const uint8_t mv = (uint8_t)((v1 < 0) ? 0 : v1);
    motor.setMinPwm(mv, mv); printMotorLine(); return;
  }
  if (strcmp(head, "CSWAP") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setSwapLR(v1 != 0); printMotorLine(); return;
  }
  if (strcmp(head, "CINV") == 0) {
    char *tSide = nextToken(cursor);
    char *tVal  = nextToken(cursor);
    if (tSide && tVal && parseSignedInt(tVal, v1)) {
      const char s = toUpperAscii(tSide[0]);
      if (s == 'L') { motor.setInvert(v1 != 0, motor.config().invR); }
      if (s == 'R') { motor.setInvert(motor.config().invL, v1 != 0); }
      printMotorLine();
    }
    return;
  }
  if (strcmp(head, "CPOL") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.blackIsLow = (v1 != 0);
    printMotorLine();
    clearWindowHist();
    sampleSensors();
    filteredMask = blkMask;
    printTrackLine();
    return;
  }

  // ---- 方案 1 & 方案 2 命令 ----
  if (strcmp(head, "CSTD") == 0) {
    char *tIdx = nextToken(cursor);
    char *tDir = nextToken(cursor);
    if (tIdx && tDir && parseSignedInt(tIdx, v1) && parseSignedInt(tDir, v2) && v1 >= 1 && v1 <= 4) {
      cfg.stopTurnDir[v1 - 1] = (v2 < 0) ? -1 : ((v2 > 0) ? +1 : 0);
      printLaunchLine();
    }
    return;
  }
  if (strcmp(head, "CSTT") == 0) {
    char *tIdx = nextToken(cursor);
    char *tMs  = nextToken(cursor);
    if (tIdx && tMs && parseSignedInt(tIdx, v1) && parseSignedInt(tMs, v2) && v1 >= 1 && v1 <= 4) {
      cfg.stopTurnMs[v1 - 1] = (uint16_t)((v2 < 0) ? 0 : ((v2 > 1000) ? 1000 : v2));
      printLaunchLine();
    }
    return;
  }
  if (strcmp(head, "CLTO") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.leaveTurnOut = (uint8_t)((v1 < 80) ? 80 : ((v1 > 240) ? 240 : v1));
    printLaunchLine(); return;
  }
  if (strcmp(head, "CLTI") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.leaveTurnIn = (int16_t)((v1 < -150) ? -150 : ((v1 > 180) ? 180 : v1));
    printLaunchLine(); return;
  }
  if (strcmp(head, "CLEAD") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.leadSide = (uint8_t)((v1 < 0) ? 0 : ((v1 > 2) ? 2 : v1));
    printLaunchLine(); return;
  }
  if (strcmp(head, "CLDMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.leadMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 250) ? 250 : v1));
    printLaunchLine(); return;
  }
  if (strcmp(head, "CLDPW") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.leadPwm = (uint8_t)((v1 < 80) ? 80 : ((v1 > 230) ? 230 : v1));
    printLaunchLine(); return;
  }

  // ---- 寻迹参数 ----
  if (strcmp(head, "CSPD") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.baseSpeed = (uint8_t)((v1 < 50) ? 50 : ((v1 > 200) ? 200 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CS1O") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.softOut = (uint8_t)((v1 < 60) ? 60 : ((v1 > 230) ? 230 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CS1I") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.softIn = (int16_t)((v1 < -150) ? -150 : ((v1 > 180) ? 180 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CS2O") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.turnOut = (uint8_t)((v1 < 60) ? 60 : ((v1 > 240) ? 240 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CS2I") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.turnIn = (int16_t)((v1 < -150) ? -150 : ((v1 > 180) ? 180 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CDT") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.ctrlPeriodMs = (uint16_t)((v1 < 20) ? 20 : ((v1 > 150) ? 150 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CHIT") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.minHitFrames = (uint8_t)((v1 < 1) ? 1 : ((v1 > 8) ? 8 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CWMOD") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.whiteMode = (v1 != 0) ? 1 : 0;
    printCfgLine(); return;
  }
  if (strcmp(head, "CKICK") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.kickPwm = (uint8_t)((v1 < 80) ? 80 : ((v1 > 230) ? 230 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CKMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.kickMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 400) ? 400 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CLVMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.leaveMaxMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 4000) ? 4000 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CWMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.waitStartMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 10000) ? 10000 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CPMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.stopPauseMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 10000) ? 10000 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CTGT") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.stopTarget = (uint8_t)((v1 < 1) ? 1 : ((v1 > 10) ? 10 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CMINP") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.stopMinProbes = (v1 >= 4) ? 4 : 3;
    printCfgLine(); return;
  }
  if (strcmp(head, "CCFMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.stopConfirmMs = (uint16_t)((v1 < 10) ? 10 : ((v1 > 200) ? 200 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CLOST") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.lostTimeoutMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 10000) ? 10000 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CBUZ") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.buzzerOn = (v1 != 0); printCfgLine(); return;
  }
  if (strcmp(head, "CTEL") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    telemetryOn = (v1 != 0); printCfgLine(); return;
  }

  if (strcmp(head, "W") == 0 || strcmp(head, "SAVE") == 0) {
    saveToEeprom();
    buzzPlay(SEQ_TICK, sizeof(SEQ_TICK) / sizeof(SEQ_TICK[0]));
    Serial.println(F("[EEPROM] 全部平衡与寻迹参数已保存 (v4.4)"));
    printAllSync();
    return;
  }
  if (strcmp(head, "DEF") == 0 || strcmp(head, "RESET") == 0) {
    motor.setDefaults();
    setTrackDefaults();
    clearEeprom();
    Serial.println(F("[EEPROM] 已恢复默认参数并清除存档"));
    printAllSync();
    return;
  }

  Serial.print(F("[未知命令] "));
  Serial.println(p);
}

void serviceSerial()
{
  static uint32_t lastRxMs = 0;
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        handleCmd();
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
      lastRxMs = millis();
    }
  }
  if (cmdLen > 0 && (uint32_t)(millis() - lastRxMs) > 350UL) {
    cmdLen = 0;
  }
}

/* ============================================================================
 *  setup() / loop()
 * ==========================================================================*/
void setup()
{
  motor.begin();
  setTrackDefaults();
  clearWindowHist();

  for (uint8_t i = 0; i < 4; i++) {
    pinMode(TRACK_PINS[i], INPUT);
  }

  // ★ ZYV6 原理图：S1 (A2) 外接 4.7K 下拉到 GND，按下为 HIGH，严禁开 INPUT_PULLUP
  pinMode(PIN_S1, INPUT);
  s1RawPrev  = (digitalRead(PIN_S1) == HIGH);
  s1Stable   = s1RawPrev;
  s1BounceMs = millis();

  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  const bool loaded = loadFromEeprom();
  sampleSensors();
  filteredMask = blkMask;

  Serial.begin(9600);
  Serial.println(loaded ? F("[启动] 已加载 EEPROM 存档参数 (v4.4 / EE v11)")
                        : F("[启动] 使用出厂默认参数 (v4.4 左右轮平衡专调版)"));
  printHelp();
}

void loop()
{
  serviceSerial();
  serviceBuzzer();
  motor.service();

  const uint8_t prevBlk = blkMask;
  const uint8_t prevFlt = filteredMask;
  const bool    prevS1  = s1Stable;

  sampleSensors();
  serviceButtonS1();
  serviceStateMachine();
  serviceLed();

  if (telemetryOn && Serial.availableForWrite() >= 54) {
    const uint32_t now = millis();
    const bool changed = (blkMask != prevBlk) || (filteredMask != prevFlt) || (s1Stable != prevS1);
    if ((changed && (uint32_t)(now - lastTelMs) >= 55UL)
        || (uint32_t)(now - lastTelMs) >= (uint32_t)TEL_INTERVAL_MS) {
      printTrackLine();
    }
  }
}
