/* ============================================================================
 *  HEU_car —— 四路寻迹与 S1 独立测试二合一固件 (LineTracker v3.3 三段全白容错版)
 * ----------------------------------------------------------------------------
 *  核心特点：
 *    1. 实测对齐引脚序：{ D4(X1最左), A0(X2中左/TR), A4(X3中右/红外), A1(X4最右/EC) }
 *       实测对齐极性：黑线(亮灯) = LOW(0)，白底(灭灯) = HIGH(1)
 *    2. 平滑加权 PD 纯正向差速（默认 PIV=0，绝不倒转回退；可随时在控制台改大）：
 *       - 默认纯直驱（TL=0, TR=0, GL=256, GR=256），附带可调死区底限 MIN(65)；
 *    3. 三段式全白 (0000) 容错（全部支持控制台在线调）：
 *       - 第 1 段 · 惯性保持：弯道全白前 WHMS(180ms) 延续上一拍差速，直线居中全白前
 *         SWMS(600ms) 保持稳稳直行，彻底抗直线反光/短暂漏检；
 *       - 第 2 段 · 确认找线：超时仍全白才按离开前方向以 SRCH(160) 正向推回黑线；
 *       - 第 3 段 · 飞车保护：持续全白超 LOST(2500ms) 自动刹停报警。
 *    4. 静止/停点 3s 再起步双轮破静摩脉冲（KICK=155 / KMS=150ms），防弯道停点卡死。
 * ==========================================================================*/

#include <Arduino.h>
#include <EEPROM.h>
#include "MotorDriver.h"

/* ---- 引脚定义（按实测逐路遮挡表对齐，从左到右 X1 -> X4）---- */
// 若后续将 A4(红外口) 的线挪到完全空闲的 A5，只需把下面的 PIN_X3 改为 A5
const uint8_t PIN_X3 = A4;
const uint8_t TRACK_PINS[4] = {
  4,      // 物理 X1 最左 (D4)
  A0,     // 物理 X2 中左 (CSB1-TR)
  PIN_X3, // 物理 X3 中右 (红外口 A4，若不稳定建议改插 A5)
  A1      // 物理 X4 最右 (CSB1-EC)
};

const uint8_t PIN_S1   = A2;  // 红色按键 S1（外接 4.7K 下拉，按下为 HIGH）
const uint8_t PIN_BUZZ = A3;  // 蜂鸣器（软件方波）
const uint8_t PIN_LED  = 13;  // 板载指示灯

/* ---- 状态机定义 ---- */
enum TrackState : uint8_t {
  ST_IDLE = 0,       // 待机（停稳，等待 S1 或电脑指令）
  ST_WAIT_START,     // 按下 S1 后等待 3s 倒计时
  ST_TRACK,          // 正常自动寻迹（监听停点）
  ST_PAUSE,          // 到达停点 1..4，驻留等待 3s
  ST_LEAVE_STOP,     // 离开当前停点横线阶段（破静摩起步 + 冷却防重计）
  ST_DONE,           // 遇到第 5 个停点，任务完成停稳（再按 S1 重新开始）
  ST_MANUAL          // 工作台手动调试/定时直跑模式
};

/* ---- 全部可调参数（持久化存 EEPROM）---- */
struct TrackConfig {
  uint8_t  baseSpeed;       // 寻迹巡航基础速度 (50..200, 默认 108)
  uint8_t  maxSpeed;        // 外轮最高速度上限 (80..255, 默认 185)
  uint8_t  kp;              // 加权 PD 转向比例 KP (0..100, 默认 40)
  uint8_t  kd;              // 加权 PD 微分阻尼 KD (0..100, 默认 14)
  uint8_t  pivotMax;        // 急弯/找线内轮反转上限 (0..180, 默认 0 = 纯正向不倒转)
  uint8_t  kickPwm;         // 静止/停点再起步破静摩脉冲力度 (80..230, 默认 155)
  uint16_t kickMs;          // 破静摩脉冲时长 ms (0..400, 默认 150)
  uint16_t whiteHoldMs;     // 弯道全白惯性保持时长 ms (0..1500, 默认 180)
  uint16_t straightWhiteMs; // 直线居中全白继续直行时长 ms (0..2500, 默认 600)
  uint8_t  searchOut;       // 确认丢线后外轮找线推力 (80..255, 默认 160)
  uint16_t waitStartMs;     // 按 S1 后启动等待时长 ms (默认 3000)
  uint16_t stopPauseMs;     // 停点停留时长 ms (默认 3000)
  uint8_t  stopTarget;      // 目标停点总数 (默认 5)
  uint8_t  stopMinProbes;   // 停点最少压黑路数 (3 或 4，默认 3)
  uint16_t stopConfirmMs;   // 停点横线确认防抖 ms (默认 40)
  uint16_t stopCooldownMs;  // 离开停点防重复计数冷却 ms (默认 800)
  uint16_t lostTimeoutMs;   // 持续全白自动停机保护 ms (0=关闭，默认 2500)
  bool     blackIsLow;      // true: 压黑线=LOW(0)（实测默认）; false: 黑线=HIGH(1)
  bool     buzzerOn;        // true: 蜂鸣器提示音开
};

/* ---- EEPROM 存档结构（v7: 默认纯正向 PIV=0 + 三段式全白容错参数）---- */
const int      EE_BASE_ADDR = 32;
const uint16_t EE_MAGIC     = 0x544Cu;
const uint8_t  EE_VERSION   = 7;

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

TrackState  state         = ST_IDLE;
uint32_t    stateStartMs  = 0;
uint8_t     stopCount     = 0;

uint8_t  rawMask          = 0;   // bit3=X1 .. bit0=X4 原始电平
uint8_t  blkMask          = 0;   // bit3=X1 .. bit0=X4 黑线状态 (1=压黑)
int8_t   curErr           = 0;   // -30..+30
int8_t   prevErr          = 0;
int8_t   lastValidErr     = 0;   // 离开黑线前最后一次真实误差（0=直线居中，非0=弯道偏移）
int8_t   lastErrDir       = -1;  // 最近一次非零偏转方向 (-1左, +1右)
int16_t  lastGoodL        = 108; // 离开黑线前最后一次正常驱动指令，用于全白第 1 段惯性保持
int16_t  lastGoodR        = 108;
uint32_t lastCtrlMs       = 0;
uint32_t launchMs         = 0;   // 每次从静止起步的时间戳（用于破静摩 Kick）
uint32_t stopHitStartMs   = 0;
uint32_t leaveClearMs     = 0;
uint32_t lostStartMs      = 0;
uint8_t  lastCountdownSec = 0;

// S1 按键消抖状态（外接 4.7K 下拉，按下 = HIGH）
bool     s1RawPrev        = false;
bool     s1Stable         = false;
uint32_t s1BounceMs       = 0;

// 手动调试模式状态
bool     manualTimed      = false;
uint32_t manualExpireMs   = 0;
int16_t  manualL          = 0;
int16_t  manualR          = 0;
bool     manualKick       = false;

// 遥测流控（单行 ≤52B < UNO 63B 串口缓冲，零阻塞）
bool     telemetryOn      = true;
uint32_t lastTelMs        = 0;
const uint16_t TEL_INTERVAL_MS = 120;

char     cmdBuf[48];
uint8_t  cmdLen           = 0;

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
  cfg.baseSpeed       = 108;   // 巡航基础速度（慢稳有力）
  cfg.maxSpeed        = 185;   // 纯正向过弯外轮最高速度
  cfg.kp              = 40;    // 加权 PD 比例系数
  cfg.kd              = 14;    // 加权 PD 微分阻尼
  cfg.pivotMax        = 0;     // ★ 默认 0 = 纯正向差速，绝不倒转回退！
  cfg.kickPwm         = 155;   // 静止/停点再起步破静摩脉冲力度
  cfg.kickMs          = 150;   // 破静摩脉冲时长 ms
  cfg.whiteHoldMs     = 180;   // 弯道全白惯性保持时长 ms
  cfg.straightWhiteMs = 600;   // 直线居中全白继续直行时长 ms
  cfg.searchOut       = 160;   // 确认丢线后找线外轮推力
  cfg.waitStartMs     = 3000;
  cfg.stopPauseMs     = 3000;
  cfg.stopTarget      = 5;
  cfg.stopMinProbes   = 3;
  cfg.stopConfirmMs   = 40;
  cfg.stopCooldownMs  = 800;
  cfg.lostTimeoutMs   = 2500;
  cfg.blackIsLow      = true;  // 实测表格+原理图双确认：黑线(亮灯)=LOW(0)
  cfg.buzzerOn        = true;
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

  if (p.motorCfg.gainL < 150 || p.motorCfg.gainL > 400) { return false; }
  if (p.motorCfg.gainR < 150 || p.motorCfg.gainR > 400) { return false; }
  if (p.trackCfg.baseSpeed < 50 || p.trackCfg.baseSpeed > 220) { return false; }
  if (p.trackCfg.stopTarget < 1 || p.trackCfg.stopTarget > 10) { return false; }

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
 *  传感器采样与停点横线判断
 * ==========================================================================*/
void sampleSensors()
{
  uint8_t raw = 0;
  uint8_t blk = 0;
  for (uint8_t i = 0; i < 4; i++) {
    const uint8_t v      = (digitalRead(TRACK_PINS[i]) == HIGH) ? 1u : 0u;
    const uint8_t bitPos = (uint8_t)(3u - i); // bit3=X1 .. bit0=X4
    if (v) { raw |= (uint8_t)(1u << bitPos); }
    const bool isBlack = cfg.blackIsLow ? (v == 0u) : (v != 0u);
    if (isBlack) { blk |= (uint8_t)(1u << bitPos); }
  }
  rawMask = raw;
  blkMask = blk;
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
 *  遥测输出（纯 ASCII，[TRK] 单行 ≤52B 且不阻塞）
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
  // [TRK] <ST> <CNT>/<TGT> <REM> <RAW> <BLK> <ERR> <L> <R> <S1>
  Serial.print(F("[TRK] "));  Serial.print(stateName(state));
  Serial.print(' ');          Serial.print(stopCount);
  Serial.print('/');          Serial.print(cfg.stopTarget);
  Serial.print(' ');          Serial.print(remainingMs());
  Serial.print(' ');          print4Bits(rawMask);
  Serial.print(' ');          print4Bits(blkMask);
  Serial.print(' ');          Serial.print(curErr);
  Serial.print(' ');          Serial.print(motor.outLeft());
  Serial.print(' ');          Serial.print(motor.outRight());
  Serial.print(' ');          Serial.println(s1Stable ? '1' : '0');
  lastTelMs = millis();
}

void printMotorLine()
{
  const MotorConfig &m = motor.config();
  Serial.print(F("[MOT] TL="));   Serial.print(m.trimL);
  Serial.print(F(" TR="));        Serial.print(m.trimR);
  Serial.print(F(" GL="));        Serial.print(m.gainL);
  Serial.print(F(" GR="));        Serial.print(m.gainR);
  Serial.print(F(" MIN="));       Serial.print(m.minPwm);
  Serial.print(F(" SW="));        Serial.print(m.swapLR ? '1' : '0');
  Serial.print(F(" IL="));        Serial.print(m.invL   ? '1' : '0');
  Serial.print(F(" IR="));        Serial.print(m.invR   ? '1' : '0');
  Serial.print(F(" POL="));       Serial.println(cfg.blackIsLow ? '1' : '0');
}

void printCfgLine()
{
  Serial.print(F("[CFG] SPD="));  Serial.print(cfg.baseSpeed);
  Serial.print(F(" MAX="));       Serial.print(cfg.maxSpeed);
  Serial.print(F(" KP="));        Serial.print(cfg.kp);
  Serial.print(F(" KD="));        Serial.print(cfg.kd);
  Serial.print(F(" PIV="));       Serial.print(cfg.pivotMax);
  Serial.print(F(" KICK="));      Serial.print(cfg.kickPwm);
  Serial.print(F(" KMS="));       Serial.print(cfg.kickMs);
  Serial.print(F(" WHMS="));      Serial.print(cfg.whiteHoldMs);
  Serial.print(F(" SWMS="));      Serial.print(cfg.straightWhiteMs);
  Serial.print(F(" SRCH="));      Serial.print(cfg.searchOut);
  Serial.print(F(" WMS="));       Serial.print(cfg.waitStartMs);
  Serial.print(F(" PMS="));       Serial.print(cfg.stopPauseMs);
  Serial.print(F(" TGT="));       Serial.print(cfg.stopTarget);
  Serial.print(F(" MINP="));      Serial.print(cfg.stopMinProbes);
  Serial.print(F(" CFMS="));      Serial.print(cfg.stopConfirmMs);
  Serial.print(F(" CDMS="));      Serial.print(cfg.stopCooldownMs);
  Serial.print(F(" LOST="));      Serial.print(cfg.lostTimeoutMs);
  Serial.print(F(" BUZ="));       Serial.print(cfg.buzzerOn ? '1' : '0');
  Serial.print(F(" TEL="));       Serial.println(telemetryOn ? '1' : '0');
}

void printAllSync()
{
  printMotorLine();
  printCfgLine();
  printTrackLine();
}

void printHelp()
{
  Serial.println(F("=================================================="));
  Serial.println(F(" HEU_car 四路寻迹加权PD固件 (LineTracker v3.3)"));
  Serial.println(F(" 探头: X1=D4(左) X2=A0(TR) X3=A4(红外) X4=A1(EC右) | 黑线=LOW"));
  Serial.println(F(" 默认纯正向差速(PIV=0) + 三段全白容错(WHMS/SWMS/SRCH)"));
  Serial.println(F(" 启停: S1(等3s启动) GO(立即寻迹) X(急停) Q(同步)"));
  Serial.println(F(" 手动: MF/MB/ML/MR MFL/MFR RUN <ms> | W存盘 DEF重置"));
  Serial.println(F("=================================================="));
  printAllSync();
}

/* ============================================================================
 *  状态切换辅助
 * ==========================================================================*/
void enterIdle(bool playAbortBeep)
{
  motor.brake();
  state          = ST_IDLE;
  stateStartMs   = millis();
  stopHitStartMs = 0;
  lostStartMs    = 0;
  manualTimed    = false;
  manualKick     = false;
  if (playAbortBeep) {
    buzzPlay(SEQ_ABORT, sizeof(SEQ_ABORT) / sizeof(SEQ_ABORT[0]));
  }
  printTrackLine();
}

void enterWaitStart()
{
  motor.brake();
  stopCount        = 0;
  stopHitStartMs   = 0;
  leaveClearMs     = 0;
  lostStartMs      = 0;
  curErr           = 0;
  prevErr          = 0;
  lastValidErr     = 0;
  lastErrDir       = -1;
  lastGoodL        = (int16_t)cfg.baseSpeed;
  lastGoodR        = (int16_t)cfg.baseSpeed;
  state            = ST_WAIT_START;
  stateStartMs     = millis();
  lastCountdownSec = (uint8_t)((cfg.waitStartMs + 999UL) / 1000UL);
  buzzPlay(SEQ_TICK, sizeof(SEQ_TICK) / sizeof(SEQ_TICK[0]));
  Serial.println(F("[流程] S1 触发，3s 倒计时..."));
  printTrackLine();
}

void enterTracking(bool resetCounter)
{
  if (resetCounter) {
    stopCount    = 0;
    lastValidErr = 0;
    lastErrDir   = -1;
  }
  prevErr        = 0;
  lastGoodL      = (int16_t)cfg.baseSpeed;
  lastGoodR      = (int16_t)cfg.baseSpeed;
  stopHitStartMs = 0;
  leaveClearMs   = 0;
  lostStartMs    = 0;
  state          = ST_TRACK;
  stateStartMs   = millis();
  launchMs       = stateStartMs; // 静止起步破静摩脉冲！
  lastCtrlMs     = stateStartMs;
  buzzPlay(SEQ_LAUNCH, sizeof(SEQ_LAUNCH) / sizeof(SEQ_LAUNCH[0]));
  Serial.println(F("[流程] 破静摩起步，开始加权 PD 寻迹！"));
  printTrackLine();
}

void enterPause()
{
  motor.brake();
  stopHitStartMs = 0;
  lostStartMs    = 0;
  state          = ST_PAUSE;
  stateStartMs   = millis();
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
  prevErr        = 0;
  lastValidErr   = 0; // 刚过停点横线默认先稳步直行
  lastGoodL      = (int16_t)cfg.baseSpeed;
  lastGoodR      = (int16_t)cfg.baseSpeed;
  stopHitStartMs = 0;
  leaveClearMs   = 0;
  lostStartMs    = 0;
  state          = ST_LEAVE_STOP;
  stateStartMs   = millis();
  launchMs       = stateStartMs; // 停满 3s 再起步，强制双轮破静摩脉冲踹开万向轮！
  lastCtrlMs     = stateStartMs;
  buzzPlay(SEQ_TICK, sizeof(SEQ_TICK) / sizeof(SEQ_TICK[0]));
  Serial.println(F("[流程] 驻留结束，破静摩再起步离开横线..."));
  printTrackLine();
}

void enterDone()
{
  motor.brake();
  stopHitStartMs = 0;
  lostStartMs    = 0;
  state          = ST_DONE;
  stateStartMs   = millis();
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
 *  ★ 核心加权 PD 差速寻迹 + 停点再起步破静摩脉冲（100Hz，完全非阻塞）
 * ==========================================================================*/
static void applyDualWheelKick(int16_t &leftCmd, int16_t &rightCmd, uint8_t kickPwm)
{
  // 专治「停点停满 3s 后歪万向轮/单轮为0起不来」：
  // 起步前 kickMs 内，确保两轮都有足够力矩同时破开静摩擦（同时保留转向方向）
  const int16_t kFull = (int16_t)kickPwm;
  const int16_t kMin  = (int16_t)((kickPwm > 105) ? (kickPwm - 40) : 95);

  if (leftCmd == 0 && rightCmd == 0) {
    leftCmd  = kFull;
    rightCmd = kFull;
    return;
  }

  // 若有一轮被 PD 压到 0（如弯道停点处 1100），起步瞬间不要让它死停，给同向辅助或反打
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

  // 同向直行/微偏：较快轮至少到 kFull，较慢轮至少到 kMin（防止单边卡死）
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

  // 反向原地转：两轮都抬到至少 kMin 以上，确保原地转破开静摩擦
  if (leftCmd > 0 && leftCmd < kFull)   { leftCmd  = kFull; }
  if (leftCmd < 0 && -leftCmd < kMin)   { leftCmd  = -kMin; }
  if (rightCmd > 0 && rightCmd < kFull) { rightCmd = kFull; }
  if (rightCmd < 0 && -rightCmd < kMin) { rightCmd = -kMin; }
}

void runWeightedPdStep(uint32_t now, bool allowStopDetect)
{
  // ---- 1) 停点横线检测与离点冷却 ----
  const bool barHit = isStopBarPattern(blkMask);

  if (allowStopDetect) {
    if (barHit) {
      if (stopHitStartMs == 0) {
        stopHitStartMs = now;
      } else if ((uint32_t)(now - stopHitStartMs) >= (uint32_t)cfg.stopConfirmMs) {
        stopCount++;
        if (stopCount >= cfg.stopTarget) { enterDone(); }
        else                             { enterPause(); }
        return;
      }
    } else {
      stopHitStartMs = 0;
    }
  } else {
    if (!barHit) {
      if (leaveClearMs == 0) { leaveClearMs = now; }
    } else {
      leaveClearMs = 0;
    }
    const bool cooled  = ((uint32_t)(now - stateStartMs) >= (uint32_t)cfg.stopCooldownMs);
    const bool cleared = (leaveClearMs != 0 && (uint32_t)(now - leaveClearMs) >= 20UL);
    if (cooled && cleared) {
      state = ST_TRACK;
      Serial.println(F("[流程] 已离开横线，恢复停点监测"));
      printTrackLine();
    }
  }

  // ---- 2) 加权误差解算 + 三段式全白容错 ----
  static const int8_t WEIGHTS[4] = { -30, -10, +10, +30 };
  int16_t sumW = 0;
  uint8_t cnt  = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (blkMask & (uint8_t)(1u << (3u - i))) {
      sumW += WEIGHTS[i];
      cnt++;
    }
  }

  int16_t leftCmd  = 0;
  int16_t rightCmd = 0;

  if (cnt == 0) {
    // 4 路全白 (0000) —— 三段式分级处理
    if (lostStartMs == 0) {
      lostStartMs = now;
    }
    const uint32_t lostDur = now - lostStartMs;

    // 第 3 段：长时间持续全白（拎起或跑飞）→ 安全刹停
    if (cfg.lostTimeoutMs > 0 && lostDur >= (uint32_t)cfg.lostTimeoutMs) {
      Serial.println(F("[保护] 持续全白超时，自动刹车"));
      motor.brake();
      state        = ST_IDLE;
      stateStartMs = now;
      buzzPlay(SEQ_ALARM, sizeof(SEQ_ALARM) / sizeof(SEQ_ALARM[0]));
      printTrackLine();
      return;
    }

    // 根据离开黑线前是「直线居中」还是「弯道偏转」决定惯性保持窗长
    const uint16_t graceMs = (lastValidErr == 0)
                           ? ((cfg.straightWhiteMs > cfg.whiteHoldMs) ? cfg.straightWhiteMs : cfg.whiteHoldMs)
                           : cfg.whiteHoldMs;

    if (lostDur < (uint32_t)graceMs) {
      // 第 1 段：短时白底容错 —— 稳稳延续离开黑线前的动作，绝不突然乱甩
      if (lastValidErr == 0) {
        curErr   = 0;
        leftCmd  = (int16_t)cfg.baseSpeed;
        rightCmd = (int16_t)cfg.baseSpeed;
      } else {
        curErr   = lastValidErr;
        leftCmd  = lastGoodL;
        rightCmd = lastGoodR;
      }
      prevErr = curErr;
    } else {
      // 第 2 段：确认真偏出黑线 —— 按离开方向正向差速推回（默认 PIV=0 不倒转）
      const int8_t dir = (lastValidErr != 0) ? ((lastValidErr < 0) ? -1 : +1) : lastErrDir;
      curErr = (dir < 0) ? -30 : +30;
      const int16_t outerSpd = (int16_t)cfg.searchOut;
      const int16_t innerSpd = -(int16_t)cfg.pivotMax;
      if (dir < 0) {
        leftCmd  = innerSpd;
        rightCmd = outerSpd;
      } else {
        leftCmd  = outerSpd;
        rightCmd = innerSpd;
      }
      prevErr = curErr;
    }
  } else {
    // 正常压到黑线：清零全白计时，执行平滑加权 PD 差速
    lostStartMs = 0;
    if (cnt == 4) {
      curErr = 0; // 四路全黑(横线)：保持直行穿过
    } else {
      curErr = (int8_t)(sumW / (int16_t)cnt);
    }

    lastValidErr = curErr;
    if (curErr < 0)      { lastErrDir = -1; }
    else if (curErr > 0) { lastErrDir = +1; }

    const int16_t dErr = (int16_t)curErr - (int16_t)prevErr;
    const int32_t turn = ((int32_t)cfg.kp * (int32_t)curErr
                        + (int32_t)cfg.kd * (int32_t)dErr) / 10L;

    leftCmd  = (int16_t)cfg.baseSpeed + (int16_t)turn;
    rightCmd = (int16_t)cfg.baseSpeed - (int16_t)turn;

    const int16_t minAllowed = -(int16_t)cfg.pivotMax; // 默认 0 = 纯正向不倒转
    const int16_t maxAllowed = (int16_t)cfg.maxSpeed;
    if (leftCmd  > maxAllowed) { leftCmd  = maxAllowed; }
    if (leftCmd  < minAllowed) { leftCmd  = minAllowed; }
    if (rightCmd > maxAllowed) { rightCmd = maxAllowed; }
    if (rightCmd < minAllowed) { rightCmd = minAllowed; }

    lastGoodL = leftCmd;
    lastGoodR = rightCmd;
    prevErr   = curErr;
  }

  // ---- 3) 静止起步 / 停点再起步破静摩脉冲 ----
  if (cfg.kickMs > 0 && (uint32_t)(now - launchMs) < (uint32_t)cfg.kickMs) {
    applyDualWheelKick(leftCmd, rightCmd, cfg.kickPwm);
  }

  motor.drive(leftCmd, rightCmd);
}

void serviceStateMachine()
{
  const uint32_t now = millis();

  switch (state) {
    case ST_IDLE:
    case ST_DONE:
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
      if ((uint32_t)(now - lastCtrlMs) >= 10UL) {
        lastCtrlMs = now;
        runWeightedPdStep(now, state == ST_TRACK);
      }
      break;
    }

    case ST_MANUAL: {
      if ((int32_t)(now - manualExpireMs) >= 0) {
        motor.brake();
        state       = ST_IDLE;
        manualTimed = false;
        manualKick  = false;
        printTrackLine();
      } else if ((uint32_t)(now - lastCtrlMs) >= 10UL) {
        lastCtrlMs = now;
        int16_t l = manualL;
        int16_t r = manualR;
        if (manualKick && cfg.kickMs > 0 && (uint32_t)(now - launchMs) < (uint32_t)cfg.kickMs) {
          applyDualWheelKick(l, r, cfg.kickPwm);
        }
        motor.drive(l, r);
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

void startManualDrive(int16_t lCmd, int16_t rCmd, uint16_t durMs, bool timed, bool useKick)
{
  const bool wasStopped = !motor.isMoving();
  const uint32_t now    = millis();
  state          = ST_MANUAL;
  stateStartMs   = now;
  lastCtrlMs     = now;
  manualL        = lCmd;
  manualR        = rCmd;
  manualTimed    = timed;
  manualExpireMs = now + (uint32_t)durMs;
  if (wasStopped && useKick) {
    launchMs   = now;
    manualKick = true;
  } else if (!useKick) {
    manualKick = false;
  }

  int16_t l = lCmd;
  int16_t r = rCmd;
  if (manualKick && cfg.kickMs > 0 && (uint32_t)(now - launchMs) < (uint32_t)cfg.kickMs) {
    applyDualWheelKick(l, r, cfg.kickPwm);
  }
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
  const int16_t spin = (cfg.pivotMax > 115) ? (int16_t)cfg.pivotMax : 120;
  if (strcmp(head, "MF")  == 0) { startManualDrive(+spd,  +spd,  450, false, true);  return; }
  if (strcmp(head, "MB")  == 0) { startManualDrive(-spd,  -spd,  450, false, true);  return; }
  if (strcmp(head, "ML")  == 0) { startManualDrive(-spin, +spin, 450, false, true);  return; }
  if (strcmp(head, "MR")  == 0) { startManualDrive(+spin, -spin, 450, false, true);  return; }
  if (strcmp(head, "MFL") == 0) { startManualDrive(+spin,     0, 450, false, false); return; }
  if (strcmp(head, "MFR") == 0) { startManualDrive(    0, +spin, 450, false, false); return; }

  if (strcmp(head, "RUN") == 0) {
    char *tMs = nextToken(cursor);
    v1 = 2000;
    if (tMs && !parseSignedInt(tMs, v1)) {
      Serial.println(F("[错误] 用法: RUN 2000 (200~5000ms)"));
      return;
    }
    if (v1 < 200)  { v1 = 200; }
    if (v1 > 5000) { v1 = 5000; }
    Serial.print(F("[测试] 破静摩定时直跑 ")); Serial.print(v1); Serial.println(F("ms"));
    startManualDrive(+spd, +spd, (uint16_t)v1, true, true);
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
      startManualDrive((int16_t)v1, (int16_t)v2, (uint16_t)v3, true, false);
    } else {
      Serial.println(F("[错误] 用法: MDRV 110 110 2000"));
    }
    return;
  }

  // ---- 电机偏置/倍率/死区底限 ----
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
  if (strcmp(head, "CMIN") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    motor.setMinPwm((uint8_t)((v1 < 0) ? 0 : v1)); printMotorLine(); return;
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
    sampleSensors();
    printTrackLine();
    return;
  }

  // ---- 加权 PD、破静摩脉冲与停点参数 ----
  if (strcmp(head, "CSPD") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.baseSpeed = (uint8_t)((v1 < 50) ? 50 : ((v1 > 200) ? 200 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CMAX") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.maxSpeed = (uint8_t)((v1 < 80) ? 80 : ((v1 > 255) ? 255 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CKP") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.kp = (uint8_t)((v1 < 0) ? 0 : ((v1 > 100) ? 100 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CKD") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.kd = (uint8_t)((v1 < 0) ? 0 : ((v1 > 100) ? 100 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CPIV") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.pivotMax = (uint8_t)((v1 < 0) ? 0 : ((v1 > 180) ? 180 : v1));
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
  if (strcmp(head, "CWHMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.whiteHoldMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 1500) ? 1500 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CSWMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.straightWhiteMs = (uint16_t)((v1 < 0) ? 0 : ((v1 > 2500) ? 2500 : v1));
    printCfgLine(); return;
  }
  if (strcmp(head, "CSRCH") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.searchOut = (uint8_t)((v1 < 80) ? 80 : ((v1 > 255) ? 255 : v1));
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
  if (strcmp(head, "CCDMS") == 0 && parseSignedInt(nextToken(cursor), v1)) {
    cfg.stopCooldownMs = (uint16_t)((v1 < 200) ? 200 : ((v1 > 3000) ? 3000 : v1));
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
    Serial.println(F("[EEPROM] 全部参数已保存"));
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

  Serial.begin(9600);
  Serial.println(loaded ? F("[启动] 已加载 EEPROM 存档参数 (v7)")
                        : F("[启动] 使用出厂默认参数 (v3.3 纯正向PD+三段全白容错)"));
  printHelp();
}

void loop()
{
  serviceSerial();
  serviceBuzzer();
  motor.service();

  const uint8_t prevBlk = blkMask;
  const bool    prevS1  = s1Stable;

  sampleSensors();
  serviceButtonS1();
  serviceStateMachine();
  serviceLed();

  if (telemetryOn && Serial.availableForWrite() >= 54) {
    const uint32_t now = millis();
    const bool changed = (blkMask != prevBlk) || (s1Stable != prevS1);
    if ((changed && (uint32_t)(now - lastTelMs) >= 65UL)
        || (uint32_t)(now - lastTelMs) >= (uint32_t)TEL_INTERVAL_MS) {
      printTrackLine();
    }
  }
}
