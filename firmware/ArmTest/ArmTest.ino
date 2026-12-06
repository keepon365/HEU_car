/* ============================================================================
 *  HEU_car —— 机械臂混合舵机测试固件 (ArmTest v2.1)
 * ----------------------------------------------------------------------------
 *  适配当前真实硬件配置（ZYV6 扩展板，与底盘 L298N 零冲突）：
 *    [B] Base     (J1 / D2)  —— 360° 连续旋转舵机（按住点动/限时脉冲 + 看门狗停转）
 *    [S] Shoulder (J2 / D7)  —— 180° 位置舵机（大步长缓动 + 末端过冲回拉）
 *    [E] Elbow    (J3 / D12) —— 180° 位置舵机（大步长缓动 + 末端过冲回拉）
 *    [G] Gripper  (J9 / D3)  —— 360° 连续旋转舵机（低速短脉冲 + 自动泄力防拧爆）
 *
 *  ---- 配套图形测试台 -------------------------------------------------------
 *    双击 pc-tools/arm-tester/启动机械臂测试台.bat（Edge/Chrome 打开，9600 波特率）
 *
 *  ---- 串口协议（9600 波特率，NL / CR+NL 结尾）------------------------------
 *    【180° 位置轴：S / E】
 *      S90 / E85                 抗静摩擦移动到目标角度（大步长 + 过冲回拉）
 *      SE 90,90                  同时定位右大臂 S 与左前臂 E
 *      JS+5 / JE-5               指定 180° 轴相对微调
 *      KS / KE [+|-]             原地试推(Kick)：触发一次末端过冲回拉
 *      M                         180° 两轴回参考中位(S90 E90)，360° 两轴立刻停转
 *      CSTEP  <0..30>            大步长角度（0=直达，默认 5）
 *      CMS    <0..300>           步进间隔 ms（0=直达，默认 45）
 *      COVR   <0..15>            末端过冲角度（0=关，默认 5）
 *      CHOLD  <20..600>          过冲保持时长 ms（默认 120）
 *      CDELAY <100..3000>        180° 到位自动泄力延时 ms（默认 450）
 *      CLIM   <S|E> <min> <max>  设置 180° 轴软限位
 *
 *    【360° 连续轴：B / G】
 *      RUN <B|G> <-1|0|1> <ms>   按方向以当前 speedUs 限时转动（20~3000ms 到点必停）
 *      H <B|G>  或  HB / HG      立刻刹车停转（默认 120ms 后自动 detach）
 *      C360 <B|G> <stopUs> <speedUs>  校准停转中位(1350~1650)与速度偏移(20~500)
 *
 *    【通用】
 *      CAUTO <B|S|E|G> <0|1>     开关指定轴自动泄力
 *      D <B|S|E|G> 或 DB/DS/DE/DG 单轴泄力
 *      X                         【急停】全部 4 轴立刻停转并泄力
 *      Q / ?                     回传机器状态行 / 打印帮助+状态
 * ==========================================================================*/

#include "ArmDriver.h"

/* ---- ZYV6 扩展板引脚 ---- */
const uint8_t PIN_BASE     = 2;   // J1 -> 360° 底座
const uint8_t PIN_SHOULDER = 7;   // J2 -> 180° 右大臂
const uint8_t PIN_ELBOW    = 12;  // J3 -> 180° 左前臂
const uint8_t PIN_GRIPPER  = 3;   // J9 -> 360° 夹爪

/* ---- 底盘 L298N 引脚（测试期间全部拉低锁死）---- */
const uint8_t MOTOR_PINS[] = { 5, 6, 8, 9, 10, 11 };

ArmDriver     arm;
uint8_t       activeJoint180 = ARM_SHOULDER;
ArmJointState prevStates[ARM_JOINTS] = { ARM_ST_OFF, ARM_ST_OFF, ARM_ST_OFF, ARM_ST_OFF };
uint32_t      lastPrintMs = 0;

char    cmdBuf[48];
uint8_t cmdLen = 0;

/* ---------------------------------------------------------------------------
 *  机器可读状态输出（纯 ASCII，供 Web 测试台实时解析）
 * -------------------------------------------------------------------------*/
void printConfigLine()
{
  const ArmMotionConfig &c = arm.config();
  Serial.print(F("[CFG] STEP="));  Serial.print(c.stepDeg);
  Serial.print(F(" MS="));         Serial.print(c.stepMs);
  Serial.print(F(" OVR="));        Serial.print(c.overshootDeg);
  Serial.print(F(" HOLD="));       Serial.print(c.overshootHoldMs);
  Serial.print(F(" DLY="));        Serial.println(c.detachDelayMs);
}

void printArmStateLines()
{
  // 1) 180° 位置轴：[ARM180] S=cur/target/STATE/auto/min-max E=...
  Serial.print(F("[ARM180]"));
  for (uint8_t i = 0; i < ARM_JOINTS; i++) {
    const ArmJointInfo &j = arm.joint(i);
    prevStates[i] = j.state;
    if (j.type != ARM_TYPE_180) { continue; }
    Serial.print(' ');
    Serial.print(j.key);
    Serial.print('=');
    Serial.print(j.curDeg);
    Serial.print('/');
    Serial.print(j.targetDeg);
    Serial.print('/');
    Serial.print(ArmDriver::stateTag(j.state));
    Serial.print('/');
    Serial.print(j.autoDetach ? '1' : '0');
    Serial.print('/');
    Serial.print(j.minDeg);
    Serial.print('-');
    Serial.print(j.maxDeg);
  }
  Serial.println();

  // 2) 360° 连续轴：[ARM360] B=curUs/dir/STATE/auto/stopUs/speedUs G=...
  Serial.print(F("[ARM360]"));
  for (uint8_t i = 0; i < ARM_JOINTS; i++) {
    const ArmJointInfo &j = arm.joint(i);
    if (j.type != ARM_TYPE_360) { continue; }
    Serial.print(' ');
    Serial.print(j.key);
    Serial.print('=');
    Serial.print(j.curUs);
    Serial.print('/');
    Serial.print(j.runDir);
    Serial.print('/');
    Serial.print(ArmDriver::stateTag(j.state));
    Serial.print('/');
    Serial.print(j.autoDetach ? '1' : '0');
    Serial.print('/');
    Serial.print(j.stopUs);
    Serial.print('/');
    Serial.print(j.speedUs);
  }
  Serial.println();

  lastPrintMs = millis();
}

void printHelp()
{
  Serial.println(F("=================================================="));
  Serial.println(F(" HEU_car 机械臂混合舵机测试固件 (ArmTest v2.1)"));
  Serial.println(F(" 360°轴(B底座/G夹爪): RUN B 1 150 / HB / C360 B 1500 120"));
  Serial.println(F(" 180°轴(S右臂/E左臂): S90 / E85 / SE 90,90 / JS+5 / KS"));
  Serial.println(F(" 通用: M(180回中+360停)  X(全轴急停泄力)  Q(同步)"));
  Serial.println(F("=================================================="));
  printConfigLine();
  printArmStateLines();
}

/* ---------------------------------------------------------------------------
 *  字符串解析工具
 * -------------------------------------------------------------------------*/
char toUpperAscii(char c)
{
  return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c;
}

bool parseSignedInt(const char *s, int16_t &outVal)
{
  if (*s == '\0') { return false; }
  bool neg = false;
  if (*s == '+')      { s++; }
  else if (*s == '-') { neg = true; s++; }
  if (*s == '\0') { return false; }

  int32_t acc = 0;
  while (*s != '\0') {
    if (*s < '0' || *s > '9') { return false; }
    acc = acc * 10 + (*s - '0');
    if (acc > 32000) { return false; }
    s++;
  }
  outVal = neg ? (int16_t)(-acc) : (int16_t)acc;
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

void nudge180(uint8_t idx, int16_t delta)
{
  const ArmJointInfo &j = arm.joint(idx);
  if (j.type != ARM_TYPE_180) {
    Serial.println(F("[提示] B/G 是 360° 舵机，请用 RUN 指令限时点动"));
    return;
  }
  const int16_t baseDeg = j.hasKnownPos ? (int16_t)j.targetDeg : (int16_t)j.safeMid;
  arm.moveTo(idx, baseDeg + delta);
  activeJoint180 = idx;
  printArmStateLines();
}

/* ---------------------------------------------------------------------------
 *  串口命令处理
 * -------------------------------------------------------------------------*/
void handleCmd()
{
  cmdBuf[cmdLen] = '\0';

  char *p = cmdBuf;
  while (*p == ' ' || *p == '\t') { p++; }
  int len = (int)strlen(p);
  while (len > 0 && (p[len - 1] == ' ' || p[len - 1] == '\t')) {
    p[--len] = '\0';
  }
  if (len == 0) { return; }

  // 快捷微调（作用于当前选中的 180° 轴 S/E）
  if (strcmp(p, "+") == 0)  { nudge180(activeJoint180, +5);  return; }
  if (strcmp(p, "-") == 0)  { nudge180(activeJoint180, -5);  return; }
  if (strcmp(p, "++") == 0) { nudge180(activeJoint180, +15); return; }
  if (strcmp(p, "--") == 0) { nudge180(activeJoint180, -15); return; }
  if (strcmp(p, "]") == 0)  { nudge180(activeJoint180, +1);  return; }
  if (strcmp(p, "[") == 0)  { nudge180(activeJoint180, -1);  return; }
  if (strcmp(p, "?") == 0)  { printHelp();                   return; }

  int16_t num = 0;
  if (parseSignedInt(p, num)) {
    arm.moveTo(activeJoint180, num);
    printArmStateLines();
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

  // ---- 急停 / 同步 / 180°回中 ----
  if (strcmp(head, "X") == 0 || strcmp(head, "STOP") == 0) {
    arm.detachAll();
    Serial.println(F("[急停] 全轴已停转并泄力"));
    printArmStateLines();
    return;
  }
  if (strcmp(head, "Q") == 0 || strcmp(head, "P") == 0) {
    printConfigLine();
    printArmStateLines();
    return;
  }
  if (strcmp(head, "M") == 0 || strcmp(head, "MID") == 0) {
    arm.move180Mid();
    Serial.println(F("[动作] 180°两轴回中位(S90 E90)，360°两轴已停转"));
    printArmStateLines();
    return;
  }

  // ---- 360° 限时转动：RUN <B|G> <-1|0|1> [ms] ----
  if (strcmp(head, "RUN") == 0) {
    char *tAxis = nextToken(cursor);
    char *tDir  = nextToken(cursor);
    char *tMs   = nextToken(cursor);
    int8_t idx  = tAxis ? arm.findByKey(tAxis[0]) : -1;
    int16_t dir = 0, dur = 150;
    if (idx < 0 || arm.joint((uint8_t)idx).type != ARM_TYPE_360) {
      Serial.println(F("[错误] RUN 仅支持 360° 轴 B / G，例: RUN B 1 150"));
      return;
    }
    if (!tDir || !parseSignedInt(tDir, dir)) {
      Serial.println(F("[错误] 方向须为 -1 / 0 / 1"));
      return;
    }
    if (tMs && !parseSignedInt(tMs, dur)) {
      Serial.println(F("[错误] 时长须为毫秒整数(20~3000)"));
      return;
    }
    arm.run360((uint8_t)idx, (int8_t)dir, (uint16_t)((dur < 0) ? 0 : dur));
    printArmStateLines();
    return;
  }

  // ---- 360° 刹车停转：H <B|G> 或 HB / HG ----
  if (head[0] == 'H' && hlen <= 2) {
    int8_t idx = -1;
    if (hlen == 2) {
      idx = arm.findByKey(head[1]);
    } else {
      char *tAxis = nextToken(cursor);
      if (tAxis) { idx = arm.findByKey(tAxis[0]); }
    }
    if (idx >= 0 && arm.joint((uint8_t)idx).type == ARM_TYPE_360) {
      arm.stop360((uint8_t)idx);
      printArmStateLines();
    } else {
      // 不带轴号发 H：把所有 360° 轴都立刻停转
      arm.stop360(ARM_BASE);
      arm.stop360(ARM_GRIPPER);
      printArmStateLines();
    }
    return;
  }

  // ---- 360° 参数校准：C360 <B|G> <stopUs> <speedUs> ----
  if (strcmp(head, "C360") == 0) {
    char *tAxis = nextToken(cursor);
    char *tStop = nextToken(cursor);
    char *tSpd  = nextToken(cursor);
    int8_t idx  = tAxis ? arm.findByKey(tAxis[0]) : -1;
    int16_t sUs = 1500, vUs = 120;
    if (idx >= 0 && tStop && tSpd && parseSignedInt(tStop, sUs) && parseSignedInt(tSpd, vUs)
        && arm.set360Params((uint8_t)idx, (uint16_t)sUs, (uint16_t)vUs)) {
      printArmStateLines();
    } else {
      Serial.println(F("[错误] 用法: C360 B 1500 120"));
    }
    return;
  }

  // ---- 180° 双轴同时定位：SE 90,90 ----
  if (strcmp(head, "SE") == 0) {
    char *tS = nextToken(cursor);
    char *tE = nextToken(cursor);
    int16_t sDeg = 90, eDeg = 90;
    if (tS && tE && parseSignedInt(tS, sDeg) && parseSignedInt(tE, eDeg)) {
      arm.moveTo(ARM_SHOULDER, sDeg);
      arm.moveTo(ARM_ELBOW,    eDeg);
      printArmStateLines();
    } else {
      Serial.println(F("[错误] 用法: SE 90,90"));
    }
    return;
  }

  // ---- 180° 抗静摩擦策略调参 ----
  if (strcmp(head, "CSTEP") == 0) {
    char *tk = nextToken(cursor);
    if (tk && parseSignedInt(tk, num) && num >= 0 && num <= 30) {
      arm.setStepDeg((uint8_t)num); printConfigLine();
    } else { Serial.println(F("[错误] CSTEP 0~30")); }
    return;
  }
  if (strcmp(head, "CMS") == 0) {
    char *tk = nextToken(cursor);
    if (tk && parseSignedInt(tk, num) && num >= 0 && num <= 300) {
      arm.setStepMs((uint16_t)num); printConfigLine();
    } else { Serial.println(F("[错误] CMS 0~300")); }
    return;
  }
  if (strcmp(head, "COVR") == 0) {
    char *tk = nextToken(cursor);
    if (tk && parseSignedInt(tk, num) && num >= 0 && num <= 15) {
      arm.setOvershootDeg((uint8_t)num); printConfigLine();
    } else { Serial.println(F("[错误] COVR 0~15")); }
    return;
  }
  if (strcmp(head, "CHOLD") == 0) {
    char *tk = nextToken(cursor);
    if (tk && parseSignedInt(tk, num) && num >= 20 && num <= 600) {
      arm.setOvershootHoldMs((uint16_t)num); printConfigLine();
    } else { Serial.println(F("[错误] CHOLD 20~600")); }
    return;
  }
  if (strcmp(head, "CDELAY") == 0) {
    char *tk = nextToken(cursor);
    if (tk && parseSignedInt(tk, num) && num >= 100 && num <= 3000) {
      arm.setDetachDelayMs((uint16_t)num); printConfigLine();
    } else { Serial.println(F("[错误] CDELAY 100~3000")); }
    return;
  }
  if (strcmp(head, "CAUTO") == 0) {
    char *tAxis = nextToken(cursor);
    char *tVal  = nextToken(cursor);
    int8_t idx  = tAxis ? arm.findByKey(tAxis[0]) : -1;
    if (idx >= 0 && tVal && parseSignedInt(tVal, num)) {
      arm.setAutoDetach((uint8_t)idx, num != 0);
      printArmStateLines();
    } else { Serial.println(F("[错误] 用法: CAUTO B 1")); }
    return;
  }
  if (strcmp(head, "CLIM") == 0) {
    char *tAxis = nextToken(cursor);
    char *tMin  = nextToken(cursor);
    char *tMax  = nextToken(cursor);
    int8_t idx  = tAxis ? arm.findByKey(tAxis[0]) : -1;
    int16_t lo = 0, hi = 180;
    if (idx >= 0 && tMin && tMax && parseSignedInt(tMin, lo) && parseSignedInt(tMax, hi)
        && lo >= 0 && lo <= 180 && hi >= 0 && hi <= 180
        && arm.setLimits((uint8_t)idx, (uint8_t)lo, (uint8_t)hi)) {
      printArmStateLines();
    } else { Serial.println(F("[错误] 用法: CLIM S 30 150（仅180°轴）")); }
    return;
  }

  // ---- 单轴泄力：D / DB / DS / DE / DG ----
  if (head[0] == 'D' && hlen <= 2) {
    uint8_t idx = activeJoint180;
    if (hlen == 2) {
      int8_t found = arm.findByKey(head[1]);
      if (found < 0) { Serial.println(F("[错误] 未知关节")); return; }
      idx = (uint8_t)found;
    } else {
      char *tAxis = nextToken(cursor);
      if (tAxis) {
        int8_t found = arm.findByKey(tAxis[0]);
        if (found >= 0) { idx = (uint8_t)found; }
      }
    }
    arm.detachJoint(idx);
    printArmStateLines();
    return;
  }

  // ---- 180° 原地试推：KS / KE [+|-] ----
  if (head[0] == 'K' && hlen <= 3) {
    uint8_t idx = activeJoint180;
    int8_t  dir = 0;
    if (hlen >= 2) {
      int8_t found = arm.findByKey(head[1]);
      if (found < 0) { Serial.println(F("[错误] 未知关节")); return; }
      idx = (uint8_t)found;
    }
    if (hlen == 3) {
      if (head[2] == '+')      { dir = +1; }
      else if (head[2] == '-') { dir = -1; }
    }
    if (arm.kick(idx, dir)) {
      printArmStateLines();
    } else {
      Serial.println(F("[提示] Kick 仅适用于已激活的 180° 轴 (S/E)"));
    }
    return;
  }

  // ---- 180° 相对点动：JS+5 / JE-5 ----
  if (head[0] == 'J' && hlen >= 3) {
    int8_t idx = arm.findByKey(head[1]);
    if (idx >= 0 && parseSignedInt(head + 2, num)) {
      nudge180((uint8_t)idx, num);
      return;
    }
  }

  // ---- 单轴角度：仅允许 S / E（对 B / G 拦截提醒，防误发角度把 360° 轴拧爆）----
  int8_t jIdx = arm.findByKey(head[0]);
  if (jIdx >= 0) {
    if (arm.joint((uint8_t)jIdx).type == ARM_TYPE_360) {
      Serial.print(F("[拦截] "));
      Serial.print(arm.joint((uint8_t)jIdx).key);
      Serial.println(F(" 是 360° 连续舵机，禁止绝对角度控制！请用 RUN/H。"));
      return;
    }
    if (head[1] == '\0') {
      char *tk = nextToken(cursor);
      activeJoint180 = (uint8_t)jIdx;
      if (tk && parseSignedInt(tk, num)) {
        arm.moveTo((uint8_t)jIdx, num);
      }
      printArmStateLines();
      return;
    } else if (parseSignedInt(head + 1, num)) {
      activeJoint180 = (uint8_t)jIdx;
      arm.moveTo((uint8_t)jIdx, num);
      printArmStateLines();
      return;
    }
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

  if (cmdLen > 0 && (uint32_t)(millis() - lastRxMs) > 500) {
    cmdLen = 0;
  }
}

/* ---------------------------------------------------------------------------
 *  setup() / loop()
 * -------------------------------------------------------------------------*/
void setup()
{
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS); i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }

  arm.begin(PIN_BASE, PIN_SHOULDER, PIN_ELBOW, PIN_GRIPPER);

  Serial.begin(9600);
  delay(200);
  printHelp();
}

void loop()
{
  serviceSerial();

  if (arm.service()) {
    bool stateChanged = false;
    for (uint8_t i = 0; i < ARM_JOINTS; i++) {
      if (arm.joint(i).state != prevStates[i]) {
        stateChanged = true;
        break;
      }
    }
    if (stateChanged || (uint32_t)(millis() - lastPrintMs) >= 160) {
      printArmStateLines();
    }
  }
}
