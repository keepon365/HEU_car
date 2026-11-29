/* ============================================================================
 *  HEU_car —— 机械臂组装后安全测试与标定固件 (ArmTest)
 * ----------------------------------------------------------------------------
 *  用途：
 *    1) 验证组装完成后的 4 颗舵机（meArm 构型）接线、转向与联动是否正常
 *    2) 逐轴缓慢点动，实测每个关节的安全机械限位 [minDeg, maxDeg]
 *    3) 记录标准几何姿态下的各轴角度，为后续笛卡尔坐标（逆运动学）标定提供数据
 *
 *  ---- ZYV6 扩展板接线（与底盘 L298N 零冲突）-------------------------------
 *    面向机械臂前方（从机械臂背后往夹爪方向看）：
 *      [B] Base     底座水平旋转      →  扩展板 J1  (Arduino D2)
 *      [S] Shoulder 右侧舵机(大臂)    →  扩展板 J2  (Arduino D7)
 *      [E] Elbow    左侧舵机(前臂)    →  扩展板 J3  (Arduino D12)
 *      [G] Gripper  前端夹爪开合      →  扩展板 J9  (Arduino D3)
 *
 *    ★ 电源注意：
 *      · 4 颗舵机同时动作建议用独立 5V/3A 降压供电并与 UNO 共地(GND)；
 *      · 本固件上电会自动拉低底盘电机引脚(D5/D6/D8~D11)，防止车轮误转；
 *      · 烧录和 USB 串口调试前请先拔掉 HC-05 蓝牙模块（避免与 D0/D1 冲突）。
 *
 *  ---- 安全机制 -------------------------------------------------------------
 *    · 上电默认 4 颗舵机全部【泄力(detach)】，绝不擅自猛打到 90° 损坏连杆；
 *    · 已使能舵机全部采用【非阻塞平滑缓动】（默认 15ms/度），温柔不冲击；
 *    · 随时发送 X 可【一键全轴急停泄力】，听到舵机滋滋堵转立刻敲 X！
 *
 *  ---- 串口监视器命令（9600 波特率，行结束符选 NL 或 CR+NL）-----------------
 *    B / S / E / G     选中当前调试关节（底座/右大臂/左前臂/夹爪）
 *    B90 / S90 / ...   使能指定关节并平滑移动到目标角度（例：B90、G60）
 *    <数字>            让当前选中关节平滑移动到该角度（例：105）
 *    +  /  -           当前关节 +5° / -5°
 *    ++ / --           当前关节 +15° / -15°
 *    ]  /  [           当前关节 +1° / -1°（精调限位/零点）
 *    D                 仅对当前选中关节泄力 (detach)
 *    X                 【急停】全部 4 颗舵机立刻泄力 (detach)
 *    M                 全部 4 颗舵机平滑回到参考中位 (B90 S90 E90 G60)
 *    V<ms>             设置缓动速度，单位 ms/度（默认 15，范围 0~60，越大越慢）
 *    P                 打印当前 4 轴角度快照（便于记录标定数据）
 *    ?                 打印状态表与命令帮助
 * ==========================================================================*/

#include <Servo.h>

/* ---- 4 路舵机引脚定义（ZYV6 扩展板 J1 / J2 / J3 / J9）---- */
const uint8_t PIN_BASE     = 2;   // J1 -> D2  底座
const uint8_t PIN_SHOULDER = 7;   // J2 -> D7  右侧舵机（大臂）
const uint8_t PIN_ELBOW    = 12;  // J3 -> D12 左侧舵机（前臂）
const uint8_t PIN_GRIPPER  = 3;   // J9 -> D3  前端夹爪

/* ---- 底盘 L298N 引脚（测试机械臂期间全部拉低锁死，防误转）---- */
const uint8_t MOTOR_PINS[] = { 5, 6, 8, 9, 10, 11 };

/* ---- 关节索引 ---- */
enum JointId : uint8_t {
  J_BASE = 0,
  J_SHOULDER = 1,
  J_ELBOW = 2,
  J_GRIPPER = 3,
  JOINT_COUNT = 4
};

struct Joint {
  char        key;        // 串口快捷字母
  const char *name;       // 名称说明
  const char *portLabel;  // ZYV6 丝印
  uint8_t     pin;        // Arduino 引脚
  uint8_t     safeMid;    // 参考中位角度
  uint8_t     curDeg;     // 当前输出角度
  uint8_t     targetDeg;  // 目标角度
  bool        attached;   // 是否处于上力状态
};

Joint joints[JOINT_COUNT] = {
  { 'B', "Base(底座)",     "J1/D2",  PIN_BASE,     90, 90, 90, false },
  { 'S', "Shoulder(右臂)", "J2/D7",  PIN_SHOULDER, 90, 90, 90, false },
  { 'E', "Elbow(左臂)",    "J3/D12", PIN_ELBOW,    90, 90, 90, false },
  { 'G', "Gripper(夹爪)",  "J9/D3",  PIN_GRIPPER,  60, 60, 60, false }
};

Servo servos[JOINT_COUNT];

uint8_t  activeJoint = J_BASE;
uint16_t stepMs      = 15;      // 缓动步进间隔（ms / 度）
uint32_t lastStepMs  = 0;

char    cmdBuf[24];
uint8_t cmdLen = 0;

/* ---------------------------------------------------------------------------
 *  工具函数
 * -------------------------------------------------------------------------*/
uint8_t clampDeg(int16_t deg)
{
  if (deg < 0)   { return 0; }
  if (deg > 180) { return 180; }
  return (uint8_t)deg;
}

int8_t findJointByKey(char c)
{
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    if (joints[i].key == c) { return (int8_t)i; }
  }
  return -1;
}

void printPoseLine()
{
  Serial.print(F("[POSE]"));
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    Serial.print(' ');
    Serial.print(joints[i].key);
    Serial.print('=');
    if (joints[i].attached) {
      Serial.print(joints[i].curDeg);
      if (joints[i].curDeg != joints[i].targetDeg) {
        Serial.print(F("->"));
        Serial.print(joints[i].targetDeg);
      }
    } else {
      Serial.print(F("OFF"));
    }
  }
  Serial.println();
}

void printStatus()
{
  Serial.println(F("--------------------------------------------------"));
  Serial.print(F("当前选中: ["));
  Serial.print(joints[activeJoint].key);
  Serial.print(F("] "));
  Serial.print(joints[activeJoint].name);
  Serial.print(F("  缓动="));
  Serial.print(stepMs);
  Serial.println(F("ms/度"));

  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    Serial.print(i == activeJoint ? F(" > ") : F("   "));
    Serial.print('[');
    Serial.print(joints[i].key);
    Serial.print(F("] "));
    Serial.print(joints[i].name);
    Serial.print(F("\t("));
    Serial.print(joints[i].portLabel);
    Serial.print(F(")\t状态="));
    if (joints[i].attached) {
      Serial.print(F("上力  当前="));
      Serial.print(joints[i].curDeg);
      Serial.print(F("°  目标="));
      Serial.print(joints[i].targetDeg);
      Serial.println(F("°"));
    } else {
      Serial.println(F("泄力(OFF)"));
    }
  }
  Serial.println(F("--------------------------------------------------"));
}

void printHelp()
{
  Serial.println(F("=================================================="));
  Serial.println(F(" HEU_car 机械臂安全测试程序 (ArmTest)"));
  Serial.println(F(" 命令(9600, 换行发送, 大小写均可):"));
  Serial.println(F("   B / S / E / G    切换当前关节(底座/右臂/左臂/夹爪)"));
  Serial.println(F("   B90 / S90 / ...  使能指定关节并平滑移到目标角度"));
  Serial.println(F("   <数字>           当前关节平滑移到该角度(0~180)"));
  Serial.println(F("   + / -            当前关节 +5° / -5°"));
  Serial.println(F("   ++ / --          当前关节 +15° / -15°"));
  Serial.println(F("   ] / [            当前关节 +1° / -1°"));
  Serial.println(F("   D                当前关节泄力(detach)"));
  Serial.println(F("   X                【急停】全部 4 轴立刻泄力"));
  Serial.println(F("   M                全轴回参考中位(B90 S90 E90 G60)"));
  Serial.println(F("   V<ms>            改缓动速度(0~60 ms/度, 默认15)"));
  Serial.println(F("   P / ?            打印一行角度快照 / 打印本帮助"));
  Serial.println(F("=================================================="));
  printStatus();
}

/* ---------------------------------------------------------------------------
 *  舵机控制（首次上力直接定初值，已上力则走非阻塞缓动）
 * -------------------------------------------------------------------------*/
void moveJointTo(uint8_t idx, int16_t rawDeg)
{
  Joint &j = joints[idx];
  const uint8_t deg = clampDeg(rawDeg);
  activeJoint = idx;

  if (!j.attached) {
    // 首次使能：先把目标角度写入再 attach，避免 attach 时默认跳到 90° 冲击连杆
    j.curDeg    = deg;
    j.targetDeg = deg;
    servos[idx].write(deg);
    servos[idx].attach(j.pin);
    j.attached  = true;
    Serial.print(F("[上力] "));
    Serial.print(j.name);
    Serial.print(F(" -> "));
    Serial.print(deg);
    Serial.println(F("°（如听到堵转异响，立刻发 X 泄力！）"));
  } else {
    j.targetDeg = deg;
    if (stepMs == 0) {
      j.curDeg = deg;
      servos[idx].write(deg);
    }
    Serial.print(F("[移动] "));
    Serial.print(j.name);
    Serial.print(F(": "));
    Serial.print(j.curDeg);
    Serial.print(F("° -> "));
    Serial.print(j.targetDeg);
    Serial.println(F("°"));
  }
}

void nudgeActiveJoint(int16_t delta)
{
  Joint &j = joints[activeJoint];
  if (!j.attached) {
    Serial.print(F("[提示] "));
    Serial.print(j.name);
    Serial.print(F(" 当前处于泄力状态，请先发如 "));
    Serial.print(j.key);
    Serial.print(j.safeMid);
    Serial.println(F(" 使其上力后再微调。"));
    return;
  }
  moveJointTo(activeJoint, (int16_t)j.targetDeg + delta);
}

void detachJoint(uint8_t idx)
{
  Joint &j = joints[idx];
  if (j.attached) {
    servos[idx].detach();
    j.attached = false;
  }
  Serial.print(F("[泄力] "));
  Serial.println(j.name);
}

void detachAll()
{
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    if (joints[i].attached) {
      servos[i].detach();
      joints[i].attached = false;
    }
  }
  Serial.println(F("[急停] 全部 4 颗舵机已泄力 (detach)！"));
}

/* 非阻塞平滑插补：每 stepMs 毫秒向目标推进 1° */
void serviceServos()
{
  if (stepMs == 0) { return; }
  const uint32_t now = millis();
  if ((uint32_t)(now - lastStepMs) < (uint32_t)stepMs) { return; }
  lastStepMs = now;

  bool anyMoved   = false;
  bool anyArrived = false;

  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    Joint &j = joints[i];
    if (!j.attached || j.curDeg == j.targetDeg) { continue; }

    if (j.curDeg < j.targetDeg) { j.curDeg++; }
    else                        { j.curDeg--; }

    servos[i].write(j.curDeg);
    anyMoved = true;
    if (j.curDeg == j.targetDeg) { anyArrived = true; }
  }

  if (anyMoved && anyArrived) {
    printPoseLine();
  }
}

/* ---------------------------------------------------------------------------
 *  串口命令解析
 * -------------------------------------------------------------------------*/
bool parseUint(const char *s, int16_t &outVal)
{
  if (*s == '\0') { return false; }
  int16_t val = 0;
  bool hasDigit = false;
  while (*s != '\0') {
    if (*s < '0' || *s > '9') { return false; }
    val = (int16_t)(val * 10 + (*s - '0'));
    hasDigit = true;
    s++;
  }
  outVal = val;
  return hasDigit;
}

void handleCmd()
{
  cmdBuf[cmdLen] = '\0';

  // 去掉首尾空白
  char *p = cmdBuf;
  while (*p == ' ' || *p == '\t') { p++; }
  int len = (int)strlen(p);
  while (len > 0 && (p[len - 1] == ' ' || p[len - 1] == '\t')) {
    p[--len] = '\0';
  }
  if (len == 0) { return; }

  // 快捷微调符号
  if (strcmp(p, "+") == 0)  { nudgeActiveJoint(+5);  return; }
  if (strcmp(p, "-") == 0)  { nudgeActiveJoint(-5);  return; }
  if (strcmp(p, "++") == 0) { nudgeActiveJoint(+15); return; }
  if (strcmp(p, "--") == 0) { nudgeActiveJoint(-15); return; }
  if (strcmp(p, "]") == 0)  { nudgeActiveJoint(+1);  return; }
  if (strcmp(p, "[") == 0)  { nudgeActiveJoint(-1);  return; }
  if (strcmp(p, "?") == 0)  { printHelp();           return; }

  // 纯数字：直接移动当前选中的关节
  int16_t num = 0;
  if (parseUint(p, num)) {
    moveJointTo(activeJoint, num);
    return;
  }

  // 首字母转大写
  char k = p[0];
  if (k >= 'a' && k <= 'z') { k = (char)(k - 32); }

  // 急停 / 泄力 / 状态 / 中位 / 速度
  if (k == 'X') { detachAll(); return; }
  if (k == 'D') { detachJoint(activeJoint); return; }
  if (k == 'P') { printPoseLine(); return; }
  if (k == 'M') {
    Serial.println(F("[中位] 全部 4 轴移至参考中位 (B90 S90 E90 G60)..."));
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
      moveJointTo(i, joints[i].safeMid);
    }
    return;
  }
  if (k == 'V') {
    if (parseUint(p + 1, num) && num >= 0 && num <= 60) {
      stepMs = (uint16_t)num;
      Serial.print(F("[速度] 缓动间隔设为 "));
      Serial.print(stepMs);
      Serial.println(F("ms/度"));
    } else {
      Serial.println(F("[错误] 速度范围 V0 ~ V60（例：V15）"));
    }
    return;
  }

  // 关节字母命令：单字母切换选中，字母+数字移动指定关节
  const int8_t jIdx = findJointByKey(k);
  if (jIdx >= 0) {
    if (p[1] == '\0') {
      activeJoint = (uint8_t)jIdx;
      Serial.print(F("[选中] "));
      Serial.print(joints[activeJoint].name);
      Serial.print(F(" ("));
      Serial.print(joints[activeJoint].portLabel);
      Serial.println(F(")"));
      printPoseLine();
    } else if (parseUint(p + 1, num)) {
      moveJointTo((uint8_t)jIdx, num);
    } else {
      Serial.print(F("[错误] 无效角度: "));
      Serial.println(p);
    }
    return;
  }

  Serial.print(F("[未知命令] "));
  Serial.print(p);
  Serial.println(F("（发 ? 查看帮助）"));
}

void serviceSerial()
{
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        handleCmd();
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

/* ---------------------------------------------------------------------------
 *  setup() / loop()
 * -------------------------------------------------------------------------*/
void setup()
{
  // 先把底盘 L298N 全部拉低，确保测试机械臂时小车绝不会误动
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS); i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }

  Serial.begin(9600);
  delay(200);
  printHelp();
  Serial.println(F("★ 提示：上电默认全部泄力，建议先逐颗发 B90 / S90 / E90 / G60 轻测。"));
}

void loop()
{
  serviceSerial();
  serviceServos();
}
