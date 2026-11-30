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
 *    · 已使能舵机全部采用【非阻塞平滑缓动】（默认 40ms/度，比旧版慢，
 *      给阻力大的关节更多追赶时间），可用 V 命令调到 0~200；
 *    · 泄力后再上力不再瞬移到目标：先在当前记忆角度上力，再缓动过去；
 *    · 随时发送 X 可【一键全轴急停泄力】，听到舵机滋滋堵转立刻敲 X！
 *
 *  ---- 关节类型（改舵机时只改文件头 GRIPPER_MODE）---------------------------
 *    · B 底座固定 360°；G 夹爪当前=360°（GRIPPER_MODE=1）。
 *    · 360° 轴：用 Y<速度> 调速，无角度定位；[POSE] 里输出带符号速度。
 *    · 180° 轴：用角度命令/J 逼近/C 标定，输出纯角度。
 *
 *  ---- 抓取精度（180° 轴有效：S/E，及 GRIPPER_MODE=0 时的 G）----------------
 *    · 输出统一走 writeMicroseconds()，标定时可修零点偏差；
 *    · J<角度>  单向逼近：最后一段固定从低角度侧升到目标，消除齿轮回差；
 *    · C<实测>  零点标定：发命令后量实际角度，告诉固件实测值，自动记偏移；
 *    · C         打印各轴当前零点偏移。
 *    · 标定值只存在于 RAM，掉电丢失；调好后把数值发给我写进 #define 固化。
 *
 *  ---- 串口监视器命令（9600 波特率，行结束符选 NL 或 CR+NL）-----------------
 *    B / S / E / G     选中当前调试关节（底座/右大臂/左前臂/夹爪）
 *    B90 / S90 / ...   使能指定关节并平滑移动到目标角度（例：B90、G60）
 *    <数字>            让当前选中关节平滑移动到该角度（例：105）
 *    +  /  -           当前关节 +5° / -5°
 *    ++ / --           当前关节 +15° / -15°
 *    ]  /  [           当前关节 +1° / -1°（精调限位/零点）
 *    J<角度>           当前 180° 关节单向逼近到该角度（抓取用，例：J90）
 *    Y<速度>           选中 360° 轴后调速（-100~100，0 停，±8 很慢，±100 全速）
 *                      当前 360° 轴：B 底座、G 夹爪（由 GRIPPER_MODE 决定）
 *    C<实测角度>       当前 180° 关节零点标定（例：发 S90 量到 87°，再发 C87）
 *    C                 打印各轴零点偏移
 *    D                 仅对当前选中关节泄力 (detach)
 *    X                 【急停】全部 4 颗舵机立刻泄力 (detach)
 *    M                 全部 4 颗舵机平滑回到参考中位 (B90 S90 E90 G60)
 *    V<ms>             设置缓动速度，ms/度（默认 40，范围 0~200，越大越慢）
 *    P                 打印当前 4 轴角度快照（便于记录标定数据）
 *    ?                 打印状态表与命令帮助
 * ==========================================================================*/

#include <Servo.h>

/* ============================================================================
 *  ★★★ 关节类型配置（唯一的开关，换舵机时只改这里）★★★
 *
 *  D2 底座 B：已换成 360° 连续舵机（固定，不随开关变）
 *  D3 夹爪 G：原为 180° 位置舵机，现因机械结构换成 360° 连续舵机
 *
 *  GRIPPER_MODE  1 = 夹爪是 360° 连续舵机（当前硬件，Y 调速）
 *                0 = 夹爪换回 180° 位置舵机（J 逼近 / C 标定 / 角度滑块）
 *
 *  换回 180° 时：把下面改成 0，重新编译烧录即可。
 *  注意 Web 界面 arm.html 顶部也有同样的 GRIPPER_MODE，两处要一致。
 * ==========================================================================*/
#define GRIPPER_MODE 1

/* ---- 抓取精度参数（180° 关节有效：S/E，以及 GRIPPER_MODE=0 时的 G）--------
 *  APPROACH_DEG：单向逼近时先越过目标这么多度，再从下方升回目标，
 *                让齿轮始终同侧啮合，消除回程间隙造成的落点漂移。
 */
const uint8_t APPROACH_DEG = 4;

/* ---- 360° 连续舵机：精细慢速控制（适用于所有 is180=false 的轴）-------------
 *  360° 舵机无角度概念，只有方向和转速：1500us=停，偏离越多转得越快。
 *  STOP_US 是停止脉宽；速度 speed(-100~100) → 1500 + speed*5 us。
 *  要极慢就给小 speed（如 Y8 → 1540us），要停发 Y0。
 *  换舵机后若 Y0 停不住（自己缓慢转），把 STOP_US 调成该舵机的实际停止脉宽。
 */
const uint16_t STOP_US = 1500;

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
  int8_t      zeroCal;    // 零点偏移（度）：实际角度 = 输出角度 + zeroCal
  bool        is180;      // true=180° 位置舵机（可精密定位）；false=360° 连续旋转
};

/*  zeroCal：C<实测> 标定后得到。输出脉宽 = degToUs(deg + zeroCal)
 *  is180 = false 的轴是 360° 连续舵机：不接受角度定位/标定/单向逼近，用 Y 调速。
 *  B 固定 360°；G 由 GRIPPER_MODE 决定（见文件头配置区）。
 */
Joint joints[JOINT_COUNT] = {
  { 'B', "Base(底座)",     "J1/D2",  PIN_BASE,     90, 90, 90, false,  0, false },
  { 'S', "Shoulder(右臂)", "J2/D7",  PIN_SHOULDER, 90, 90, 90, false,  0, true  },
  { 'E', "Elbow(左臂)",    "J3/D12", PIN_ELBOW,    90, 90, 90, false,  0, true  },
  { 'G', "Gripper(夹爪)",  "J9/D3",  PIN_GRIPPER,  60, 60, 60, false,  0, (GRIPPER_MODE == 0) }
};

Servo servos[JOINT_COUNT];

uint8_t  activeJoint = J_BASE;
uint16_t stepMs      = 40;      // 缓动步进间隔（ms / 度），越大越慢
uint32_t lastStepMs  = 0;

/* 单向逼近的两段状态：到位第一段后自动切到 finalDeg */
bool    approachActive[JOINT_COUNT] = { false, false, false, false };
uint8_t approachFinalDeg[JOINT_COUNT] = { 0, 0, 0, 0 };

/* 360° 各轴当前速度（供 [POSE] 输出）；180° 轴不用 */
int8_t  jointSpeeds[JOINT_COUNT] = { 0, 0, 0, 0 };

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

/* Servo 库默认角度到脉宽的映射（与 servo.write(deg) 完全一致）：
 *   0°  -> 544us
 *   180° -> 2400us
 *   us = 544 + deg * 1856 / 180
 * 改用 writeMicroseconds 是为了能在标定后叠加 zeroCal 偏移。
 */
uint16_t degToUs(int16_t deg)
{
  const int16_t d = clampDeg(deg);
  return (uint16_t)(544UL + (uint32_t)d * 1856UL / 180UL);
}

/* 360° 连续舵机精细调速：速度 -100~100 映射到停止点两侧。
 *   任意 is180=false 的轴都可用；Y0=停，Y8=慢正转，Y-8=慢反转。
 *   Web 界面按"选中哪个 360° 轴就调哪个"来用。
 */
void setJointSpeed(uint8_t idx, int16_t speed)
{
  if (joints[idx].is180) {
    Serial.println(F("[提示] 该轴是 180° 位置舵机，不能用 Y 调速。"));
    return;
  }
  speed = constrain(speed, -100, 100);
  jointSpeeds[idx] = (int8_t)speed;
  const uint16_t us = (uint16_t)(STOP_US + (int16_t)speed * 5UL);
  if (!joints[idx].attached) {
    servos[idx].attach(joints[idx].pin);
    joints[idx].attached = true;
  }
  servos[idx].writeMicroseconds(us);
  Serial.print(F("[调速] "));
  Serial.print(joints[idx].name);
  Serial.print(F(" 速度 "));
  Serial.print(speed);
  Serial.print(F(" ("));
  Serial.print(us);
  Serial.println(F("us)"));
}

/* 统一输出接口：180° 关节用微秒（支持零点标定），360° 关节走调速停止 */
void outputAngle(uint8_t idx, uint8_t deg)
{
  const Joint &j = joints[idx];
  if (j.is180) {
    servos[idx].writeMicroseconds(degToUs((int16_t)deg + j.zeroCal));
  } else {
    setJointSpeed(idx, 0);    // 360° 轴不应走角度输出，视为停止
  }
}

int8_t findJointByKey(char c)
{
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    if (joints[i].key == c) { return (int8_t)i; }
  }
  return -1;
}

/* 注意：360° 轴无角度，[POSE] 里输出速度（带符号），180° 轴输出角度。
 *   例：[POSE] B=+8 S=90 E=120->130 G=0
 *   Web 端据此区分：带 + / - 的是 360° 速度，纯数字/箭头的是 180° 角度。
 */
void printPoseLine()
{
  Serial.print(F("[POSE]"));
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    Serial.print(' ');
    Serial.print(joints[i].key);
    Serial.print('=');
    const Joint &j = joints[i];
    if (!j.attached) { Serial.print(F("OFF")); continue; }
    if (j.is180) {
      Serial.print(j.curDeg);
      if (j.curDeg != j.targetDeg) {
        Serial.print(F("->"));
        Serial.print(j.targetDeg);
      }
    } else {
      Serial.print(jointSpeeds[i] >= 0 ? F("+") : F(""));
      Serial.print(jointSpeeds[i]);   // 360° 轴：速度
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
      Serial.print(F("°  零点="));
      Serial.print(joints[i].zeroCal >= 0 ? F("+") : F(""));
      Serial.print(joints[i].zeroCal);
      Serial.println(F("°"));
    } else {
      Serial.print(F("泄力(OFF)"));
      if (joints[i].is180) {
        Serial.print(F("  零点="));
        Serial.print(joints[i].zeroCal >= 0 ? F("+") : F(""));
        Serial.print(joints[i].zeroCal);
        Serial.println(F("°"));
      } else {
        Serial.println(F(""));
      }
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
  Serial.println(F("   J<角度>           单向逼近到目标(消除回差,抓取用,仅S/E/G)"));
  Serial.println(F("   C<实测角度>       零点标定(发S90量到87°就发C87,仅S/E/G)"));
  Serial.println(F("   C                 打印各轴零点偏移"));
  Serial.println(F("   Y<速度>           选中360°轴后调速(-100~100): Y0停 Y8慢正 Y-8慢反"));
  Serial.println(F("   D                当前关节泄力(detach)"));
  Serial.println(F("   X                【急停】全部 4 轴立刻泄力"));
  Serial.println(F("   M                全轴回参考中位(B90 S90 E90 G60)"));
  Serial.println(F("   V<ms>            改缓动速度(0~200 ms/度, 默认40, 越大越慢)"));
  Serial.println(F("   P / ?            打印一行角度快照 / 打印本帮助"));
  Serial.println(F("=================================================="));
  printStatus();
}

/* ---------------------------------------------------------------------------
 *  舵机控制
 *  要点：泄力→上力不再瞬移到目标。先在当前记忆角度上力，再走缓动到目标。
 * -------------------------------------------------------------------------*/
void moveJointTo(uint8_t idx, int16_t rawDeg)
{
  Joint &j = joints[idx];
  const uint8_t deg = clampDeg(rawDeg);
  activeJoint = idx;

  if (!j.attached) {
    // 在【记忆角度】上力（不是目标角度），避免瞬间跳过去
    outputAngle(idx, j.curDeg);          // 先写当前角度，attach 时才不会冲到默认 90°
    servos[idx].attach(j.pin);
    j.attached  = true;
    j.targetDeg = deg;                   // 目标交给缓动推进
    if (stepMs == 0) {
      j.curDeg = deg;                    // V0 立即模式：直接到位
      outputAngle(idx, j.curDeg);
    }
    Serial.print(F("[上力] "));
    Serial.print(j.name);
    Serial.print(F(" @ "));
    Serial.print(j.curDeg);
    Serial.print(F("° -> 目标 "));
    Serial.print(deg);
    Serial.println(F("°（如听到堵转异响，立刻发 X 泄力！）"));
  } else {
    j.targetDeg = deg;
    if (stepMs == 0) {
      j.curDeg = deg;
      outputAngle(idx, j.curDeg);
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

/* 单向逼近：先走到目标下方 APPROACH_DEG 度，再从下方一路升到目标。
 * 这样最后一段永远是同一方向（增大角度），齿轮始终同侧啮合，消除回差。
 * 只在 180° 关节上生效；360° 的 B 轴没有角度概念，直接拒绝。
 */
void precisionApproach(uint8_t idx, int16_t rawDeg)
{
  if (!joints[idx].is180) {
    Serial.println(F("[提示] 该轴是 360° 连续舵机，无角度定位，不能用 J 命令。"));
    return;
  }
  const uint8_t deg = clampDeg(rawDeg);
  const uint8_t under = (deg > APPROACH_DEG) ? (deg - APPROACH_DEG) : 0;

  if (!joints[idx].attached) {
    // 先让关节在记忆角度上力
    moveJointTo(idx, joints[idx].curDeg);
  }

  Serial.print(F("[逼近] "));
  Serial.print(joints[idx].name);
  Serial.print(F(": 先降到 "));
  Serial.print(under);
  Serial.print(F("° 再从下方升到 "));
  Serial.print(deg);
  Serial.println(F("°"));

  // 两段走法用 targetDeg 串联：先设第一段目标，到位后再由回调切到最终目标
  approachFinalDeg[idx] = deg;
  approachActive[idx]   = true;
  moveJointTo(idx, under);
}

/* 零点标定：把当前"以为的角度"和实测角度的差，累加进 zeroCal。
 * 例：发 S90，量到实际 87°，再发 C87 → zeroCal += 90-87 = +3
 * 之后输出 S90 时会发 93° 对应的脉宽，实际就到 90°。
 */
void calibrateZero(int16_t measuredDeg)
{
  const uint8_t idx = activeJoint;
  if (!joints[idx].is180) {
    Serial.println(F("[提示] 360° 轴无角度标定，C 命令只对 S/E/G 有效。"));
    return;
  }
  const uint8_t meas = clampDeg(measuredDeg);
  int16_t delta = (int16_t)joints[idx].targetDeg - (int16_t)meas;
  joints[idx].zeroCal = (int8_t)constrain((int16_t)joints[idx].zeroCal + delta, -45, 45);

  Serial.print(F("[标定] "));
  Serial.print(joints[idx].name);
  Serial.print(F(" 命令="));
  Serial.print(joints[idx].targetDeg);
  Serial.print(F("° 实测="));
  Serial.print(meas);
  Serial.print(F("° 零点偏移="));
  Serial.print(joints[idx].zeroCal);
  Serial.println(F("°（掉电丢失，记下来发我固化）"));
}

void printCalibration()
{
  Serial.println(F("---- 零点偏移（实际角度 = 命令角度 + 偏移）----"));
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    Serial.print(F("  ["));
    Serial.print(joints[i].key);
    Serial.print(F("] "));
    if (joints[i].is180) {
      Serial.print(joints[i].zeroCal >= 0 ? F("+") : F(""));
      Serial.print(joints[i].zeroCal);
      Serial.println(F("°"));
    } else {
      Serial.println(F("360°轴，不适用"));
    }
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
    if (!j.is180) { continue; }   // 360° 底座走 Y 调速，不参与角度缓动
    if (!j.attached || j.curDeg == j.targetDeg) { continue; }

    if (j.curDeg < j.targetDeg) { j.curDeg++; }
    else                        { j.curDeg--; }

    outputAngle(i, j.curDeg);
    anyMoved = true;
    if (j.curDeg == j.targetDeg) {
      anyArrived = true;
      // 单向逼近第一段到位：切到最终目标（从下方往上走）
      if (approachActive[i]) {
        approachActive[i] = false;
        moveJointTo(i, approachFinalDeg[i]);
      }
    }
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

/* 带符号整数解析（供 Y 调速用，支持 -8 / +20 / 8） */
bool parseInt(const char *s, int16_t &outVal)
{
  if (*s == '\0') { return false; }
  int16_t sign = 1;
  if (*s == '-') { sign = -1; s++; }
  else if (*s == '+') { s++; }
  if (!parseUint(s, outVal)) { return false; }
  outVal = (int16_t)(outVal * sign);
  return true;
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

  // 急停 / 泄力 / 状态 / 中位 / 速度 / 标定
  if (k == 'X') { detachAll(); return; }
  if (k == 'D') { detachJoint(activeJoint); return; }
  if (k == 'P') { printPoseLine(); return; }
  if (k == 'C') {
    if (p[1] == '\0') { printCalibration(); return; }
    if (parseUint(p + 1, num)) { calibrateZero(num); return; }
    Serial.println(F("[错误] 用法：C  或  C<实测角度>"));
    return;
  }
  if (k == 'J') {
    if (parseUint(p + 1, num)) { precisionApproach(activeJoint, num); return; }
    Serial.println(F("[错误] 用法：J<目标角度>（先选中 S/E/G）"));
    return;
  }
  if (k == 'Y') {
    if (parseInt(p + 1, num)) { setJointSpeed(activeJoint, num); return; }
    Serial.println(F("[错误] 用法：先选中360°轴(B/G)再发 Y<速度>，-100~100，Y0停"));
    return;
  }
  if (k == 'M') {
    Serial.println(F("[中位] 180°轴回参考中位，360°轴停止..."));
    for (uint8_t i = 0; i < JOINT_COUNT; i++) {
      if (joints[i].is180) { moveJointTo(i, joints[i].safeMid); }
      else                 { setJointSpeed(i, 0); }
    }
    return;
  }
  if (k == 'V') {
    if (parseUint(p + 1, num) && num >= 0 && num <= 200) {
      stepMs = (uint16_t)num;
      Serial.print(F("[速度] 缓动间隔设为 "));
      Serial.print(stepMs);
      Serial.println(F("ms/度"));
    } else {
      Serial.println(F("[错误] 速度范围 V0 ~ V200（例：V40）"));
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
