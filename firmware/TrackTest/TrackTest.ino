/* ============================================================================
 *  HEU_car —— 四路寻迹模块测试固件 (TrackTest v1.0)
 * ----------------------------------------------------------------------------
 *  当前接线（ZYV6 扩展板，与底盘 L298N 及 4 轴机械臂零冲突）：
 *    [X1] -> A4   (ZYV6 红外信号口)
 *    [X2] -> A1   (ZYV6 CSB1-EC)
 *    [X3] -> A0   (ZYV6 CSB1-TR)
 *    [X4] -> D4   (ZYV6 PJ1-D4；注意 PJ1 的 D3 已给机械臂夹爪，不可占用)
 *
 *  安全保障：
 *    - 上电立刻把底盘 L298N 六个引脚 (D5/D6/D8~D11) 全部拉低锁死，绝不跑车
 *    - 不 attach 任何舵机引脚 (D2/D3/D7/D12)，机械臂保持自然断力
 *    - 全程非阻塞 (millis/micros)，不用阻塞 delay()，也不用 tone()
 *
 *  使用方法：
 *    1. 拔掉 HC-05 蓝牙模块，用 Arduino IDE 烧录到 UNO
 *    2. 打开串口监视器（波特率 9600，换行符任意）
 *    3. 用黑胶带/手指依次遮挡 X1 ~ X4，观察电平翻转与触发计数
 *
 *  串口快捷命令（单字母，大小写均可）：
 *    I  切换黑线有效电平（默认 黑线=HIGH(1) / 白底=LOW(0)）
 *    P  切换输入模式（默认 INPUT，若模块为开漏输出可切 INPUT_PULLUP）
 *    A  读取 X1(A4)/X2(A1)/X3(A0) 的模拟电压（排查红外口冲突、断线或虚接）
 *    B  开关蜂鸣器提示音（默认关；打开后探头变化时 A3 滴一声，方便脱屏测）
 *    C  切换连续刷新模式（默认仅状态变化时立刻打印 + 每 1 秒打印一次心跳）
 *    S  查看各路翻转统计（快速核对 4 路是否全都工作且顺序对应）
 *    R  清零翻转统计
 *    ?  打印帮助与当前配置
 * ==========================================================================*/

#include <Arduino.h>

/* ---- 四路寻迹引脚定义（按 X1 -> X4 顺序）---- */
const uint8_t TRACK_PINS[4] = {
  A4,  // X1: 红外信号口
  A1,  // X2: CSB1-EC
  A0,  // X3: CSB1-TR
  4    // X4: PJ1-D4
};

const char *const TRACK_NAMES[4] = {
  "X1(A4/IR)",
  "X2(A1/EC)",
  "X3(A0/TR)",
  "X4(D4/PJ1)"
};

/* ---- 底盘 L298N 引脚（测试期间全部拉低锁死防误动）---- */
const uint8_t MOTOR_PINS[] = { 5, 6, 8, 9, 10, 11 };

/* ---- 辅助外设 ---- */
const uint8_t PIN_BUZZ = A3;
const uint8_t PIN_LED  = 13;

/* ---- 运行时可调选项 ---- */
bool blackIsHigh    = true;   // true: 踩黑线=1(HIGH)；false: 踩黑线=0(LOW)
bool usePullup      = false;  // false: INPUT；true: INPUT_PULLUP
bool beepOnChange   = false;  // true: 探头变化时蜂鸣器短响
bool continuousMode = false;  // true: 每 150ms 持续打印；false: 变化即打 + 1s 心跳

/* ---- 消抖与统计状态 ---- */
const uint16_t DEBOUNCE_MS   = 12;
const uint16_t HEARTBEAT_MS  = 1000;
const uint16_t CONTINUOUS_MS = 150;

uint8_t  rawReading[4] = { 0, 0, 0, 0 };
uint8_t  stableRaw[4]  = { 0, 0, 0, 0 };
uint32_t lastBounceMs[4] = { 0, 0, 0, 0 };
uint32_t toggleCount[4]  = { 0, 0, 0, 0 };

uint32_t lastPrintMs = 0;

/* ---- 非阻塞蜂鸣器短滴（软件方波，不碰 Timer）---- */
bool     buzzActive   = false;
bool     buzzHigh     = false;
uint32_t buzzEndUs    = 0;
uint32_t buzzToggleUs = 0;
const uint16_t BUZZ_HALF_US = 333; // ~1500Hz

void triggerBeep(uint16_t durMs)
{
  const uint32_t nowUs = micros();
  buzzActive   = true;
  buzzHigh     = false;
  buzzEndUs    = nowUs + (uint32_t)durMs * 1000UL;
  buzzToggleUs = nowUs;
  digitalWrite(PIN_BUZZ, LOW);
}

void serviceBuzzer()
{
  if (!buzzActive) { return; }
  const uint32_t nowUs = micros();
  if ((int32_t)(nowUs - buzzEndUs) >= 0) {
    buzzActive = false;
    buzzHigh   = false;
    digitalWrite(PIN_BUZZ, LOW);
    return;
  }
  if ((int32_t)(nowUs - buzzToggleUs) >= 0) {
    buzzHigh = !buzzHigh;
    digitalWrite(PIN_BUZZ, buzzHigh ? HIGH : LOW);
    buzzToggleUs = nowUs + BUZZ_HALF_US;
  }
}

/* ---- 引脚初始化与读取 ---- */
void applyInputMode()
{
  const uint8_t mode = usePullup ? INPUT_PULLUP : INPUT;
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(TRACK_PINS[i], mode);
  }
}

bool isBlack(uint8_t idx)
{
  return blackIsHigh ? (stableRaw[idx] != 0) : (stableRaw[idx] == 0);
}

uint8_t getLineMask()
{
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (isBlack(i)) {
      mask |= (uint8_t)(1u << (3 - i)); // bit3=X1, bit2=X2, bit1=X3, bit0=X4
    }
  }
  return mask;
}

/* ---- 根据 4 路黑线状态给出直观位置提示（按 X1..X4 排列）---- */
const __FlashStringHelper *describePattern(uint8_t mask)
{
  switch (mask) {
    case 0b0000: return F("全白(无线)");
    case 0b1111: return F("全黑(十字/终点)");
    case 0b0110: return F("居中(X2+X3)");
    case 0b0100: return F("略偏X1侧(仅X2)");
    case 0b0010: return F("略偏X4侧(仅X3)");
    case 0b1100: return F("偏X1侧(X1+X2)");
    case 0b0011: return F("偏X4侧(X3+X4)");
    case 0b1000: return F("最外X1侧(仅X1)");
    case 0b0001: return F("最外X4侧(仅X4)");
    case 0b1110: return F("X1侧宽线/路口(X1~X3)");
    case 0b0111: return F("X4侧宽线/路口(X2~X4)");
    default:     return F("多点/杂散");
  }
}

void printStateLine(bool isEvent)
{
  const uint8_t mask = getLineMask();

  Serial.print(isEvent ? F("[变化] ") : F("[状态] "));
  Serial.print(F("原始 X1..X4="));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(stableRaw[i]);
  }

  Serial.print(F("  黑线=[ "));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(isBlack(i) ? '#' : '.');
    Serial.print(' ');
  }
  Serial.print(F("]  "));
  Serial.println(describePattern(mask));

  lastPrintMs = millis();
}

void printAnalogDiag()
{
  Serial.println(F("---- 模拟电压诊断（用于排查 A4 红外口残留 / 虚接 / 供电）----"));
  for (uint8_t i = 0; i < 3; i++) {
    const int adc = analogRead(TRACK_PINS[i]);
    const uint16_t mv = (uint16_t)(((uint32_t)adc * 5000UL) / 1023UL);
    Serial.print(F("  "));
    Serial.print(TRACK_NAMES[i]);
    Serial.print(F(" : ADC="));
    Serial.print(adc);
    Serial.print(F(" (~"));
    Serial.print(mv / 1000);
    Serial.print('.');
    const uint16_t frac = (mv % 1000) / 10;
    if (frac < 10) { Serial.print('0'); }
    Serial.print(frac);
    Serial.print(F("V)  digital="));
    Serial.println(digitalRead(TRACK_PINS[i]));
  }
  Serial.print(F("  "));
  Serial.print(TRACK_NAMES[3]);
  Serial.print(F(" : 纯数字口  digital="));
  Serial.println(digitalRead(TRACK_PINS[3]));
  Serial.println(F("提示：正常数字寻迹模块亮/灭切换时电压应在 <0.5V 与 >4.0V 间明显跳变。"));
}

void printStats()
{
  Serial.println(F("---- 各路电平翻转统计（核对 4 路接线与编号顺序）----"));
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print(F("  "));
    Serial.print(TRACK_NAMES[i]);
    Serial.print(F("  当前="));
    Serial.print(stableRaw[i]);
    Serial.print(F("  翻转次数="));
    Serial.println(toggleCount[i]);
  }
}

void printHelp()
{
  Serial.println(F("=================================================="));
  Serial.println(F(" HEU_car 四路寻迹测试程序 (TrackTest v1.0)"));
  Serial.println(F(" 接线: X1=A4(红外口)  X2=A1(EC)  X3=A0(TR)  X4=D4"));
  Serial.print  (F(" 配置: 黑线="));
  Serial.print  (blackIsHigh ? F("HIGH(1)") : F("LOW(0)"));
  Serial.print  (F(" | 输入="));
  Serial.print  (usePullup ? F("INPUT_PULLUP") : F("INPUT"));
  Serial.print  (F(" | 蜂鸣="));
  Serial.print  (beepOnChange ? F("开") : F("关"));
  Serial.print  (F(" | 刷新="));
  Serial.println(continuousMode ? F("连续150ms") : F("变化即打+1s心跳"));
  Serial.println(F(" 命令: I切极性  P切上拉  A测电压  B蜂鸣  C连打  S统计  R清零  ?帮助"));
  Serial.println(F("=================================================="));
  printStateLine(false);
}

void handleSerial()
{
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ' || c == '\t') { continue; }
    if (c >= 'a' && c <= 'z') { c = (char)(c - 32); }

    switch (c) {
      case 'I':
        blackIsHigh = !blackIsHigh;
        Serial.print(F("[设置] 黑线有效电平改为: "));
        Serial.println(blackIsHigh ? F("HIGH(1)") : F("LOW(0)"));
        printStateLine(false);
        break;

      case 'P':
        usePullup = !usePullup;
        applyInputMode();
        Serial.print(F("[设置] 输入模式改为: "));
        Serial.println(usePullup ? F("INPUT_PULLUP") : F("INPUT"));
        printStateLine(false);
        break;

      case 'A':
        printAnalogDiag();
        break;

      case 'B':
        beepOnChange = !beepOnChange;
        Serial.print(F("[设置] 变化蜂鸣提示: "));
        Serial.println(beepOnChange ? F("开启") : F("关闭"));
        if (beepOnChange) { triggerBeep(40); }
        break;

      case 'C':
        continuousMode = !continuousMode;
        Serial.print(F("[设置] 连续刷新模式: "));
        Serial.println(continuousMode ? F("开启(150ms)") : F("关闭(变化即打+1s心跳)"));
        break;

      case 'S':
        printStats();
        break;

      case 'R':
        for (uint8_t i = 0; i < 4; i++) { toggleCount[i] = 0; }
        Serial.println(F("[统计] 翻转计数已清零"));
        break;

      case '?':
        printHelp();
        break;

      default:
        Serial.print(F("[忽略] 未知单键: "));
        Serial.println(c);
        break;
    }
  }
}

void setup()
{
  // 1. 锁死底盘电机引脚，确保测试寻迹期间车绝不动
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS); i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }

  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  // 2. 初始化四路寻迹引脚并读取初始态
  applyInputMode();
  const uint32_t now = millis();
  for (uint8_t i = 0; i < 4; i++) {
    const uint8_t v = (uint8_t)(digitalRead(TRACK_PINS[i]) == HIGH ? 1 : 0);
    rawReading[i]   = v;
    stableRaw[i]    = v;
    lastBounceMs[i] = now;
  }

  Serial.begin(9600);
  printHelp();
}

void loop()
{
  handleSerial();
  serviceBuzzer();

  const uint32_t now = millis();
  bool anyChanged = false;

  // 逐路采样 + 12ms 消抖
  for (uint8_t i = 0; i < 4; i++) {
    const uint8_t v = (uint8_t)(digitalRead(TRACK_PINS[i]) == HIGH ? 1 : 0);
    if (v != rawReading[i]) {
      rawReading[i]   = v;
      lastBounceMs[i] = now;
    }
    if ((uint32_t)(now - lastBounceMs[i]) >= DEBOUNCE_MS && v != stableRaw[i]) {
      stableRaw[i] = v;
      toggleCount[i]++;
      anyChanged = true;
    }
  }

  // 板载 D13 LED 实时指示：任意一路压到黑线即亮灯，脱屏也能看
  digitalWrite(PIN_LED, (getLineMask() != 0) ? HIGH : LOW);

  if (anyChanged) {
    printStateLine(true);
    if (beepOnChange) {
      triggerBeep(25);
    }
  } else {
    const uint16_t interval = continuousMode ? CONTINUOUS_MS : HEARTBEAT_MS;
    if ((uint32_t)(now - lastPrintMs) >= interval) {
      printStateLine(false);
    }
  }
}
