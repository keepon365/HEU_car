/* ============================================================================
 *  HEU_car —— 蓝牙遥控小车固件（基础控制版）
 * ----------------------------------------------------------------------------
 *  职责只有三件事：
 *      ① 收蓝牙串口命令（HC-05 接 D0/D1，9600 8N1）
 *      ② 把命令翻译成左右轮的方向 + 占空比
 *      ③ 用加速曲线和左右补偿，让车起步不打滑、直行不跑偏
 *
 *  ---- 动作 ----------------------------------------------------------------
 *      F 前进    B 后退    L 左旋    R 右旋    S 停止
 *      ! 心跳，立刻回 #OK（App 靠它判断链路是否真的活着）
 *
 *      多字符 = 调试参数：L250 设左增益、S1100 设速度、T85 转弯占空比、
 *      W 存盘、D 恢复默认、? 打印当前值。
 *
 *  ---- 三条曲线（改参数前先看懂） ------------------------------------------
 *      ① 起步曲线  DUTY_KICK → KICK_HOLD_MS → ACCEL_PER_SEC
 *         解决"一上来就打滑"：0 → 目标的头 0.2 秒分三段走，扭矩缓慢上升。
 *      ② 按住加速  RAMP_START_PCT → RAMP_FULL_MS
 *         像手柄扳机：按下先给 60%，按住 2 秒爬到 DUTY_BASE 封顶。
 *         上限就是 DUTY_BASE × SPEED_PERMILLE，不另设参数。
 *      ③ 左右补偿  TRIM（加法，管起步）+ GAIN（乘法，管巡航）
 *         两种补偿管的不是一回事：
 *           起步歪 / 一侧先动 → TRIM
 *           越跑越偏       → GAIN
 *         口诀：车永远朝"慢"的那侧拐，要调的是"快"的那侧。
 *
 *  ---- 抬手即停 ------------------------------------------------------------
 *      App 按住时每 80ms 补一次同一条命令，松手就断。
 *      车端超过 deadmanMs（自适应，450~800ms）没收到命令就刹车。
 *      想手动跑一段：持续补帧（调参台的 run/按住按钮就是这么做的）。
 *
 *  ---- 接线 ----------------------------------------------------------------
 *      L298N:  ENA→D6  ENB→D5  IN1..IN4→D8..D11   （EN 两根是交叉的，见 SWAP_EN）
 *      蜂鸣器 A3   板载 LED D13   HC-05 D0/D1
 *
 *  ---- 编译 ----------------------------------------------------------------
 *      arduino-cli compile --fqbn arduino:avr:uno firmware/CarControl/
 *
 *  ★ 本文件已移除（2026-11-29 按需求）：超声波、云台舵机、两颗 360° 舵机、
 *    遛狗模式、比赛模式、音乐播放。只保留基础运动控制。
 * ==========================================================================*/

#include <EEPROM.h>       // 存左右增益，改完不用重烧

/* ---------------------------------------------------------------------------
 *  【可调参数】
 * -------------------------------------------------------------------------*/
#define DEBUG_SERIAL      1     // 测试程序默认开着：串口 9600 能看到每个动作的 duty
                                // 正式跑车（不需要看串口）时改回 0，响应会更快
#define STOP_ON_UNKNOWN   1     // 解不出协议的信号 → 停车
#define DEADMAN_ADAPT     1     // 抬手即停：1 = 阈值按**实测帧间隔**自动算（推荐）
#define DEADMAN_FIXED_MS  300   // DEADMAN_ADAPT=0 时用的固定阈值；0 = 关掉抬手即停
#define DEADMAN_PCT       135   // 自适应阈值 = 帧间隔 × 1.35（越小越跟手，越容易被丢帧误停）
#define DEADMAN_MIN_MS    450   // 自适应下限：低于它就会和帧周期本身打架
                                //   ★ 从 240 提到 450 的原因：App 每 200ms 一帧，
                                //     丢一帧就是 400ms 的空档。以前丢了无所谓（速度是
                                //     恒定的），现在一旦被看门狗停掉，再起步要重新爬
                                //     1.6 秒才回到全速 —— 表现成"跑着跑着突然慢下来"。
                                //     450 正好能吃住一次丢帧。
                                //     放心：新版 App 松手会**主动发停车帧**，所以这个
                                //     阈值只是"App 挂了/滑到后台"的兜底，不决定手感。
#define DEADMAN_MAX_MS    800   // 自适应上限：App 发得慢时也不至于永远不停
#define LED_PULSE_MS      30    // 收到有效信号后板载 LED 亮多久
#define DEBOUNCE_MS       120   // 同一键码在此时间内重复出现视为重发帧

// ---- ★ 三个"动作 → 占空比"的数，改这三个就够了 ----
#define DUTY_BASE         120   // 基准巡航速度（= 原来倒车的速度，255 的 47%）
                                //   前进 / 单边左转 / 单边右转 都用它
#define DUTY_BACK          96   // 后退：比基准再慢 20%
                                //   如果倒车"哼哼不转"，把它提到和 DUTY_BASE 一样
#define DUTY_SPIN         108   // 原地旋转：基准的 90%（左右同值，转得圆）
#define DUTY_TURN          85   // 左转 / 右转：只驱动外侧轮时的占空比
                                //   ⚠️ 原值 65 是个 bug：乘全局速度后只有 72，
                                //   低于左轮起转门槛 73，所以「按了完全没反应」。
                                //   现在 App 已把所有转向交给原地旋转，这个键只剩
                                //   旧版 App（v2.2 及以前）还在发，提到 85 让它至少能动。
                                //   85×1.1 = 94，够克服内侧轮拖滑，又不会太冲。
                                //   ⚠️ 左转靠右轮（门槛 60）、右转靠左轮（门槛 73），
                                //   同一个值下右转会略慢于左转，这是正常的。

// ---- ★ 全局速度（千分比，带一位以上小数精度）------------------------------
//   1000 = 1.000 倍（原始速度）   975 = 97.5%（慢 2.5%）   1050 = 105%
//   作用在"目标巡航占空比"上：前进 / 后退 / 转弯 / 旋转全都跟着缩放，
//   但起步 KICK（DUTY_KICK）不缩放 —— 那是"刚好能转起来"的门槛，不该跟着变。
//   范围 600 ~ 1400。
//   ⚠️ PWM 只有 8 位，duty=120 时 1 个 duty ≈ 0.83%。所以相邻 1~2 个千分点
//   在低速动作上可能算出同一个整数、看不出差别。这是硬件分辨率下限，
//   不是参数没生效 —— 要明显的变化，一次动 10~20（1~2%）。
#define SPEED_PERMILLE   1100

// ---- ★ 起步加速曲线（防打滑），三个参数见文件开头说明 ----
#define DUTY_KICK          40   // 起步占空比：刚好能让轮子从静止转起来
                                //   车架空从 40 往上试，直到"能稳定转、手一碰就停"
#define KICK_HOLD_MS       80   // 起步占空比保持多久（让两个轮子先同步咬合）
#define ACCEL_PER_SEC     300   // 爬升斜率：每秒增加多少占空比（越小越温柔）
#define DECEL_PER_SEC     900   // 下降斜率：每秒减少多少占空比（比加速快，收油更跟手）
#define RAMP_TICK_MS       10   // 曲线刷新周期（毫秒）

// ---- ★ 按住加速（像手柄扳机：按得越久越快，到顶封住）----------------------
//   前面的 DUTY_KICK/KICK_HOLD/ACCEL 解决的是"从静止到能转"这 0.2 秒的防打滑；
//   这三个参数解决的是"按住之后速度还往上走"——两者是串联的：
//
//      占空比
//        │                    ┌────── DUTY_BASE（上限，封顶不再涨）
//        │                 ╱
//        │              ╱       ← 目标值随时长线性上爬（这一段是新加的）
//        │           ╱
//        │  kick ──╱           ← 起步 0.2s：kick 40 → 目标起点
//        └───────────────────────────────► 按住时长
//        0        RAMP_FULL_MS
//
//   ⚠️ 上限就是 DUTY_BASE（再乘全局速度 SPEED_PERMILLE）：
//     "不快过某个速度"这件事由 DUTY_BASE 管，不用再另设一个数。
#define RAMP_ON            1    // 0 = 关掉，退回"按下即巡航速度"的老行为
#define RAMP_START_PCT     60   // 刚按下时的目标 = 上限的 60%（132 → 79）
                                // ★ 别低于 55：cmd=72 时左 85 / 右 63，两轮都已过门槛
                                //   （73 / 60），才是同时起步。压到 40 会让起始
                                //   cmd=57 掉到门槛之下，左轮先越线 → 车往右斜，
                                //   这就是 2026-11-16 那次"左轮先动"的直接原因。
#define RAMP_FULL_MS     2000   // 按住多久爬到上限（越大越线性，越小越蹿）
                                //   1200 = 急性子  1600 = 适中  2500 = 很线性

//
// 补偿的形状（三段）：
//      指令 ≤ FADE_START(95)  ：全额补 TRIM   ← 关键：让两侧在同一拍过阈值
//      FADE_START ~ 目标占空比 ：线性淡出到 0
//      指令 = 目标占空比       ：不补，两侧等占空比
//
// ★ 淡出的终点是**当前动作的目标占空比**，不是写死的 120。
//   因为倒车目标是 96、旋转是 108，都低于 120；如果淡出终点固定 120，
//   这两个动作永远淡不完 —— 补偿会一直加在左轮上，车就会持续往一边偏。
//
// 为什么不能从 kick 就开始淡出？看指令 60 那一拍：
//   右侧拿 60（= 它的阈值，刚好转）；
//   若补偿从 kick 就开始淡出，左侧只能拿到 60+13×(120-60)/60 = 73，
//   这次碰巧够（因为阈值差正好 13），但阈值差再大一点就会差若干格，
//   表现成"补偿了但还是晚一步"。所以一律按"先给满，过了阈值再淡出"写。
#define TRIM_LEFT        25    // 左轮"起步"补偿（谁先动的问题）
#define TRIM_RIGHT         0
#define COMP_FADE_START   95    // 低于这个指令值：给满 TRIM（比两个阈值高 20+ 余量）

// ---- ★ 增益补偿（巡航跑直线），256 = 1.0 倍 ----
// TRIM 解决"谁先动"，GAIN 解决"谁转得快"，两者别混用。
//
//   ★ 方向别搞反（本机就在这里错过一次，白调了很久）：
//       车往**左**偏 = 右轮单位时间跑得更远（左轮慢 / 右轮空转打滑）→ 压 **右**轮
//       车往**右**偏 = 左轮单位时间跑得更远                        → 压 **左**轮
//     口诀：车永远朝"慢"的那一侧拐，所以要调的是**快**的那一侧。
//     之前填的 GAIN_LEFT=236 是把左轮压到 92%，而左轮本来就是慢的一侧 —— 
//     等于在制造左偏，越调越歪。
//
//   256 = 不打折；250 ≈ 97.7%（每 2 米少走约 4.6cm）；240 ≈ 93.8%。
//   千分之几的差，跑 2 米就能看出十几厘米，所以每次动 ±2~4 就够，别一次跳 10。
#define GAIN_LEFT        256    // 左轮：不打折（左轮摩擦大，是"慢"的一侧）
#define GAIN_RIGHT       222    // 右轮摩擦小、更容易转 → 压低它等于把车头往右掰

// ---- ★ 增益只对"直行"生效 ----
// 单边转弯和原地旋转也压一轮，会把动作本身带歪，而且这种歪是白歪的：
//   · 原地旋转：两边给同一个 duty，压右轮 → 转出来是弧线，不是原地圆转
//   · 单边转弯：只驱动一只轮子，补偿在这里没有任何"纠偏"意义
// 立起车（轮子悬空）压 GAIN 时最明显：直行看着没问题，一按旋转就往右画圈。
// 改成 1 之后，转弯和旋转恢复左右对称，直行照样补偿。
#define GAIN_STRAIGHT_ONLY 1    // 1 = 仅直行/后退补偿（推荐）；0 = 所有动作都补偿（旧行为）

#if (COMP_FADE_START < DUTY_KICK)
#error "COMP_FADE_START 不能小于 DUTY_KICK，否则起步阶段补偿不完整"
#endif


/* ===========================================================================
 *  蜂鸣器（A3）—— 软件方波，**绝对不能用 tone()**
 * ---------------------------------------------------------------------------
 *  ★ 为什么不能用 tone()：
 *      原本：AVR 上 IRremote 占 Timer2，而 tone() 也用 Timer2，一响红外就废。
 *      现在红外已拆、Timer2 空出来了，理论上可以改用 tone()；但软件方波已经
 *      跑通且不受库影响，没必要为了省几行去重测音质。
 *      车就不再听遥控了。所以这里用 micros() 自己翻转引脚，不碰任何定时器。
 *      Servo 库占 Timer1，电机 PWM 占 Timer0，互不影响。
 *
 *  音序非阻塞：按下标推进，主循环每拍调 serviceBuzzer() 翻电平 / 换音。
 *  代价是别处阻塞时音会抖（pulseIn 最长 25ms），提示音都很短，听感可接受。
 * =========================================================================*/
uint32_t nowMs();          // 定义在文件后半部分，先声明
const uint8_t PIN_BUZZ = A3;

struct BuzzStep { uint16_t freq; uint16_t ms; };   // freq = 0 表示静音段

/* 启动：两声上行    结束：一声低    收集完成：三声急促 */
const BuzzStep SEQ_START[] PROGMEM = { { 1000, 90 }, { 1500, 130 } };
const BuzzStep SEQ_STOP[]  PROGMEM = { { 520, 240 } };
const BuzzStep SEQ_PICK[]  PROGMEM = { { 1600, 60 }, { 0, 35 }, { 1600, 60 }, { 0, 35 }, { 2000, 100 } };
/* 找不到目标时的报警：响 0.5s、停 0.3s，共三次 */
const BuzzStep SEQ_ALARM[] PROGMEM = { { 1800, 500 }, { 0, 300 }, { 1800, 500 }, { 0, 300 }, { 1800, 500 } };

#define SEQ_START_N  (uint8_t)(sizeof(SEQ_START) / sizeof(SEQ_START[0]))
#define SEQ_STOP_N   (uint8_t)(sizeof(SEQ_STOP)  / sizeof(SEQ_STOP[0]))
#define SEQ_PICK_N   (uint8_t)(sizeof(SEQ_PICK)  / sizeof(SEQ_PICK[0]))
#define SEQ_ALARM_N  (uint8_t)(sizeof(SEQ_ALARM) / sizeof(SEQ_ALARM[0]))

/* ★ 音序表全部放在 Flash（PROGMEM）：曲谱 154 项 × 4 字节 = 616 字节，
 *   放 RAM 会把占用顶到 75%，Serial 缓冲和函数栈就没地方了。
 *   读 PROGMEM 必须用 pgm_read_word，直接下标访问只会读到垃圾。 */
static inline uint16_t bsFreq(const BuzzStep *p, uint8_t i)
{
  return pgm_read_word((const uint16_t *)p + (uint16_t)i * 2u);
}
static inline uint16_t bsMs(const BuzzStep *p, uint8_t i)
{
  return pgm_read_word((const uint16_t *)p + (uint16_t)i * 2u + 1u);
}

const BuzzStep *buzzSeq     = 0;
uint8_t  buzzLen     = 0;
uint8_t  buzzPos     = 0;
uint16_t buzzHalfUs  = 0;          // 0 = 当前是静音段
uint32_t buzzStepEnd = 0;
uint32_t buzzToggle  = 0;
bool     buzzHigh    = false;

/* 播一段音序，返回总时长（ms），方便调用方决定要不要等它播完 */
uint32_t buzzPlay(const BuzzStep *seq, uint8_t n)
{
  if (n == 0) { return 0; }

  buzzSeq = seq;
  buzzLen = n;
  buzzPos = 0;

  const uint32_t now = micros();
  const uint16_t f0 = bsFreq(seq, 0);
  buzzStepEnd = now + (uint32_t)bsMs(seq, 0) * 1000UL;
  buzzHalfUs  = (f0 == 0) ? 0 : (uint16_t)(500000UL / f0);
  buzzToggle  = now;
  buzzHigh    = false;
  digitalWrite(PIN_BUZZ, LOW);

  uint32_t total = 0;
  for (uint8_t i = 0; i < n; i++) { total += bsMs(seq, i); }
  return total;
}

void buzzStop()
{
  buzzSeq    = 0;
  buzzHigh   = false;
  buzzHalfUs = 0;
  digitalWrite(PIN_BUZZ, LOW);
}
void serviceBuzzer()
{
  if (buzzSeq == 0) { return; }

  const uint32_t now = micros();

  // ---- 当前段到期：停电平，进下一段 ----
  if ((int32_t)(now - buzzStepEnd) >= 0)
  {
    digitalWrite(PIN_BUZZ, LOW);
    buzzHigh = false;

    buzzPos++;
    if (buzzPos >= buzzLen) { buzzSeq = 0; buzzHalfUs = 0; return; }

    const uint16_t f = bsFreq(buzzSeq, buzzPos);
    buzzStepEnd = now + (uint32_t)bsMs(buzzSeq, buzzPos) * 1000UL;
    buzzHalfUs  = (f == 0) ? 0 : (uint16_t)(500000UL / f);
    buzzToggle  = now;
    return;
  }

  if (buzzHalfUs == 0) { return; }          // 静音段

  // ---- 到点翻转 ----
  if ((int32_t)(now - buzzToggle) >= 0)
  {
    buzzHigh = !buzzHigh;
    digitalWrite(PIN_BUZZ, buzzHigh ? HIGH : LOW);
    buzzToggle = now + buzzHalfUs;
  }
}

/* ---------------------------------------------------------------------------
 *  ★ EN 交叉开关（实测发现的问题，务必看清）
 * ---------------------------------------------------------------------------
 *  物理接线（已确认）：
 *      OUT1/OUT2 = 左轮，OUT3/OUT4 = 右轮
 *      D8→IN1, D9→IN2（通道 A，驱动 OUT1/OUT2 = 左轮）
 *      D10→IN3, D11→IN4（通道 B，驱动 OUT3/OUT4 = 右轮）
 *  但 EN 这两根：**D5 实际接在 ENB 上、D6 实际接在 ENA 上**（接反了）。
 *
 *  证据（自洽地解释了之前所有怪现象）：
 *    · 车能正常往前开 —— 因为方向脚 IN1~IN4 没接反，两边通道都有正确方向；
 *    · 可 TRIM_LEFT 加到 40 也没用、甚至"补偿是反的" ——
 *      因为命令里的"左轮占空比"被 D5 送到了**通道 B（右轮）**；
 *    · SideDiag 第①段（只给代码左轮 = D8/D9 方向 + D5 使能）两个轮子都不转：
 *      通道 A 有方向没使能，通道 B 有使能但 IN3/IN4 都是低 = 制动。
 *
 *  两种修法，选一个：
 *    ① 硬件：把 D5、D6 两根杜邦线对调（最干净，代码不用动，SWAP_EN 置 0）
 *    ② 软件：保持接线，把 SWAP_EN 置 1（默认）—— 代码会主动把左轮的 PWM 发到 D6、
 *       右轮的 PWM 发到 D5，等效于替你换回来。
 *
 *  ⚠️ 注意这和"补偿方向反了就把 TRIM 填到另一边"不是一回事：
 *     那种做法只是把症状挪走，EN/IN 的配对仍然是错的，刹车/换向会出现半拍异常。
 * -------------------------------------------------------------------------*/
#define SWAP_EN   1     // 1 = D5 接的是 ENB、D6 接的是 ENA（本机现状）；0 = 接线正常

#if SWAP_EN
  const uint8_t LEFT_MOTOR_EN  = 6;   // 左轮的使能实际在 D6（= 模块上的 ENA 通过 D6 到）
  const uint8_t RIGHT_MOTOR_EN = 5;   // 右轮的使能实际在 D5
#else
  const uint8_t LEFT_MOTOR_EN  = 5;   // ENA → D5  (OC0B, Timer0)
  const uint8_t RIGHT_MOTOR_EN = 6;   // ENB → D6  (OC0A, Timer0)
#endif

const uint8_t LEFT_MOTOR_GO    = 8;   // IN1
const uint8_t LEFT_MOTOR_BACK  = 9;   // IN2
const uint8_t RIGHT_MOTOR_GO   = 10;  // IN3
const uint8_t RIGHT_MOTOR_BACK = 11;  // IN4

const uint8_t LED_PIN = 13;

/* ---------------------------------------------------------------------------
 *  【方向约定】
 * -------------------------------------------------------------------------*/
const int8_t DIR_STOP     =  0;
const int8_t DIR_FORWARD  = +1;
const int8_t DIR_BACKWARD = -1;

/* ---------------------------------------------------------------------------
 *  【按键表】每个动作自带占空比
 * ---------------------------------------------------------------------------
 *  duty = 0 表示"停车"，走刹车流程（四个 IN 全低 + 使能给满）。
 * -------------------------------------------------------------------------*/


/* ---------------------------------------------------------------------------
 *  【全局状态】
 * -------------------------------------------------------------------------*/

int8_t   wheelLeft   = DIR_STOP;
int8_t   wheelRight  = DIR_STOP;
uint8_t  targetDuty  = 0;        // 最终要到达的占空比（由按键表给）
uint8_t  currentDuty = 0;        // 现在实际输出的占空比（正在爬）
uint32_t rampMs      = 0;        // 上次斜率更新的时刻
uint32_t holdUntilMs = 0;        // 起步保持期结束的时刻（0 = 不在保持期）
uint32_t holdStartMs = 0;        // 这一次"按住"从什么时候开始
bool     holding     = false;    // 是否正按着（单独用标志，别拿 holdStartMs==0 判断，
                                 //   上电后第 1 毫秒 millis() 就是 0，会误判成"没在按"）

uint32_t lastCommandMs = 0;
uint32_t lastCodeMs    = 0;
uint32_t lastCode      = 0;
bool     lastCodeMapped = false;   // 上一帧是否是本程序认得的动作键（防抖分支用它续命）
uint16_t frameGapAvg = 80;         // 平滑后的命令到达间隔；蓝牙 App 每 80ms 发一次，
                                   // 红外时代是 200ms。自适应阈值基于它，下限 450ms 兜底
uint16_t deadmanMs   = DEADMAN_MIN_MS;   // 当前生效的抬手即停阈值（随实测帧间隔自动更新）


/* ---------------------------------------------------------------------------
 *  左右增益：运行时可调 + 存 EEPROM
 * ---------------------------------------------------------------------------
 *  为什么不在代码里改：每试一次都要重烧（十几秒）+ 拔线，跑完 2 米再回来看结果，
 *  一轮两分钟起步。改成串口发指令，改完立刻生效，按 W 存盘，下次上电还在。
 *
 *  串口监视器（9600）发送，带不带换行都行：
 *      L250   左轮增益改成 250        R248   右轮增益改成 248
 *      S975   全局速度 97.5%          T95    转弯外侧轮 duty=95
 *      ?      显示当前值              W      写入 EEPROM
 *      D      恢复代码里的默认值（并擦掉存档）
 * -------------------------------------------------------------------------*/
uint16_t gainLeft  = GAIN_LEFT;
uint16_t gainRight = GAIN_RIGHT;
uint16_t speedPermille = SPEED_PERMILLE;   // 全局速度，1000 = 原始速度
uint8_t  turnDuty      = DUTY_TURN;        // 单边转弯的占空比（运行时可变）
uint8_t  wheelCmdDuty  = 0;                // 当前动作的"标称"占空比（还没乘全局速度）
bool     moving        = false;            // 是否在运动（定义前移，串口改速度时要用）

#define EE_MAGIC_ADDR  0
#define EE_DATA_ADDR   2
#define EE_SPEED_ADDR  6
#define EE_TURN_ADDR   8
#define EE_MAGIC       0xA5

/* 把一个"标称占空比"按全局速度缩放：120 × 975/1000 = 117
 *
 * ★★ 必须用 uint32_t，不能用 uint16_t ★★
 *   AVR 的 int 只有 16 位，120 × 1100 = 132000 会回绕成 928，
 *   再 /1000 就变成 1 —— 车直接不动。而且只有 SPEED=1000 走上面
 *   的短路分支才幸免，所以 bug 只在改过速度后才暴露。
 *   教训：AVR 上任何 duty(≤255) × 三位数 都要显式提升到 uint32_t。 */
uint8_t scaleSpeed(uint8_t duty)
{
  if (speedPermille == 1000 || duty == 0) { return duty; }
  const uint32_t d = ((uint32_t)duty * speedPermille + 500) / 1000;   // 四舍五入
  return (d > 255) ? 255 : (uint8_t)d;
}

/* 前置声明：这些定义在文件后半段，而串口命令先用到。
 * （arduino-cli 的自动原型生成不会覆盖所有情况，所以手写。） */
bool runMotion(char c);
uint32_t nowMs();
void applyOutput();
void setWheels(int8_t left, int8_t right, uint8_t duty);
void brakeCar();

char    cmdBuf[10];
uint8_t cmdLen = 0;

void printCal()
{
  Serial.print(F("[校准] 左="));  Serial.print(gainLeft);
  Serial.print(F("  右="));       Serial.print(gainRight);
  Serial.print(F("  速度="));     Serial.print(speedPermille / 10);
  Serial.print('.');
  Serial.print(speedPermille % 10);
  Serial.print(F("%  转弯="));    Serial.print(scaleSpeed(turnDuty));
  Serial.print(F("  （右/左="));
  Serial.print((uint16_t)((uint32_t)gainRight * 1000 / gainLeft));
  Serial.println(F("/1000）"));

  // 机器可读的一行：烧录脚本（烧录.bat）靠它核对"实际生效值"。
  // 故意只用 ASCII，避免脚本按不同编码解析中文而出错。**别删这一行**。
  Serial.print(F("[CAL] L="));  Serial.print(gainLeft);
  Serial.print(F(" R="));       Serial.print(gainRight);
  Serial.print(F(" S="));       Serial.print(speedPermille);
  Serial.print(F(" FWD="));     Serial.print(scaleSpeed(DUTY_BASE));
  Serial.print(F(" TURN="));    Serial.println(scaleSpeed(turnDuty));
}

void loadCal()
{
  if (EEPROM.read(EE_MAGIC_ADDR) != EE_MAGIC) { return; }
  uint16_t gl = 0, gr = 0, sp = 0;
  EEPROM.get(EE_DATA_ADDR,      gl);
  EEPROM.get(EE_DATA_ADDR + 2,  gr);
  EEPROM.get(EE_SPEED_ADDR,     sp);
  if (gl >= 150 && gl <= 400) { gainLeft  = gl; }
  if (gr >= 150 && gr <= 400) { gainRight = gr; }
  if (sp >= 600 && sp <= 1400) { speedPermille = sp; }

  const uint8_t td = EEPROM.read(EE_TURN_ADDR);
  if (td >= 60 && td <= 160) { turnDuty = td; }
}

void saveCal()
{
  EEPROM.put(EE_DATA_ADDR,      gainLeft);
  EEPROM.put(EE_DATA_ADDR + 2,  gainRight);
  EEPROM.put(EE_SPEED_ADDR,     speedPermille);
  EEPROM.write(EE_TURN_ADDR,    turnDuty);
  EEPROM.write(EE_MAGIC_ADDR, EE_MAGIC);
}

void handleSerialCmd()
{
  cmdBuf[cmdLen] = '\0';

  /* ---- 心跳（App 每 800ms 发一个 '!'）----------------------------------
   * 为什么要有：蓝牙链路会「假活」—— HC-05 掉电复位后手机上仍然显示已连接、
   * 发送也不报错，但车一个字都收不到。App 靠「车还回不回话」判断真活，
   * 所以这里必须立刻回一个标记。
   *
   * ★ 必须抢在 runMotion 前面：
   *   一旦落进 runMotion 的运动分支，会被当成一次动作，
   *   心跳就变成干扰源了。也**不刷新 lastCommandMs** —— 心跳不代表有人在操作，
   *   不能拿它喂抬手即停的看门狗。
   * ★ 不用 K/Y/M/N：K 是「转一圈」标定，Y 是转动计时，都会撞。 */
  if (cmdLen == 1 && cmdBuf[0] == '!')
  {
    Serial.println(F("#OK"));
    return;
  }

  /* ---- 先试运动命令（单字符）----
   * 蓝牙 App 发的就是 F/B/L/R/S/G/P 单个字母。
   * 只拦长度 1：L250 / S1050 / B1 / Q390 这些调试命令照旧往下走。 */
  if (cmdLen == 1 && runMotion(cmdBuf[0])) { return; }

  char k = cmdBuf[0];
  if (k >= 'a' && k <= 'z') { k = (char)(k - 32); }   // 小写也认

  int16_t v = 0;
  uint8_t i = 1;
  bool    neg = false;
  if (i < cmdLen && cmdBuf[i] == '-') { neg = true; i++; }
  for (; i < cmdLen; i++)
  {
    if (cmdBuf[i] < '0' || cmdBuf[i] > '9') { break; }
    v = (int16_t)(v * 10 + (cmdBuf[i] - '0'));
  }
  if (neg) { v = (int16_t)(-v); }

  switch (k)
  {
    case 'L': if (v >= 150 && v <= 400) { gainLeft  = (uint16_t)v; } break;
    case 'R': if (v >= 150 && v <= 400) { gainRight = (uint16_t)v; } break;
    case 'S':
      if (v >= 600 && v <= 1400)
      {
        speedPermille = (uint16_t)v;
        // 正在走的话立刻按新速度重算目标（ramp 会平滑爬过去，不会突跳）
        if (moving) { targetDuty = scaleSpeed(wheelCmdDuty); }
      }
      break;
    case 'T': if (v >= 60 && v <= 160) { turnDuty = (uint8_t)v; } break;
    case 'W': saveCal(); Serial.println(F("[校准] 已写入 EEPROM")); break;
    /* B = 蜂鸣器自检。B 三声（收集音） / B1 启动音 / B2 结束音
     * 用来确认 A3 那根线接对了、发声正常。 */
    case 'B':
      if (v == 1)      { buzzPlay(SEQ_START, SEQ_START_N); Serial.println(F("[BUZZ] 启动音（两声上行）")); }
      else if (v == 2) { buzzPlay(SEQ_STOP,  SEQ_STOP_N);  Serial.println(F("[BUZZ] 结束音（一声低）")); }
      else             { buzzPlay(SEQ_PICK,  SEQ_PICK_N);  Serial.println(F("[BUZZ] 收集音（三声急促）")); }
      return;

    case 'D':
      gainLeft  = GAIN_LEFT;
      gainRight = GAIN_RIGHT;
      speedPermille = SPEED_PERMILLE;
      turnDuty = DUTY_TURN;
      EEPROM.write(EE_MAGIC_ADDR, 0x00);              // 擦掉存档
      Serial.println(F("[校准] 已恢复默认值"));
      break;
    case '?': break;
    default: return;
  }
  printCal();
}

void serviceSerial()
{
#if DEBUG_SERIAL
  static uint32_t cmdLastMs = 0;

  while (Serial.available() > 0)
  {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n')
    {
      if (cmdLen > 0) { handleSerialCmd(); cmdLen = 0; }
    }
    else if (cmdLen < sizeof(cmdBuf) - 1)
    {
      cmdBuf[cmdLen++] = c;
      cmdLastMs = nowMs();
    }
  }

  /* 半截命令超时丢弃（2026-11-19 加）：
   * 蓝牙偶尔会丢字节、或者换行没送到。cmdBuf 一旦被垃圾字节填满，
   * 后面的命令就全部因为"缓冲满了"被丢掉，直到碰巧来一个换行 ——
   * 表现成"车突然对任何命令都不理，只能重启"。300ms 没下文就当没这回事。 */
  if (cmdLen > 0 && (uint32_t)(nowMs() - cmdLastMs) > 300)
  {
    cmdLen = 0;
  }
#endif
}

bool     ledOn         = false;
uint32_t ledOffAtMs    = 0;

/* ---------------------------------------------------------------------------
 *  【函数原型】
 * -------------------------------------------------------------------------*/
uint32_t nowMs();
void     setOneWheel(uint8_t pinGo, uint8_t pinBack, uint8_t pinEn,
                     int8_t dir, bool goHighOnForward, uint8_t duty);
void     applyOutput();
void     setWheels(int8_t left, int8_t right, uint8_t duty);
void     brakeCar();
uint8_t  rampedDuty(uint8_t baseDuty);
void     refreshRampedTarget();
void     serviceRamp();
void     pulseLed();
void     serviceLed();
void     serviceAutoStop();
bool     runMotion(char c);

/* ---------------------------------------------------------------------------
 *  setup()
 * -------------------------------------------------------------------------*/
void setup()
{
  pinMode(LEFT_MOTOR_GO, OUTPUT);
  pinMode(LEFT_MOTOR_BACK, OUTPUT);
  pinMode(RIGHT_MOTOR_GO, OUTPUT);
  pinMode(RIGHT_MOTOR_BACK, OUTPUT);
  pinMode(LEFT_MOTOR_EN, OUTPUT);
  pinMode(RIGHT_MOTOR_EN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  // 注意：**不要动 Timer0 的预分频**（TCCR0B）。
  // D5/D6 的 PWM 就跑在 Timer0 上，预分频同时是 millis()/delay() 的时基。
  // 这里只需要 pinMode + analogWrite，频率固定 977Hz。

#if DEBUG_SERIAL
  Serial.begin(9600);
  loadCal();                     // 先把 EEPROM 里的左右增益读回来，再打印横幅
  Serial.println(F("=============================================="));
  Serial.println(F(" DirSpeedTest：降速 + 起步防打滑"));
  Serial.print (F("   全局速度="));      Serial.print(speedPermille / 10);
  Serial.print (F("."));                 Serial.print(speedPermille % 10);
  Serial.println(F("%"));
  Serial.print (F("   前进 duty=")); Serial.println(scaleSpeed(DUTY_BASE));
  Serial.print (F("   后退 duty=")); Serial.println(scaleSpeed(DUTY_BACK));
  Serial.print (F("   转弯 duty=")); Serial.println(scaleSpeed(turnDuty));
  Serial.print (F("   旋转 duty=")); Serial.println(scaleSpeed(DUTY_SPIN));
  Serial.print (F("   起步曲线 kick=")); Serial.print(DUTY_KICK);
  Serial.print (F("  hold="));          Serial.print(KICK_HOLD_MS);
  Serial.print (F("ms  accel="));       Serial.print(ACCEL_PER_SEC);
  Serial.println(F("/s"));
#if RAMP_ON
  Serial.print (F("   按住加速 从 ")); Serial.print(RAMP_START_PCT);
  Serial.print (F("% 爬到 100%（上限 ")); Serial.print(scaleSpeed(DUTY_BASE));
  Serial.print (F("），用时 ")); Serial.print(RAMP_FULL_MS);
  Serial.println(F("ms"));
#else
  Serial.println(F("   按住加速 已关闭（按下即巡航速度）"));
#endif
  Serial.print (F("   死区补偿 trim: 左=")); Serial.print(TRIM_LEFT);
  Serial.print (F("  右="));            Serial.println(TRIM_RIGHT);
  Serial.print (F("   增益 gain:     左=")); Serial.print(gainLeft);
  Serial.print (F("  右="));            Serial.println(gainRight);
  Serial.print (F("   EN 交叉="));       Serial.println(SWAP_EN ? F("是(左轮用D6/右轮用D5)") : F("否"));
  Serial.print (F("   抬手即停="));
#if DEADMAN_ADAPT
  Serial.print(F("自适应 1.35×帧间隔，起始阈值 "));
  Serial.print(deadmanMs);
  Serial.println(F("ms"));
#else
  Serial.print(DEADMAN_FIXED_MS);
  Serial.println(F("ms（固定阈值）"));
#endif
  Serial.println(F(" 蓝牙命令：F前进 B后退 L左旋 R右旋 S停   多字符=调试参数"));
  Serial.println(F(" 调试参数示例：L250 左增益  S1100 速度  W 存盘  D 恢复默认"));
  Serial.println(F("=============================================="));
#endif


  /* 蜂鸣器：普通数字输出，靠 micros() 软件翻转发声。
   * ★ 不用 tone()：它占用 Timer2，而电机 PWM 的时基在 Timer0。
   *   软件方波不碰任何定时器，最省心。 */
  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);


  brakeCar();          // 上电先确保电机停着
}

/* ---------------------------------------------------------------------------
 *  单个轮子：方向 + 占空比
 * -------------------------------------------------------------------------*/
void setOneWheel(uint8_t pinGo, uint8_t pinBack, uint8_t pinEn,
                 int8_t dir, bool goHighOnForward, uint8_t duty)
{
  if (dir == DIR_STOP)
  {
    digitalWrite(pinGo, LOW);
    digitalWrite(pinBack, LOW);
    analogWrite(pinEn, 0);
    return;
  }

  bool forward  = (dir == DIR_FORWARD);
  bool goIsHigh = forward ? goHighOnForward : !goHighOnForward;

  digitalWrite(pinGo,   goIsHigh ? HIGH : LOW);
  digitalWrite(pinBack, goIsHigh ? LOW  : HIGH);
  analogWrite(pinEn, duty);
}

/* ---------------------------------------------------------------------------
 *  算一侧的最终占空比：死区补偿（offset）+ 增益补偿（scale）
 * ---------------------------------------------------------------------------
 *  cmd    : 当前指令占空比（就是爬升曲线上的那个数）
 *  trim   : 死区补偿量（谁先动）
 *  gain   : 增益（256 = 1.0 倍；谁转得快）
 *  target : 本次动作的巡航占空比（前进 120 / 后退 96 / 旋转 108）
 *
 *  处理顺序：先加死区补偿 → 再乘增益。两件事分开，互不干扰。
 *
 *      补偿量
 *   trim ┤██████████╮
 *        │           ╲
 *        │            ╲
 *        0 ┴────────────╲─────────► 指令占空比
 *        0        FADE_START   目标(target)
 *
 *  要点：
 *    ① FADE_START 必须高于两侧阈值（默认 95 > 73 > 60）。
 *       如果从 kick 就淡出，左轮在指令 60 只拿到 73，刚好卡在阈值上，
 *       阈值差再大一点就又会晚一步 —— 所以先给满。
 *    ② 淡出终点是**本次动作的目标值**，不是写死的 120。
 *       倒车目标 96、旋转目标 108 都低于 120，若终点固定 120，
 *       这两个动作永远淡不完，补偿会一直加着 → 持续跑偏。
 *    ③ 增益只在巡航时起作用（死区补偿已经淡出了），所以调 GAIN 不会
 *       影响起步同步；调 TRIM 也不会影响巡航直线。
 *       ★ 这条靠 buildDuty() 里"增益也按 cmd 淡入"来保证。上一版漏了这层
 *       淡入，GAIN 直接乘在起步段，结果右轮被压低 8 个 duty 才起转，
 *       表现为"左轮先动、车往右斜"（2026-11-16 实测）。改这里务必保留淡入。
 * -------------------------------------------------------------------------*/
uint8_t buildDuty(uint8_t cmd, uint8_t trim, uint16_t gain, uint8_t target)
{
  if (cmd == 0) { return 0; }

  // 用 32 位：gain 允许超过 256（把慢的那侧调快），
  // duty(≤295) × 400 会超出 uint16，用 16 位会溢出回绕成小值。
  uint32_t duty = cmd;

  // 淡出终点 = 本次动作的目标值。倒车 96、旋转 108 都低于 120，
  // 若终点写死 120，这两个动作永远淡不完，补偿会一直加着 → 持续跑偏。
  const uint8_t fadeEnd = (target > COMP_FADE_START) ? target : COMP_FADE_START;

  // ---- ① 死区补偿 ----
  if (trim != 0)
  {
    if (cmd <= COMP_FADE_START)
    {
      duty = (uint16_t)cmd + trim;                       // 全额补
    }
    else if (cmd < fadeEnd)
    {
      duty = (uint16_t)cmd
           + (uint16_t)trim * (uint16_t)(fadeEnd - cmd)
             / (uint16_t)(fadeEnd - COMP_FADE_START);    // 线性淡出
    }
    // cmd >= fadeEnd：不补
  }

  /* ---- ② 增益补偿 ------------------------------------------------------
   * ★ 必须和 ① 一样按 cmd 淡入，否则就是 2026-11-16 那次"左轮先动"的元凶：
   *
   *   TRIM 是**加法**（cmd + 13，把左轮门槛 73 拉平到右轮的 60），
   *   GAIN 是**乘法**（右轮 × 225/256）。
   *   两个一起上，右轮被压低 → 右轮要更高的 cmd 才起转：
   *       左轮 cmd ≥ 60 起转，右轮 cmd ≥ 68 起转 → 左轮早 8 个 duty，
   *   ACCEL 300/s 下就是约 27ms，肉眼可见"左轮先转、车往右斜"。
   *
   *   上方注释 ③ 早就写明"增益只在巡航时起作用，调 GAIN 不会影响起步同步"，
   *   但原实现无条件乘，根本没做这件事 —— 这里补齐：
   *       cmd ≤ COMP_FADE_START   → 不压（g = 256），起步段只允许 TRIM 说话
   *       cmd ≥ fadeEnd           → 全额按 GAIN 压，巡航行为完全不变
   *       中间                    → 线性过渡，不留突变点
   *
   *   注意 g 可以是负数方向（gain < 256 时是压），所以用 int32_t 算。
   * ------------------------------------------------------------------- */
  if (gain != 256)
  {
    int32_t g = (int32_t)gain;

    if (cmd <= COMP_FADE_START)
    {
      g = 256;                                   // 起步段：不参与
    }
    else if (cmd < fadeEnd)
    {
      const int32_t span = (int32_t)fadeEnd - (int32_t)COMP_FADE_START;
      if (span > 0)
      {
        g = 256 + ((int32_t)gain - 256)
                * ((int32_t)cmd - (int32_t)COMP_FADE_START) / span;
      }
    }

    if (g != 256 && g > 0) { duty = duty * (uint16_t)g / 256; }
  }

  return (duty > 255) ? 255 : (uint8_t)duty;
}

/* 把当前方向 + 当前占空比（含左右补偿）写到硬件 */
void applyOutput()
{
#if GAIN_STRAIGHT_ONLY
  // 只有两轮同向（前进/后退）才算直行；单边转弯、原地旋转不套 GAIN，
  // 否则旋转会画弧、左右转弯半径不一致。
  const bool straight = (wheelLeft == wheelRight && wheelLeft != DIR_STOP);
  const uint16_t gL = straight ? gainLeft  : (uint16_t)256;
  const uint16_t gR = straight ? gainRight : (uint16_t)256;
#else
  const uint16_t gL = gainLeft;
  const uint16_t gR = gainRight;
#endif

  const uint8_t dutyL = buildDuty(currentDuty, TRIM_LEFT,  gL, targetDuty);
  const uint8_t dutyR = buildDuty(currentDuty, TRIM_RIGHT, gR, targetDuty);

  setOneWheel(LEFT_MOTOR_GO,  LEFT_MOTOR_BACK,  LEFT_MOTOR_EN,
              wheelLeft,  false, wheelLeft  == DIR_STOP ? 0 : dutyL);
  setOneWheel(RIGHT_MOTOR_GO, RIGHT_MOTOR_BACK, RIGHT_MOTOR_EN,
              wheelRight, true,  wheelRight == DIR_STOP ? 0 : dutyR);
}

/* ---------------------------------------------------------------------------
 *  下发一个动作
 * ---------------------------------------------------------------------------
 *  duty 是"巡航占空比"，不会立刻生效 —— 由 serviceRamp() 从起步曲线爬上去。
 *
 *  ★ 换向（或从静止重新起步）时把 currentDuty 清零：
 *    这样 direction 脚翻转的瞬间 ENA=0（桥臂关断、电机不带电），
 *    既避免了反接冲击电流，也让"重新起步"必然走一遍防打滑曲线。
 * -------------------------------------------------------------------------*/
void setWheels(int8_t left, int8_t right, uint8_t duty)
{
  if (left == DIR_STOP && right == DIR_STOP)
  {
    brakeCar();
    return;
  }

  const bool dirChanged  = (left != wheelLeft) || (right != wheelRight);
  const bool freshPress  = dirChanged || !moving;   // 新的一次按下（含换动作）

  if (dirChanged)
  {
    currentDuty = 0;     // 换向先断电，再重新爬
    holdUntilMs = 0;
  }
  if (freshPress) { holdStartMs = nowMs(); holding = true; }   // 按住计时从这里重新开始

  wheelLeft  = left;
  wheelRight = right;
  moving     = true;
  wheelCmdDuty = duty;                 // 记住标称值：改全局速度时要用它重算

  targetDuty   = scaleSpeed(rampedDuty(duty));

  lastCommandMs = nowMs();

  applyOutput();   // 方向立刻生效；占空比交给 serviceRamp() 爬向 targetDuty
}

/* ---------------------------------------------------------------------------
 *  停车 = 真刹车（四个 IN 全低 + 使能给满 → 电机两端短路）
 * -------------------------------------------------------------------------*/
void brakeCar()
{
  wheelLeft   = DIR_STOP;
  wheelRight  = DIR_STOP;
  moving      = false;
  targetDuty  = 0;
  currentDuty = 0;
  wheelCmdDuty = 0;
  holdUntilMs = 0;
  holdStartMs = 0;      // 松手 → 计时清零，下次按下从低速重新爬
  holding     = false;

  digitalWrite(LEFT_MOTOR_GO, LOW);
  digitalWrite(LEFT_MOTOR_BACK, LOW);
  digitalWrite(RIGHT_MOTOR_GO, LOW);
  digitalWrite(RIGHT_MOTOR_BACK, LOW);
  analogWrite(LEFT_MOTOR_EN, 255);
  analogWrite(RIGHT_MOTOR_EN, 255);
}

/* ---------------------------------------------------------------------------
 *  按住加速：目标占空比随着「这一次按住」的时长线性上升
 * ---------------------------------------------------------------------------
 *  baseDuty 是动作的巡航目标（前进 120 / 后退 96）。
 *      按住 0ms            → base × RAMP_START_PCT%（120 → 78，慢速蠕行）
 *      按住 RAMP_FULL_MS   → base 封顶（"不快过某个速度"就是这个 base）
 *
 *  ★ 它只改「目标」，不改「当前」：真正爬升的斜率仍由下面的起步曲线负责，
 *    所以 0~0.2 秒那一段防打滑不会被破坏，两条曲线是串联的。
 *  ★ holdStartMs 只在「新按下 / 换动作」时重置，重发帧不会重置 ——
 *    否则每 200ms 来一帧，速度永远爬不上去。
 * -------------------------------------------------------------------------*/
uint8_t rampedDuty(uint8_t baseDuty)
{
#if !RAMP_ON
  return baseDuty;
#else
  if (baseDuty == 0) { return 0; }

  uint16_t startDuty = (uint16_t)baseDuty * RAMP_START_PCT / 100;
  if (startDuty < DUTY_KICK) { startDuty = DUTY_KICK; }
  if (startDuty >= baseDuty) { return baseDuty; }        // 参数配歪时别算出怪值

  if (!holding) { return (uint8_t)startDuty; }

  const uint32_t held = nowMs() - holdStartMs;
  if (held >= (uint32_t)RAMP_FULL_MS) { return baseDuty; }

  const uint16_t span = (uint16_t)(baseDuty - startDuty);
  return (uint8_t)(startDuty + (uint16_t)((uint32_t)span * held / RAMP_FULL_MS));
#endif
}

/* 每拍刷新目标值（在 serviceRamp 的最前面调）。
 * 转弯 / 原地旋转不参与曲线：它们的 duty 本来就贴着起转门槛（约 80），
 * 再压到 65% 会「按了不转、松手才动」，手感反而更差。 */
void refreshRampedTarget()
{
  if (!moving || wheelCmdDuty == 0) { return; }

#if RAMP_ON
  const bool straight = (wheelLeft == wheelRight && wheelLeft != DIR_STOP);
  if (!straight) { return; }
#endif

  targetDuty = scaleSpeed(rampedDuty(wheelCmdDuty));
}

/* ---------------------------------------------------------------------------
 *  起步加速曲线（防打滑）—— 这是本程序的核心
 * ---------------------------------------------------------------------------
 *  把 "0 → 巡航占空比" 拆成三段，避免电机一上来就输出最大扭矩把轮子搓空：
 *
 *      ① 起步：currentDuty 从 0 直接给到 DUTY_KICK（够转、但扭矩不大）
 *      ② 保持：KICK_HOLD_MS 内不动，让两个轮子同步咬合
 *      ③ 爬升：之后按 ACCEL_PER_SEC 匀速加，直到 targetDuty
 *
 *  下降（收油 / 减速）走另一条斜率 DECEL_PER_SEC，比加速快，
 *  这样松手或者换向时车不会"迟钝"。
 *
 *  函数每 RAMP_TICK_MS 更新一次，并且用"实际经过的时间"算步进，
 *  所以即使 loop() 被串口打印之类的操作拖慢，曲线也不会变形。
 * -------------------------------------------------------------------------*/
void serviceRamp()
{

  refreshRampedTarget();          // 按住越久，目标值越高（封顶在 DUTY_BASE）

  if (currentDuty == targetDuty) { return; }

  const uint32_t t = nowMs();

  // ---- ① 从静止起步：直接给"起步占空比" ---------------------------------
  if (currentDuty == 0 && targetDuty > 0)
  {
    currentDuty = (targetDuty < DUTY_KICK) ? targetDuty : DUTY_KICK;
    holdUntilMs = t + KICK_HOLD_MS;
    rampMs      = t;
    applyOutput();
#if DEBUG_SERIAL
    Serial.print(F("  [起步] kick="));
    Serial.println(currentDuty);
#endif
    return;
  }

  // ---- ② 起步保持期：占空比按住不动 -------------------------------------
  if (holdUntilMs != 0)
  {
    if ((int32_t)(t - holdUntilMs) < 0) { return; }   // 还没到时间
    holdUntilMs = 0;
    rampMs = t;
    return;                                            // 这一拍只结束保持，下一拍开始爬
  }

  // ---- ③ 按斜率爬升 / 下降 ----------------------------------------------
  if (t - rampMs < (uint32_t)RAMP_TICK_MS) { return; }
  const uint32_t dt = t - rampMs;    // 实际间隔（毫秒），保证曲线不随时间漂移
  rampMs = t;

  if (currentDuty < targetDuty)
  {
    uint32_t step = (uint32_t)ACCEL_PER_SEC * dt / 1000;
    if (step == 0) { step = 1; }                     // 至少挪一格，避免卡住
    uint16_t next = (uint16_t)currentDuty + (uint16_t)step;
    currentDuty = (next > targetDuty) ? targetDuty : (uint8_t)next;
  }
  else
  {
    uint32_t step = (uint32_t)DECEL_PER_SEC * dt / 1000;
    if (step == 0) { step = 1; }
    uint16_t next = (currentDuty > step) ? (uint16_t)(currentDuty - step) : 0;
    currentDuty = (next < targetDuty) ? targetDuty : (uint8_t)next;
  }

  applyOutput();

#if DEBUG_SERIAL
  if (currentDuty == targetDuty)
  {
    {
      Serial.print(F("  [到位] duty="));
      Serial.println(currentDuty);
    }
  }
#endif
}

/* ---------------------------------------------------------------------------
 *  LED / 超时停车
 * -------------------------------------------------------------------------*/
void pulseLed()
{
  digitalWrite(LED_PIN, HIGH);
  ledOn = true;
  ledOffAtMs = nowMs() + LED_PULSE_MS;
}

void serviceLed()
{
  if (ledOn && (long)(nowMs() - ledOffAtMs) >= 0)
  {
    digitalWrite(LED_PIN, LOW);
    ledOn = false;
  }
}

/* 用实测的帧间隔更新阈值：App 每 200ms 发一帧，走的就是这里。
 * 只采信 100~2000ms 的间隔 —— 小于 100 的是同一次按下的紧凑重发，
 * 大于 2000 的是"歇了一会儿又按"，都不该拿来当基准。 */
void noteFrameGap(uint32_t gap)
{
#if DEADMAN_ADAPT
  if (gap < 100 || gap > 2000) { return; }
  frameGapAvg = (uint16_t)(((uint32_t)frameGapAvg * 3 + gap) / 4);   // 一阶低通，抗单次抖动
  uint32_t th = (uint32_t)frameGapAvg * DEADMAN_PCT / 100;
  if (th < DEADMAN_MIN_MS) { th = DEADMAN_MIN_MS; }
  if (th > DEADMAN_MAX_MS) { th = DEADMAN_MAX_MS; }
  deadmanMs = (uint16_t)th;
#else
  (void)gap;
#endif
}

void serviceAutoStop()
{
  if (!moving) { return; }

  const uint16_t limit = DEADMAN_ADAPT ? deadmanMs : (uint16_t)DEADMAN_FIXED_MS;
  if (limit == 0) { return; }                       // 0 = 关掉抬手即停

  const uint32_t late = nowMs() - lastCommandMs;
  if (late > (uint32_t)limit)
  {
  #if DEBUG_SERIAL
    Serial.print(F("[超时] 松手 "));
    Serial.print(late);
    Serial.print(F("ms（阈值 "));
    Serial.print(limit);
    Serial.println(F("ms）→ 自动停车"));
  #endif
    brakeCar();
  }
}

uint32_t nowMs()
{
  return (uint32_t)millis();
}


/* ---------------------------------------------------------------------------
 *  处理一帧已解码的红外数据
 * -------------------------------------------------------------------------*/
/* ===========================================================================
 *  运动命令（蓝牙 App 发的就是单个字母）
 * ---------------------------------------------------------------------------
 *      F 前进    B 后退    L 左旋    R 右旋    S 停止
 *      G 遛狗开/关    P 比赛开/关
 *
 *  ★ 只认这 7 个字母；其余单字符（W 存盘 / D 恢复 / V 翻转 / M 音乐 /
 *    N 引脚 / Q 标定）仍然走下面 handleSerialCmd 的调试分支，不会被吃掉。
 *  ★ 抬手即停靠 lastCommandMs：App 按住时每 80ms 发一次，一旦断连
 *    或松手不再发，看门狗 450ms 后自动刹车。
 * =========================================================================*/
bool runMotion(char c)
{
  int8_t  lw   = DIR_STOP;
  int8_t  rw   = DIR_STOP;
  uint8_t duty = 0;

  switch (c)
  {
    case 'F': lw = DIR_FORWARD;  rw = DIR_FORWARD;  duty = DUTY_BASE; break;
    case 'B': lw = DIR_BACKWARD; rw = DIR_BACKWARD; duty = DUTY_BACK; break;
    /* 原地旋转：一轮前进一轮后退 */
    case 'L': lw = DIR_FORWARD;  rw = DIR_BACKWARD; duty = DUTY_SPIN; break;
    case 'R': lw = DIR_BACKWARD; rw = DIR_FORWARD;  duty = DUTY_SPIN; break;

    case 'S':
      brakeCar();
      pulseLed();
    #if DEBUG_SERIAL
      Serial.println(F("[动作] 停止"));
    #endif
      return true;


    default:
      return false;          // 不是运动命令，交给调试解析
  }

  pulseLed();
  lastCommandMs = nowMs();
  setWheels(lw, rw, duty);

#if DEBUG_SERIAL
  Serial.print(F("[动作] "));
  Serial.print(c);
  Serial.print(F("  L="));   Serial.print(lw);
  Serial.print(F(" R="));     Serial.print(rw);
  Serial.print(F("  duty=")); Serial.println(duty);
#endif
  return true;
}

/* ---------------------------------------------------------------------------
 *  loop()
 * -------------------------------------------------------------------------*/
void loop()
{
  /* 蓝牙（接 D0/D1，与 USB 同一路串口）和 USB 共用这里：
   * 单字符 = 运动命令，多字符 = 调试参数。 */
  serviceSerial();

  serviceBuzzer();
  serviceRamp();
  serviceLed();

  serviceAutoStop();
}

/* ============================================================================
 *  测完想回到"能自己调速度"的版本
 * ----------------------------------------------------------------------------
 *  用 04_pwm\RemoteControl_PWM（CH+/CH-/数字键 1~9 调档）。
 *  两个程序的引脚、接线、红外解析、软启动、刹车逻辑完全一样，
 *  区别只有"占空比从哪来"：这里写死，那边由档位算。
 *
 *  想再加一种规则，比如"转弯时内侧轮减速"，就在 KEY_TABLE 里给那两行填不同的 duty
 *  ——不过那需要 applyOutput() 支持左右两个不同占空比，改法见文件末尾 04_pwm 的注释。
 * ==========================================================================*/
