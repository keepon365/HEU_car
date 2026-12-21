# HEU_car

Arduino UNO 四路寻迹 + 四轴机械臂一体化小车（**最终版 v5.0**）。

车端通过 **HC-05 经典蓝牙 / USB 串口**（9600 8N1）接收文本命令；电脑端用浏览器 Web Serial 打开综合控制台调参，手机端用 `HEU_car_arm_web.apk`（WebView + 原生蓝牙 SPP）加载同一套控制台页面。

> 版本说明：`v5.0` 在 `v4.5` 实车标定值基础上集成了 4 轴混合舵机（2×180° + 2×360°）驱动、停点「自动 / 手动等继续」双模式与终点调姿，EEPROM 版本 `v14`。更早的纯蓝牙遥控版（CarControl + ZYAR20A App）、寻迹 v3.3~v4.5 迭代版与重复的旧调参工具已从 `main` 精简；完整历史保留在 git 提交记录与 `XL` 分支中。

---

## 功能特性

- **四路寻迹**：5ms 采样 + 窗口众数滤波（剔除 `0000` / `0101` / `1010` 噪点），三档温和正向差速（走廊直行 / 轻柔修正 / 温和弯道），黑线 = LOW。
- **停点与任务流程**：漏桶积分识别 12×2cm 横线停点，默认 5 个停点；停点 1~4 可逐个设为「自动定时停（默认 3s）」或「手动等待继续寻迹（`CONT`）」；第 5 个停点进入终点调姿（先停 2s，再仅物理左轮前进 510ms）。
- **起步补偿**：破静摩脉冲（Kick）、停点再起步预调转向（方案 1）、单轮提前启动抢跑（方案 2），针对重载与静摩擦导致的起步跑偏。
- **四轴机械臂**：B 底座 360°、S 右大臂 180°、E 左前臂 180°、G 夹爪 360°，全非阻塞驱动；180° 轴大步长缓动 + 末端过冲回拉 + 软限位；360° 轴限时转动 + 看门狗停转 + 自动泄力。可在手动停点 `HOLD` 期间抓取，完成后点「继续寻迹」发车。
- **电脑端综合控制台**：寻迹调参 / 机械臂调试 / 同屏联调三视图，实时遥测、参数面板、原地演练、后台日志录制与导出。
- **手机端**：`HEU_car_arm_web.apk` 内嵌同一份控制台页面，通过原生蓝牙 SPP 连接 HC-05。

---

## 目录结构

```
HEU_car/
├── README.md
├── HEU_car_arm_web.apk          手机端安装包（Android 6.0+）
├── firmware/
│   ├── LineTracker_v5_0/        ★ 最终主控固件（寻迹 + 机械臂一体化）
│   │   ├── LineTracker_v5_0.ino
│   │   ├── MotorDriver.h / .cpp  L298N 双轮驱动
│   │   └── ArmDriver.h / .cpp    4 轴混合舵机驱动
│   ├── ArmTest/                 机械臂独立测试固件（ArmTest v2.1）
│   └── TrackTest/               四路寻迹探头测试固件（TrackTest v1.0）
├── pc-tools/
│   ├── track-tester/            ★ 综合控制台 v5.0（双击 启动寻迹测试台.bat）
│   │   ├── track.html / serve.py
│   │   └── 启动寻迹测试台.bat
│   └── arm-tester/              机械臂独立测试台（配合 ArmTest）
│       ├── arm.html / serve.py
│       └── 启动机械臂测试台.bat
├── android/
│   ├── html_apk/                手机端 WebView 壳源码（com.heu.car.web）
│   ├── zyar.keystore            签名密钥（别名 zyar，密码 zyar1234）
│   └── build_html_apk.sh        重新打包手机端 APK
└── docs/
    ├── 使用说明.md              ★ 烧录、连接、调参、跑车、机械臂操作
    ├── 硬件接线.md              引脚分配与接线注意
    ├── 通信协议.md              v5.0 完整串口命令表与遥测格式
    ├── 交接文档.md              代码地图、参数体系、状态机、踩坑清单
    ├── 寻迹固件版本记录.md      LineTracker v3.3 ~ v5.0 迭代记录
    └── 寻迹测试台版本记录.md    track-tester v3.3 ~ v5.0 迭代记录
```

---

## 硬件概览

| 模块 | 说明 | 引脚 |
|---|---|---|
| 主控 | Arduino UNO | — |
| 电机驱动 | L298N，两路差速 | 左轮 EN=D5、IN=D8/D9；右轮 EN=D6、IN=D10/D11 |
| 寻迹探头 | 四路，黑线=LOW | 最左=D4、中左=A0、中右=A4、最右=A1 |
| 机械臂 | 混合舵机 2×180° + 2×360° | B 底座=D2、S 右大臂=D7、E 左前臂=D12、G 夹爪=D3 |
| 按键 S1 | 启动 / 运行中急停（外接 4.7K 下拉，按下=HIGH） | A2 |
| 蜂鸣器 / LED | 提示音 / 状态指示 | A3 / D13 |
| 蓝牙 | HC-05 经典蓝牙，9600 8N1 | D0 / D1（硬件串口） |

> ⚠️ 电机方向默认值 `SW=0, IL=1, IR=1`、探头顺序与 D5/D6/D8~D11 配对均为实车验证锁定值，不要随意修改。详见 [docs/硬件接线.md](docs/硬件接线.md)。

---

## 快速开始

### 1. 烧录主固件

用 Arduino IDE 打开 `firmware/LineTracker_v5_0/LineTracker_v5_0.ino`，开发板选 **Arduino UNO**，直接上传（仅依赖内置 `EEPROM` 与 `Servo` 库）。

或用 `arduino-cli`：

```bash
arduino-cli compile --fqbn arduino:avr:uno firmware/LineTracker_v5_0
arduino-cli upload  -p COM9 --fqbn arduino:avr:uno firmware/LineTracker_v5_0
```

> 上传失败时先拔掉 HC-05 再试；COM 口按实际修改。

### 2. 电脑端综合控制台（调参 / 调试）

1. 双击 `pc-tools/track-tester/启动寻迹测试台.bat`（需要 Python 3，浏览器用 Edge / Chrome）。
2. 自动打开 `http://127.0.0.1:8771/track.html?v=5.0`，点右上角「点击连接串口」，选择 **9600** 的串口（USB 口或 HC-05 蓝牙虚拟串口）。
3. 页面自动同步全部参数；`🛑 全车急停 (X)`、`🦾 臂泄力 (AX)`、`💾 存盘 (W)`、`▶ 继续寻迹 (CONT)` 常驻顶部。

### 3. 手机端 App

1. 安装根目录的 `HEU_car_arm_web.apk`（`com.heu.car.web`，Android 6.0+）。
2. 先在系统蓝牙里配对 `HC-05`（PIN `1234` 或 `0000`）。
3. 打开 App → 点顶部连接按钮 → 选择 `HC-05`；Android 12+ 需允许「附近设备」权限。
4. 横屏使用，界面与电脑控制台一致（寻迹调参 / 机械臂调试 / 同屏联调）。

### 4. 跑一轮完整流程

1. 小车架空或放上赛道，上电后机械臂默认全轴泄力。
2. 按车上红色按键 **S1**（或在控制台点 `S1` / 发 `S1`）：蜂鸣提示，倒计时 3 秒后自动出发。
3. 行驶中每压过一条横线停点计数 +1：
   - 停点 1~4：自动模式停 3 秒后自动离点；手动模式停在 `HOLD`，此时可操作机械臂，完成后点「继续寻迹 (`CONT`)」（或发 `CONT`）发车。
   - 第 5 个停点：先刹停 2 秒，再仅物理左轮前进 510ms 微调姿态，蜂鸣结束音并进入 `DONE`。
4. 运行中再按 **S1** 或发 `X`/`STOP`：底盘立即刹车 + 机械臂全轴泄力；`DONE` 后再按 S1 可从起点重新开始。

---

## 文档导航

| 想知道 | 看 |
|---|---|
| 怎么烧录、连接、调参、操作机械臂、常见故障 | [docs/使用说明.md](docs/使用说明.md) |
| 每个引脚怎么接、为什么这么接 | [docs/硬件接线.md](docs/硬件接线.md) |
| 串口发什么命令、车端回什么 | [docs/通信协议.md](docs/通信协议.md) |
| 代码结构、状态机、参数默认值、踩坑 | [docs/交接文档.md](docs/交接文档.md) |
| 每个版本改了什么 | [docs/寻迹固件版本记录.md](docs/寻迹固件版本记录.md)、[docs/寻迹测试台版本记录.md](docs/寻迹测试台版本记录.md) |

---

## 重新打包手机端 APK

```bash
# 默认输出到根目录 HEU_car_arm_web.apk；打包前自动从 pc-tools/track-tester/track.html 同步页面
bash android/build_html_apk.sh

# 可选：覆盖版本号 / 输出路径
OUT=D:/tmp/HEU_car_arm_web.apk VCODE=2 VNAME=1.1 bash android/build_html_apk.sh
```

依赖：Android SDK（build-tools 35.0.0、platforms/android-35）、JDK 17（d8 不支持 JDK 25 的 class 文件；可用 `HEU_JDK` 指定 JDK 目录）。
