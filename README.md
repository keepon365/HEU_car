# HEU_car

蓝牙遥控小车。Arduino UNO 裸机固件 + 自写 Android 遥控 App + 电脑端调参工具。

> 当前版本 **v4.0**（2026-11-29）：已移除超声波、云台舵机、两颗 360° 舵机、
> 遛狗模式、比赛模式和音乐播放，只保留基础运动控制。

---

## 目录结构

```
HEU_car/
├── firmware/
│   └── CarControl/
│       └── CarControl.ino        车端固件（单文件，1129 行）
├── android/
│   ├── src/…/MainActivity.java   遥控界面（1050 行）
│   ├── src/…/BtLink.java         蓝牙 SPP 链路（双向 + 心跳 + 写超时守护）
│   ├── src/…/Updater.java        App 自更新
│   ├── res/                      图标等资源
│   ├── AndroidManifest.xml       清单（版本号由构建脚本注入，别写死）
│   ├── zyar.keystore             签名密钥（密码 zyar1234，别名 zyar）
│   └── build_apk.sh              不用 Gradle 的打包脚本
├── pc-tools/
│   └── tuner/                    电脑端调参（不烧录、不写 EEPROM）
│       ├── 启动图形界面.bat      浏览器图形界面（推荐）
│       ├── start.bat             命令行版
│       ├── 检查串口状态.bat      蓝牙串口自检
│       ├── tune.html / tune.ps1 / serve.py / check.ps1
│       └── 说明.md
├── scripts/
│   ├── 烧录.bat                  改参数 → 编译 → 烧录 → 读回校验
│   └── 发布.bat                  打包 → 提交 → 推送
├── docs/
│   ├── 交接文档.md               ★ 接手先读这篇
│   ├── 通信协议.md               命令表
│   └── 硬件接线.md               接线与踩坑
├── dist/                         发布产物（App 从 GitHub 读这里自更新）
├── ZYAR20A遥控.apk               最新安装包
└── 红外遥控车.apk                厂商原始包，仅作历史参考
```

---

## 硬件

| 件 | 说明 |
|---|---|
| 主控 | Arduino UNO |
| 驱动 | L298N（ENA→D6，ENB→D5，**两根交叉**，见 `SWAP_EN`） |
| 底盘 | ZYAR20A 亚克力，两轮差速 |
| 通信 | HC-05 经典蓝牙，接 D0/D1（硬件串口，9600） |
| 交互 | 蜂鸣器 A3、板载 LED D13 |

详细接线和四个反直觉的坑：`docs/硬件接线.md`

---

## 快速开始

**烧录固件**

```bash
arduino-cli compile --fqbn arduino:avr:uno firmware/CarControl
arduino-cli upload  -p COM9 --fqbn arduino:avr:uno firmware/CarControl
```

或双击 `scripts/烧录.bat`（会先改参数再编译烧录，最后读回校验）。

**打包 App**

```bash
cd android && VCODE=13 VNAME=4.0 NOTE="说明" bash build_apk.sh
```

或双击 `scripts/发布.bat`（打包 + 提交 + 推送，推送走 127.0.0.1:7890）。

**电脑上调参数**（不烧录）

双击 `pc-tools/tuner/启动图形界面.bat`，用 Edge/Chrome 打开，选蓝牙串口。

---

## 三份必读文档

| 想知道 | 看 |
|---|---|
| 项目现状、参数含义、踩过的坑 | `docs/交接文档.md` |
| 蓝牙发什么命令、怎么回 | `docs/通信协议.md` |
| 线怎么接、为什么这么接 | `docs/硬件接线.md` |
