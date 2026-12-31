# TwinA2DPSink

基于 ESP-IDF 的 ESP32 Classic Bluetooth 双设备蓝牙音频接收项目。

项目采用可扩展的开发板适配架构，核心蓝牙、音频播放、通话处理和设备控制逻辑与具体硬件解耦。用户可以在 `main/boards` 目录下新增开发板配置与适配代码，将项目扩展到不同的 ESP32 音频开发板。

![ESP32-LyraT-Mini V1.2 实物图](docs/esp32-lyrat-mini-v1.2.jpg)

## 功能特性

- 支持 ESP32 Classic Bluetooth（BR/EDR）
- 支持最多两台蓝牙设备同时连接
- 支持 A2DP 音频接收
- 支持 AAC 音频解码
- 支持 AVRCP 播放控制：播放、暂停、上一曲、下一曲和音量调节
- 支持 AVRCP 绝对音量同步
- 支持 HFP Hands-Free Profile 通话
- 支持 mSBC 宽带通话音频
- 支持来电检测、接听、拒接和挂断
- 支持本地来电铃声播放
- 支持通话期间的媒体音频路由切换
- 通话结束后恢复通话前的媒体播放状态
- 支持连接、断开连接和配对码语音提示
- 支持通过开发板按键控制播放和音量
- 支持多种音频 codec 和不同开发板的适配

## 项目架构

- `main/bt_sink/`：A2DP Sink、AVRCP Controller/Target、HFP Client 和蓝牙控制
- `main/audio/`：音频输入输出、音频播放、通话上下行、重采样、mSBC 处理和语音提示
- `main/boards/`：开发板、GPIO、I2C、I2S、ADC、音频 codec 和按键适配
- `main/assets/`：连接提示音、断开提示音、配对码和数字语音资源

## 开发板扩展

项目不会将具体开发板逻辑写死在蓝牙和音频核心代码中。新增开发板时，可以在 `main/boards` 目录下增加对应的开发板适配目录，实现开发板名称、音频 codec、I2C、I2S、功放、麦克风、按键和指示灯等配置与初始化逻辑。

现有开发板适配示例：

```text
main/boards/esp32-lyrat-mini/
├── esp32_lyrat_mini.h
├── esp32_lyrat_mini.cc
└── esp32_lyrat_mini_config.h
```

开发板选择通过以下 Kconfig 菜单完成：

```text
TwinHeadset Configuration
└── Target Board
```

## 双设备连接策略

项目最多允许两台 A2DP 设备同时保持连接，但音频输出为单路输出。

项目采用“首个开始播放的设备优先”策略：

1. 两台设备可以同时保持蓝牙连接。
2. 第一台开始播放的设备获得当前音频输出权。
3. 第二台设备开始播放时不会抢占当前正在输出的设备。
4. 第二台设备保持连接并等待，暂时不输出到扬声器。
5. 当前音频源停止播放、断开连接或持续静音后，等待中的设备才有机会接管音频输出。
6. 音频源切换时，系统只切换本地渲染路径，并丢弃不再输出的音频数据。
7. 通话结束后，系统优先恢复通话前正在播放的设备。

项目不采用抢占式切换，也不会在切换音频源时主动向当前设备发送 Pause 或 Suspend。

这样设计主要是为了提高不同手机、电脑、手机 App 以及不同操作系统之间的兼容性。不同设备或 App 对蓝牙接收端主动发送 Pause/Suspend 后的处理方式并不完全一致，部分设备可能不会再次发送 Start，或者出现播放状态异常、自动重启播放、播放状态不同步以及两个设备反复抢占等问题。

因此，项目通过本地音频输出仲裁完成设备切换：当前设备保持蓝牙连接，其音频数据在本地被丢弃；目标设备获得本地音频输出路径。这样可以减少对远端播放器状态的干预，提高不同手机和 App 组合下的兼容性。

## 连接兼容性说明

在部分电脑、操作系统或蓝牙音频应用中，电脑可能已经与 ESP32 建立蓝牙连接，但尚未启动 A2DP 媒体音频流。

此时可能出现以下现象：

- 电脑显示已经连接 ESP32
- 电脑仍然通过自身扬声器播放声音
- ESP32 没有输出电脑的媒体音频
- 日志中暂时看不到 A2DP 音频流开始的状态

这是因为电脑只完成了蓝牙连接和 A2DP 服务连接，但还没有向 ESP32 发送媒体流启动指令（`START`）。蓝牙连接建立并不代表媒体音频已经启用。

该问题在单设备连接和双设备连接时都可能出现，并不一定是项目的双设备仲裁逻辑导致的。

通常等待约 20 秒左右，电脑会自动启用媒体音频流并发送 `START` 指令。媒体音频启动后，ESP32 即可正常输出电脑音频。

因此，首次连接电脑后，如果发现音频仍从电脑扬声器播放，可以先保持蓝牙连接并等待约 20 秒，再确认电脑的音频输出设备是否已经切换到 ESP32。

## 通话音频处理

当 HFP 通话建立后，项目会切换到通话音频路径：

```text
手机
 │
 │ HFP / SCO
 ▼
ESP32 HFP Client
 │
 ├── 下行：手机 → ESP32 → 扬声器或耳机
 └── 上行：麦克风 → ESP32 → 手机
```

通话期间，A2DP 媒体音频不会继续输出到扬声器，已连接的蓝牙媒体设备保持连接；通话结束后，系统恢复通话前的媒体播放状态，并优先恢复通话前正在播放的设备。

## ESP32-LyraT-Mini V1.2 硬件说明

本项目包含 ESP32-LyraT-Mini V1.2 的开发板适配。

为了让录音链路也使用 ES8311，开发板进行了以下硬件修改：

- 将 C64、C65 移至 C21、C22
- 录音输入改为通过 ES8311 音频 codec 处理
- 不再使用 ES7243E 作为录音输入 codec

因此，当前 ESP32-LyraT-Mini V1.2 的播放和录音均通过 ES8311 完成。

## 必须应用的 ESP-IDF 补丁

为了正常支持双设备 A2DP 连接和项目使用的非抢占式音频仲裁，必须将以下两个补丁应用到对应的 ESP-IDF 源码中：

```text
scripts/patches/a2dp_sep_slot_fix.diff
scripts/patches/a2dp_first_started_wins.diff
```

### A2DP SEP 链路槽位修复

`a2dp_sep_slot_fix.diff` 用于修复 A2DP 连接过程中信令链路槽位和音频 SEP 槽位不一致的问题，避免设备在配置阶段被错误判定为已占用，影响双设备连接。

### 首个播放设备优先和非抢占式切换

`a2dp_first_started_wins.diff` 将 A2DP 音频仲裁逻辑调整为首个开始播放的设备优先。后续设备不会抢占当前正在输出的设备，当前设备的媒体数据在本地丢弃，而不是主动发送 Pause/Suspend，从而减少不同手机、电脑、App 和操作系统之间的兼容性问题。

### 应用补丁

补丁需要在 ESP-IDF 源码根目录执行，而不是在本项目目录执行。PowerShell 示例：

```powershell
$ProjectDir = "C:\esp\v6.2-beta1\esp-project\TwinA2DPSink"
$EspIdfDir = "C:\esp\v6.2-beta1\esp-idf"

git -C $EspIdfDir apply "$ProjectDir\scripts\patches\a2dp_sep_slot_fix.diff"
git -C $EspIdfDir apply "$ProjectDir\scripts\patches\a2dp_first_started_wins.diff"
```

补丁应与当前使用的 ESP-IDF 源码版本匹配。更换 ESP-IDF 版本后，需要重新检查并重新应用补丁。

## 编译环境

项目使用 ESP-IDF v6.2.0 环境进行编译。

项目使用 ESP32 Classic Bluetooth，因此目标芯片必须是 `esp32`。ESP32-S3、ESP32-C3、ESP32-C6 和 ESP32-H2 等没有 Classic Bluetooth 的芯片不在当前项目支持范围内。

## 编译、烧录与监视

在项目根目录执行：

```bash
idf.py set-target esp32
idf.py build
```

烧录固件时需要指定开发板串口号：

```bash
idf.py -p COM3 flash
```

查看运行日志：

```bash
idf.py -p COM3 monitor
```

也可以直接执行烧录并进入日志监视：

```bash
idf.py -p COM3 flash monitor
```

其中 `COM3` 需要替换为实际开发板串口号。

## 项目配置

进入配置菜单：

```bash
idf.py menuconfig
```

项目配置菜单为：

```text
TwinHeadset Configuration
```

可配置内容包括目标开发板和蓝牙设备名称。默认蓝牙设备名称为：

```text
TwinHeadset
```

## 目录结构

```text
.
├── main/
│   ├── audio/              # 音频输入、输出、处理和通话音频
│   ├── boards/             # 开发板适配层
│   ├── bt_sink/            # A2DP、AVRCP、HFP 和蓝牙控制
│   ├── assets/             # 语音提示音资源
│   ├── main.cc             # 应用入口
│   ├── CMakeLists.txt
│   ├── Kconfig.projbuild
│   └── idf_component.yml
├── docs/                   # 项目文档和开发板图片
├── partitions/             # Flash 分区表
├── scripts/
│   └── patches/            # 必须应用的 ESP-IDF 补丁
├── sdkconfig.defaults      # 默认 ESP-IDF 配置
└── CMakeLists.txt
```

## 当前说明

- 项目核心功能面向多种 ESP32 音频开发板
- 具体硬件通过 `main/boards` 目录进行适配
- 当前仓库已包含 ESP32-LyraT-Mini V1.2 的开发板适配
- 项目依赖 ESP32 Classic Bluetooth
- 双设备连接需要应用仓库中提供的两个 ESP-IDF 补丁
- 项目仍处于持续开发阶段，部分蓝牙设备和操作系统组合可能存在兼容性差异
