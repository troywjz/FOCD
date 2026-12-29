# FOCD-Mini · 3S 旋转演奏

单电机四声部，巡航 **60 rpm（每秒一圈）**。默认不出力。实测使用 STM32F103、DRV8316CR、MT6701 和 7 极对 2804 电机，固定台架、无桨、空载。普通正反转请使用[独立旋转固件](../../README.md)。

## 使用

1. 在连接 ST-LINK 的 Windows 电脑上准备 Python、带 ST-LINK 支持的 pyOCD 和 STM32CubeProgrammer。脚本优先使用 uv 的 pyOCD 环境。检查 [play.ps1](play.ps1) 中的工具路径与本机一致。
2. 3S 电池独立供电，ST-LINK 只接 SWD 和共地，断开其 3.3 V 供电线。用 STM32CubeProgrammer 把本目录 BIN 写到 `0x08000000`，校验后复位。已烧录相同版本可跳过。换镜像时同时换用匹配的清单和符号表。
3. 在本目录打开 PowerShell。个人曲谱不随仓库分发。已有本地 `flower_dance.json` 时跳过转换。转换时将 `$scorePath` 指向自己的 MusicXML、MIDI 或 CSV。超过四声部的起音会被省略。

```powershell
$py = "$env:APPDATA\uv\tools\pyocd\Scripts\python.exe"
& $py -B ..\focd_mini\tools\motion_music.py $scorePath --reduce --output .\flower_dance.json
.\play.ps1 -Rotate
```

看到 `OFFLINE` 后按需选择一条启动命令。每次只运行一个实例，保持转轴周围空旷。

| 用途 | 命令 |
|---|---|
| 旋转试听开头 12 秒 | `.\play.ps1 -Drive -Rotate -Seconds 12` |
| 旋转演奏整曲 | `.\play.ps1 -Drive -Rotate` |
| 静止演奏 | `.\play.ps1 -Drive` |
| 中途停止 | 在同一目录的另一个窗口执行 `.\play.ps1 -Stop` |

启动脚本会复位、核对板端镜像、校零并探测相序。结束后检查 `RESULT` 与 `HIGHZ=true`。主机请求 STOP 包含文件轮询和通信延迟。板端每 50 µs 检查收到的 STOP，心跳中断 100 ms 关断。发生保护关断先检查供电、编码器和日志。台架历史上静止时也出现过弱磁和失跟，完全断电重接曾暂时恢复，原因待查。

## 发声与旋转

α 轴是定子平面内沿 U 相的固定方向。旋转磁场带动转子，音频激励沿 α 轴振动发声。对电角度 θ，将音频指令 a 分解成 `Δid = a cos θ` 和 `Δiq = −a sin θ`，电流与电压前馈使用相同方向。角度来自 MT6701 编码器。这里的 10 kHz 是音频采样率，电机没有用高频注入估算转子位置。[可编辑控制图](../../docs/motor_player.drawio) · [参考工程](https://github.com/kongj2356-code/FOC_Algorithm-Project/tree/925d798e66d64176eb4b2b41b07836f96b1f6471)

- 20 kHz 谱面时标，10 kHz 四声部合成与电流环。保留起音、延音和力度，按并发力度预算补偿片段与整曲的音量差。频率低于 5 kHz，每个事件至少 4 个谱面时标。旋转演奏限 1–285 秒。
- 巡航目标为 7 电 Hz，首尾各 250 ms 电流渐变和 750 ms 速度渐变。起步 150 mA，巡航 105 mA，加力上限 156 mA，音频分量限制在 20 mA 内。
- 双 ADC 每帧共采七次，原始读数独立检查过流。U 相取校零后的中值，V、W 相取平均。运行时单次残差异常先中性输出，连续异常关断。每相 200 mA 截止，滤波后的正交电流及跟踪误差限 30 mA。旋转电压矢量限 500 mV，静止限 400 mV。

## 复现与验收

在 `../focd_mini` 中执行 `cmake --preset MotionRecital` 和 `cmake --build --preset MotionRecital`。使用同一 ELF 生成 BIN、符号和清单。用 `Get-FileHash .\focd_mini_motion.bin` 核对本目录镜像与 [manifest.json](manifest.json) 中的 SHA-256。

[验收记录](validation.json) · [编码器轨迹](progress.csv) · [历史慢转版](../../release/recital_3s_20261229/acceptance.json)

两次完整演奏均执行了 2,441 个事件，现场确认旋律清楚、转动平顺。原始谱面在转换时省略了 48 个超出四声部上限的起音。两轮分别有 17 次及 12 次孤立残差，均恢复，零故障。峰值 3268/3300 周期。独立 STOP 试验在播放到 5.13 秒时中止，该时间是播放进度。
