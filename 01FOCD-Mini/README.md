# 01 · FOCD-Mini

> **2027-01-02 重装磁环的台架** 见[重标定正反转包和 STOP 操作](docs/motion_control.md#磁环重装后的正反转)。新零位为 14,649，原 K 版使用 398。[后续复测](docs/motion_control.md#重装后的可靠性复核)在约 334° 再次触发反向失跟，排查前请勿重复出力。下方冻结版本的实测记录对应原安装，旋转演奏尚未在新安装上验收。

## 3S 单电机演奏

**每秒一圈，边转边演奏。** 3S 实板已连续两次完整演奏 280.67 秒，现场确认旋律清楚、转动平顺。[实板记录](firmware/motor_recital/validation.json)包括曲终自动停止和单独的外部 STOP 测试。

在连接 ST-LINK 的 Windows 电脑上使用 3S 电池，断开 ST-LINK 的 3.3 V 供电线，保留 SWD 与共地。先按[演奏说明](firmware/motor_recital/README.md)准备对应固件和本地曲谱。下面的命令从仓库根目录开始执行。

```powershell
Set-Location .\01FOCD-Mini\firmware\motor_recital
.\play.ps1 -Rotate        # 离线检查，不连接电机
.\play.ps1 -Drive -Rotate # 完整旋转演奏
```

**随时停止**　另开一个 PowerShell 窗口，在同一目录执行 `.\play.ps1 -Stop`。试听开头可在启动命令后加 `-Seconds 12`。去掉 `-Rotate` 可静止演奏。输出 `HIGHZ=true` 表示已确认功率级关断。

## 正转、反转与停止

**[K 版 3S 同步电角基线](release/servo_field_3s_20261231/README.md)** 使用 125 mA、±2 电 Hz，机械巡航约 ±17.14 rpm。下面的命令正转 10 秒，停顿后反转 10 秒，最后自动停止。现场确认旋转非常平顺。[五组双向验收和异常记录](docs/motion_control.md#40-断电重接后对照与多起点验证)保留了首次长测的一次电流残差保护关断。

仅在匹配标定的 2804、7 极对、3S 固定空载台架上操作。断开 ST-LINK 的 3.3 V 供电线，保留 SWD 与共地，关闭其他占用 ST-LINK 的程序。用 STM32CubeProgrammer 将 [K 版 BIN](release/servo_field_3s_20261231/focd_mini_motion.bin) 写入 `0x08000000`，校验并复位。更换电机或磁铁装配后需重新标定。

在仓库根目录打开PowerShell，执行下列命令。`$py`和`$cli`采用台架已配置的pyOCD Python环境、STM32CubeProgrammer路径；安装位置不同则修改这两项。

```powershell
Set-Location .\01FOCD-Mini\release\servo_field_3s_20261231
$py = "$env:APPDATA\uv\tools\pyocd\Scripts\python.exe"
$cli = "$env:LOCALAPPDATA\stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe"
$run = "../../firmware/focd_mini/tools/continuous_trial.py"

# 仅检查本地文件
& $py -B "../../firmware/focd_mini/tools/verify_servo_baseline.py" --field
if ($LASTEXITCODE -ne 0) { throw "K baseline mismatch" }

# 确认上一轮已经退出并高阻关断后，复位并清除旧停止请求
& $cli -c port=SWD mode=NORMAL reset=SWrst freq=1000 -rst
if ($LASTEXITCODE -ne 0) { throw "Reset failed" }
Remove-Item -LiteralPath stop.request -ErrorAction SilentlyContinue

# 正转 10 秒，停顿后反转 10 秒，自动停止
& $py -B $run --drive --ma 125 --probe-mv 200 --ehz 2 -2 --duration-ms 10000 --stop-file stop.request
```

按下表替换最后一条命令中的方向参数。**每轮运行前都先复位**。

| 展示方式 | 方向参数 |
|---|---|
| 正转后反转 | `--ehz 2 -2` |
| 反转后正转 | `--ehz -2 2` |
| 单独正转10秒 | `--ehz 2` |
| 单独反转10秒 | `--ehz -2` |

**中途停止**　在另一个 PowerShell 窗口进入同一个 `release/servo_field_3s_20261231` 目录，执行以下命令。

```powershell
Set-Content -LiteralPath stop.request -Value STOP
```

脚本先做高阻编码器预检，再校零、探相和对齐。看到 `START` 后观察电机。完整段输出 `DONE`，提前停止另记，最终 `HIGHZ=true` 表示输出已关断。去掉 `--drive` 可离线检查参数。故障后排查原因，保持关断。

### 切换电池或用途

| 台架用途 | 匹配的固件和清单 | 使用要点 |
|---|---|---|
| 3S 演奏 | [MotionRecital](firmware/motor_recital/) | 使用本页开头的播放命令 |
| 3S 机械速度闭环 | [全圈平顺基线](release/servo_3s_20261231/README.md) | ±5.49 rpm，14 秒，使用匹配的安装标定和速度指令 |
| 3S 同步正反转 K | [K 版验收包](release/servo_field_3s_20261231/) | 上述命令，125 mA、200 mV 探相 |
| 3S 原演示 | [原 3S 验收包](release/rotation_3s_20261229/) | 两个窗口均使用此包目录和对应 BIN，运行参数改用 `--ma 150 --probe-mv 200` |
| 2S 正反转 | [2S 冻结基线](release/continuous_rotation_20261228/README.md) | 两个窗口均使用此包目录和对应 BIN，运行参数改用 `--ma 150 --probe-mv 150` |

切换时先停止并确认关断，再烧录对应 BIN。每套固件使用随附清单和符号表。旧演示沿用各自的校验流程，`--field` 只检查 K 版。[运动控制说明](docs/motion_control.md)记录供电锁存、保护门限及验收范围。

## 入口

- [运动控制与保护](docs/motion_control.md) / [可编辑架构图](docs/motion_control.drawio)
- [实板证据](docs/logic_power_progress.md) / [软件计划](docs/software-plan.md)
- [CubeMX工程](firmware/focd_mini/focd_mini.ioc) / [VS Code工作区](firmware/focd_mini/focd_mini.code-workspace)
- [原理图](hardware/SCH_Schematic1_1-P1.png)
- [演奏工作流](firmware/motor_recital/README.md) / [演奏图](docs/motor_player.drawio)
- [编码器机械参考](docs/encoder_rework.md) / [夹具图](docs/encoder_fixture.html)

## 构建与回归

在`firmware/focd_mini`执行，先把对应CMake、Ninja、ARM GNU工具加入PATH：

```powershell
python -B tools/verify_motion_baseline.py
python -B tools/verify_motion_baseline.py --build
python -B tools/verify_offline.py --host-gcc gcc
```

前两条核对并重建 2S 冻结基线。第三条执行主机回归与 31 项 ARM 构建，覆盖符号、SRAM、五份已验收 BIN 的哈希和录像版逐字节重建。全程离线。使用 `python -B tools/verify_servo_baseline.py --build` 从固定提交重建 3S 机械速度基线，追加 `--field` 则重建 K 版。

后续伺服和力反馈开发使用独立的 [MotionServo 资源候选](docs/software-plan.md#motionservo-资源预算)。日常正反转和演奏继续用上面的验收包。在 `firmware/focd_mini` 执行以下命令即可单独检查候选固件。

```powershell
cmake --preset MotionServo
cmake --build --preset MotionServo
Get-Content build/motion_servo/resource_report.json
```

[3S 速度补偿与停滞保护](docs/motion_control.md#3s-速度补偿与停滞保护)使用单独的 `MotionServoRipple` 实验预设。通用 `MotionServo` 关闭台架补偿，保留停滞保护。

## 硬件与时钟

目标STM32F103TBU6、DRV8316CR、MT6701。CubeMX工程保留8 MHz有源HSE Bypass、PLL×9，APB1 36 MHz、APB2 72 MHz、ADC 12 MHz。TIM1中心对齐、ARR=1800、PSC=0、RCR=1；CC4=1790触发U/V/W注入采样。SSI使用重映射SPI1，驱动器和编码器共享总线，由固件统一管理。

台架磁铁为径向充磁、居中、刚性随转子同步，气隙约2–3 mm。供电与实际标定数值保存在基线记录中。

## 后续模块

位置与速度闭环的负载验收、音量和失真测量见[软件计划](docs/software-plan.md)。
