# 01 · FOCD-Mini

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

**3S实板演示已通过。** 150 mA、±2电Hz，稳态约17 rpm。正转10秒，停顿后反转10秒，自动停止。可随时写入STOP。两组实测均完成，现场确认与2S相当、连续平顺。

在连接ST-LINK的Windows电脑上操作。沿用台架电机、编码器与3S电池，断开ST-LINK的3.3 V供电线，保留SWD与共地。关闭其他占用ST-LINK的程序。使用[3S旋转验收BIN](release/rotation_3s_20261229/focd_mini_motion.bin)，用STM32CubeProgrammer下载到`0x08000000`并校验复位。

在仓库根目录打开PowerShell，执行下列命令。`$py`和`$cli`采用台架已配置的pyOCD Python环境、STM32CubeProgrammer路径；安装位置不同则修改这两项。

```powershell
Set-Location .\01FOCD-Mini\release\rotation_3s_20261229
$py = "$env:APPDATA\uv\tools\pyocd\Scripts\python.exe"
$cli = "$env:LOCALAPPDATA\stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe"
$run = "../../firmware/focd_mini/tools/continuous_trial.py"

# 每次开始前复位；上一轮脚本退出后，再清除旧停止请求。
& $cli -c port=SWD mode=NORMAL reset=SWrst freq=100 -rst
Remove-Item -LiteralPath stop.request -ErrorAction SilentlyContinue

# 完整演示：正转10秒、停顿、反转10秒、停止。
& $py -B $run --drive --ma 150 --probe-mv 200 --ehz 2 -2 --duration-ms 10000 --stop-file stop.request
```

按需要替换最后一条命令中的方向参数；**每轮运行前都先复位**：

| 展示方式 | 方向参数 |
|---|---|
| 正转后反转 | `--ehz 2 -2` |
| 单独正转10秒 | `--ehz 2` |
| 单独反转10秒 | `--ehz -2` |

**中途停止：** 在另一个PowerShell窗口进入同一个`release/rotation_3s_20261229`目录，执行：

```powershell
Set-Content -LiteralPath stop.request -Value STOP
```

启动后脚本会先校零、探测相序和设置起始相位，再开始转动；看到`START`后观察电机。每段结束输出`DONE`，最终`HIGHZ=true`表示输出已关断。脚本输出`OFFLINE`时为离线检查；加上`--drive`才会实际驱动。

### 切换电池或用途

| 台架用途 | 匹配的固件和清单 | 使用要点 |
|---|---|---|
| 3S 演奏 | [MotionRecital](firmware/motor_recital/) | 使用本页开头的播放命令 |
| 3S 机械速度闭环 | [全圈平顺基线](release/servo_3s_20261231/README.md) | ±5.49 rpm，14 秒，使用匹配的安装标定和速度指令 |
| 3S 正反转 | [3S 验收包](release/rotation_3s_20261229/) | 上述命令使用 200 mV 相序探测 |
| 2S 正反转 | [2S 冻结基线](release/continuous_rotation_20261228/README.md) | 启动与 STOP 窗口都进入 `release/continuous_rotation_20261228`，改用 `--probe-mv 150` |

切换时先停止并确认关断，再烧录对应 BIN。每套固件使用随附清单和符号表。[运动控制说明](docs/motion_control.md)记录供电锁存、保护门限及验收范围。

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

前两条核对并重建 2S 冻结基线。第三条执行主机回归与 29 项 ARM 构建，覆盖符号、SRAM、四份已验收 BIN 的哈希和录像版逐字节重建。全程离线。使用 `python -B tools/verify_servo_baseline.py --build` 从固定提交重建 3S 全圈基线。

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
