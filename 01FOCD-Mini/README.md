# 01 · FOCD-Mini

## 快速使用与演示

**当前台架烧录的是2S/3S适配候选版，3S已通过150 mA、±0.5电Hz平顺正反转和双向STOP，默认关断。** 3S相序探测使用200 mV；下列±2电Hz演示命令对应已验收的2S固定基线，演示前先恢复该BIN。候选版的供电窗口、操作参数与验证状态见[多电压适配](docs/motion_control.md#2s3s适配候选版)。

**当前可以展示：正转10秒 → 短暂停顿 → 反转10秒 → 自动停止，也可以在运行中发出STOP。** 沿用实测参数：150 mA、±2电Hz，目标约17 rpm。

在**连接ST-LINK的Windows电脑**上操作，沿用已验收的电机、编码器与2S电池接线，ST-LINK的3.3 V供电线保持断开。关闭其他占用ST-LINK的工具和上一轮脚本。板上应已烧录[固定基线BIN](release/continuous_rotation_20261228/focd_mini_motion.bin)；首次使用可通过STM32CubeProgrammer下载到`0x08000000`，校验后复位。

在仓库根目录打开PowerShell，执行下列命令。`$py`和`$cli`采用台架已配置的pyOCD Python环境、STM32CubeProgrammer路径；安装位置不同则修改这两项。

```powershell
Set-Location .\01FOCD-Mini\release\continuous_rotation_20261228
$py = "$env:APPDATA\uv\tools\pyocd\Scripts\python.exe"
$cli = "$env:LOCALAPPDATA\stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe"
$run = "../../firmware/focd_mini/tools/continuous_trial.py"

# 每次开始前复位；上一轮脚本退出后，再清除旧停止请求。
& $cli -c port=SWD mode=NORMAL reset=SWrst freq=100 -rst
Remove-Item -LiteralPath stop.request -ErrorAction SilentlyContinue

# 完整演示：正转10秒、停顿、反转10秒、停止。
& $py -B $run --drive --ma 150 --ehz 2 -2 --duration-ms 10000 --stop-file stop.request
```

按需要替换最后一条命令中的方向参数；**每轮运行前都先复位**：

| 展示方式 | 方向参数 |
|---|---|
| 正转后反转 | `--ehz 2 -2` |
| 单独正转10秒 | `--ehz 2` |
| 单独反转10秒 | `--ehz -2` |

**中途停止：** 在另一个PowerShell窗口进入同一个`release/continuous_rotation_20261228`目录，执行：

```powershell
Set-Content -LiteralPath stop.request -Value STOP
```

启动后脚本会先校零、探测相序和设置起始相位，再开始转动；看到`START`后观察电机。每段结束输出`DONE`，最终`HIGHZ=true`表示输出已关断。脚本输出`OFFLINE`时为离线检查；加上`--drive`才会实际驱动。

Mini集成主控、供电和三相驱动。当前实板基线已完成连续正反转和平顺性验收，默认启动保持功率级关断。

## 固定基线

[continuous_rotation_20261228](release/continuous_rotation_20261228/README.md)：150 mA电流参考、±2电Hz，两组正反各10秒全部完成。9次孤立残差正常中性处理，零故障，body峰值3208/3300周期；用户确认平顺程度可接受。台架每相截止显式为200 mA，常规构建默认150 mA。

实测BIN为49,856字节，SHA256 `831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7`。基线校验会检查源码和重建镜像，整理工作须保持该BIN一致。

## 入口

- [运动控制与保护](docs/motion_control.md) / [可编辑架构图](docs/motion_control.drawio)
- [实板证据](docs/logic_power_progress.md) / [软件计划](docs/software-plan.md)
- [CubeMX工程](firmware/focd_mini/focd_mini.ioc) / [VS Code工作区](firmware/focd_mini/focd_mini.code-workspace)
- [原理图](hardware/SCH_Schematic1_1-P1.png)
- [演奏工作流](firmware/focd_mini/PLAYER.md) / [演奏图](docs/motor_player.drawio)
- [编码器机械参考](docs/encoder_rework.md) / [夹具图](docs/encoder_fixture.html)

## 构建与回归

在`firmware/focd_mini`执行，先把对应CMake、Ninja、ARM GNU工具加入PATH：

```powershell
python -B tools/verify_motion_baseline.py
python -B tools/verify_motion_baseline.py --build
python -B tools/verify_offline.py --host-gcc gcc
```

前两条为基线核对与字节一致重建；第三条运行现有主机回归、26个Debug/Release镜像及符号/SRAM检查。所有命令均为离线操作。

## 硬件与时钟

目标STM32F103TBU6、DRV8316CR、MT6701。CubeMX工程保留8 MHz有源HSE Bypass、PLL×9，APB1 36 MHz、APB2 72 MHz、ADC 12 MHz。TIM1中心对齐、ARR=1800、PSC=0、RCR=1；CC4=1790触发U/V/W注入采样。SSI使用重映射SPI1，驱动器和编码器共享总线，由固件统一管理。

台架磁铁为径向充磁、居中、刚性随转子同步，气隙约2–3 mm。供电与实际标定数值保存在基线记录中。

## 后续模块

速度/位置闭环、音乐和负载验收按独立目标推进；Stage 2外置编码器、Stage 3大功率驱动及Stage 4关节模组保留在项目路线中。本轮工作固定已验收旋转基线并整理项目。
