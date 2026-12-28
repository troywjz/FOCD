# 01 · FOCD-Mini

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
