# 02 · FOCD-Encoder

**Stage 2 — A standalone external encoder module. 独立外置编码器模块。**

This stage is a sensor, not a drive. It is a self-contained encoder module that mounts on the motor shaft and reports angle / speed to an **external driver** — it carries no power stage of its own. Its purpose is to give closed-loop capability to drives that have none built in.

这一阶段是一块传感器，不是驱动器。它是一个自带固件的独立编码器模块，装在电机轴上，向外部的驱动器输出角度与速度；板上没有功率级。它的作用，是给本身不带反馈的驱动器补上闭环能力。

## Status / 状态

🚧 Work in progress — source files not yet published. / 开发中，源码尚未发布。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, mechanical mounting（原理图 / PCB / BOM / 安装结构） |
| `firmware/` | Sensor readout and angle-output firmware（传感器读取与角度输出固件） |

## Specifications / 主要规格

_TBD — sensor type and resolution, output interface (ABZ / SPI / UART / PWM), supply voltage, shaft and mounting dimensions, board revision._

## Notes / 说明

- Requires an external driver — this module provides feedback only. / 需配合外部驱动器使用，本模块只提供反馈。
- Mounting tolerance and shaft clearance affect angle accuracy; see the mechanical notes. / 安装同轴度与轴向间隙影响角度精度，见结构说明。
- Verify the angle output against a known reference before closing any loop. / 闭环前先用已知基准核对角度输出。
