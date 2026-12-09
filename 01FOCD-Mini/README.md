# 01 · FOCD-Mini

**Stage 1 — Minimum viable FOC drive. 最小可用 FOC 驱动。**

The starting point: one motor, one small board, and the core loop coiled down to what actually matters — PWM timing, current sensing, and rotor angle estimation. If it spins smoothly here, the later stages have a foundation.

第一阶段的全部目标：让一台电机平稳转起来。板上只保留 PWM 驱动、电流采样与角度估算这条主链，把外围功能全部去掉，用它验证最底层的控制时序。

## Status / 状态

🚧 Work in progress — source files not yet published. / 开发中，源码尚未发布。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, fabrication outputs（原理图 / PCB / BOM / 生产文件） |
| `firmware/` | MCU source, build config, flashing notes（固件源码 / 编译配置 / 烧录说明） |

## Specifications / 主要规格

_TBD — board revision, input voltage, continuous / peak current, supported motor, MCU family._

## Notes / 说明

- First power-up: use a current-limited supply. / 首次上电请使用限流电源。
- Tuning notes are published with the firmware release. / 调参说明随固件发布。
