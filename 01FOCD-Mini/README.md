# 01 · FOCD-Mini

**Stage 1 — A small but complete drive system. 小型完整系统。**

This is not a bare test board that only proves PWM timing. It is a compact, self-contained drive: power input, MCU, power stage and firmware all live on one small board, so it runs on its own the moment you power it — and it serves as the reference platform for the stages that follow.

这不是一块只验证控制时序的试验板，而是一套小而完整的驱动系统：供电、主控、功率驱动与配套固件都在同一块小板上，上电即可独立运行。后续阶段都以它为参考平台。

## Status / 状态

🚧 Work in progress — schematic image added and software plan drafted; firmware not yet implemented. / 开发中，原理图图片已加入，软件规划已起草，固件尚未实现。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, fabrication outputs（原理图 / PCB / BOM / 生产文件） |
| [`hardware/SCH_Schematic1_1-P1.png`](hardware/SCH_Schematic1_1-P1.png) | Board schematic, page 1（原理图第 1 页） |
| `firmware/` | MCU source, build config, flashing notes（固件源码 / 编译配置 / 烧录说明） |
| [`docs/software-plan.md`](docs/software-plan.md) | Draft software plan for the Mini board（Mini 板软件规划稿） |

## Specifications / 主要规格

_TBD — board revision, input voltage, continuous / peak current, supported motor, MCU family, control loops provided._

## Notes / 说明

- Complete system: supply, control and power stage on one board — no external driver required. / 完整系统：供电、控制与功率级同板，无需外接驱动器。
- First power-up: use a current-limited supply. / 首次上电请使用限流电源。
- Tuning notes are published with the firmware release. / 调参说明随固件发布。
