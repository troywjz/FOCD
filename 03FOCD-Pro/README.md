# 03 · FOCD-Pro

**Stage 3 — A drive for high-power motors. 面向大功率电机的驱动。**

Where Stage 1 keeps everything small and complete, this stage scales up the part that matters when the motor gets big: a higher bus voltage, much higher continuous current, a low-loss power stage, current sensing that stays accurate at high current, and the thermal and protection design that continuous operation demands.

第一阶段把整套系统做小做全，这一阶段则把"电机变大之后真正吃紧"的部分全面加强：更高的母线电压、大得多的持续电流能力、低损耗功率级、在大电流下仍准确的采样方案，以及与长时间运行匹配的散热与保护设计。

## Status / 状态

🚧 Work in progress — source files not yet published. / 开发中，源码尚未发布。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, fabrication outputs（原理图 / PCB / BOM / 生产文件） |
| `firmware/` | MCU source, build config, flashing notes（固件源码 / 编译配置 / 烧录说明） |

## Specifications / 主要规格

_TBD — input voltage range, continuous / peak phase current, power device choice, protection thresholds, comms interfaces, cooling method, board revision._

## Notes / 说明

- Thermal design and high-current layout notes are part of the hardware release. / 热设计与大电流布局要点随硬件发布。
- Protection thresholds are configurable in firmware; defaults are conservative. / 保护阈值可在固件中配置，默认值偏保守。
- High-current paths need proper wire gauge and terminal torque — see the assembly notes. / 大电流回路需匹配线径与端子扭矩，见装配说明。
