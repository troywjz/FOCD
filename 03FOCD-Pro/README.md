# 03 · FOCD-Pro

**Stage 3 — A drive that can carry a real load. 完整功率级，面向真实负载。**

Where the previous stages are about control, this one is about surviving continuous operation: a proper power stage, more current headroom, full protection (over-current, over-voltage, over-temperature), and a communication interface so the drive can be commanded by a host.

前两阶段关注的是控制本身，这一阶段关注的是"能不能长时间带载跑"。更大的功率级与电流能力、完整的过流 / 过压 / 过温保护，以及可供上位机指挥的通讯接口。

## Status / 状态

🚧 Work in progress — source files not yet published. / 开发中，源码尚未发布。

## Contents / 目录

| Path | Description |
|------|-------------|
| `hardware/` | Schematic, PCB, BOM, fabrication outputs（原理图 / PCB / BOM / 生产文件） |
| `firmware/` | MCU source, build config, flashing notes（固件源码 / 编译配置 / 烧录说明） |

## Specifications / 主要规格

_TBD — input voltage range, continuous / peak current, protection thresholds, comms interfaces (CAN / UART), board revision._

## Notes / 说明

- Thermal design and shielding notes are part of the hardware release. / 热设计与布局要点随硬件发布。
- Protection thresholds are configurable in firmware; defaults are conservative. / 保护阈值可在固件中配置，默认值偏保守。
