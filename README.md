# FOCD — Field-Oriented Control Drive

**Open-source hardware + firmware for field-oriented control (FOC) motor drives — a four-part series: a compact complete system, a standalone external encoder, a high-power drive, and an integrated joint module.**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

---

## What is this?

FOCD is a field-oriented control (FOC) drive project — the control method behind almost every quiet, efficient brushless (BLDC / PMSM) motor drive, from gimbals to robot joints. The repository is organised as **four stages**, each shipped with its own open-source hardware (schematic, PCB) and firmware.

> FOCD 是一套磁场定向控制（FOC）驱动器的开源项目。仓库按**四个阶段**组织，每一阶段都同时开放硬件（原理图、PCB）与固件源码。

The four stages are not one board grown larger step by step — they are four distinct forms covering different power classes and use cases:

| — | — |
|---|---|
| **01** | 一套**小型但完整**的驱动系统：供电、主控、功率级、固件齐备，可独立跑起来，是整条产品线的基础平台。 |
| **02** | 一个**独立的外置编码器**模块：装在电机轴上，为**外部驱动器**提供角度 / 速度反馈，自身不含功率级。 |
| **03** | 面向**大功率电机**的驱动：更高电压与电流能力、更强的散热与保护设计。 |
| **04** | 把驱动、减速与编码器收进同一个机械单元的**一体化关节模组**。 |

## Stages / 阶段规划

| Stage | Folder | Focus | Hardware | Firmware | Status |
|:-----:|--------|-------|:--------:|:--------:|:------:|
| 01 | [`01FOCD-Mini`](01FOCD-Mini) | **Compact complete system** — 小型完整系统，软硬件齐备、可独立运行 | Prototype | Bench baseline | [正反转与电机演奏](01FOCD-Mini/README.md) |
| 02 | [`02FOCD-Encoder`](02FOCD-Encoder) | **Standalone external encoder** — 独立外置编码器模块，配合外部驱动器使用 | Planned | Planned | 🚧 WIP |
| 03 | [`03FOCD-Pro`](03FOCD-Pro) | **High-power drive** — 大功率电机驱动，更高电压 / 电流与散热能力 | Planned | Planned | 🚧 WIP |
| 04 | [`04FOCD-Joint`](04FOCD-Joint) | **Integrated joint module** — 驱动 + 减速 + 编码器一体化关节 | Planned | Planned | 🚧 WIP |

Stage by stage / 逐级说明：

- **01 Mini — 小型完整系统.** 集成主控、供电、功率驱动与固件的完整原型系统：板上具备供电、主控、功率驱动与配套固件。它同时是后面几个阶段的参考平台。
- **02 Encoder — 外置编码器模块.** 独立的反馈单元，自身不含功率级，需要与外部驱动器配合工作。它装在电机轴上输出角度 / 速度，为没有集成反馈的驱动器补上闭环能力；模块内另有自己的固件，负责传感器读取与角度输出。
- **03 Pro — 大功率驱动.** 面向大功率电机：更高的母线电压与持续电流能力、更低损耗的功率级与针对大电流的采样方案，以及与之匹配的散热与保护设计。
- **04 Joint — 一体化关节模组.** 把前述能力收进同一个机械单元：驱动器、减速机构与编码器共处一体，直接作为机械臂 / 足式机器人的关节执行器使用。

## Repository layout / 仓库结构

```
FOCD/
├── 01FOCD-Mini/          # Stage 1 — hardware/ + firmware/
├── 02FOCD-Encoder/       # Stage 2 — hardware/ + firmware/
├── 03FOCD-Pro/           # Stage 3 — hardware/ + firmware/
├── 04FOCD-Joint/         # Stage 4 — hardware/ + firmware/
├── LICENSE
└── README.md
```

Each stage folder follows the same convention / 每个阶段目录结构一致：

```
0xFOCD-*/
├── hardware/     # schematics, PCB, BOM, 3D (KiCad and/or PDF releases)
└── firmware/     # MCU source, build configs, flashing notes
```

Hardware source files are published as editable project files where possible, together with exported PDF schematics and fabrication outputs so a board can be rebuilt without the original CAD tool. Firmware is plain C with per-stage build configs.

## Mini verified baseline / Mini实测基线

[K 版 3S 同步正反转](01FOCD-Mini/release/servo_field_3s_20261231/README.md)在固定空载台架完成 ±2 电 Hz、五组多起点双向测试和独立 STOP。使用方法见 [Mini 快速开始](01FOCD-Mini/README.md)。[实板证据索引](01FOCD-Mini/docs/logic_power_progress.md)保留 2S、原 3S、机械速度与演奏的独立版本。

## Getting started / 快速开始

1. Pick a stage and read its folder README — it lists the board revision, pinout, and build prerequisites.
2. **Hardware**: order the board from the released fabrication files, or open the source in KiCad and modify it. Check the BOM notes for part substitutions.
3. **Firmware**: open the project with the toolchain noted in that stage's README, build, and flash.
4. **Stage 2 provides external angle feedback.** Follow its folder README for wiring and calibration.
5. **Tuning**: current-loop gains and observer parameters are stage-specific. Follow the tuning notes before connecting a load.

⚠️ These boards switch real current into a motor. Use a current-limited bench supply for first power-up, keep fingers clear, and never hot-plug motor phases.

## Roadmap / 后续计划

- [ ] Publish Stage 1 hardware + firmware
- [ ] Publish Stage 2 hardware + firmware
- [ ] Publish Stage 3 hardware + firmware
- [ ] Publish Stage 4 hardware + firmware
- [ ] Add unified host-side tuning / monitoring tool
- [ ] Add per-stage test reports (waveforms, thermal, efficiency)

## Contributing / 参与

Issues and pull requests are welcome — bug reports on a specific board revision, part substitutions, firmware fixes, or tuning experience with different motors are all useful. For hardware changes, please open an issue first so the board revision stays traceable.

## License / 许可

Released under the [MIT License](LICENSE). Hardware design files are likewise published for reuse and modification.

---

Maintained by [@troywjz](https://github.com/troywjz).
