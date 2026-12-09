# FOCD — Field-Oriented Control Drive

**Open-source hardware + firmware for sensorless and encoder-based FOC motor drives, built up in four progressive stages.**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

---

## What is this?

FOCD is a field-oriented control (FOC) drive project — the control method behind almost every quiet, efficient brushless (BLDC / PMSM) motor drive, from gimbals to robot joints. The repository is organised as **four incremental stages**, each shipped with its own open-source hardware (schematic, PCB) and firmware:

> FOCD 是一套磁场定向控制（FOC）驱动器的开源项目。仓库按**四个递进阶段**组织，每一阶段都同时开放硬件（原理图、PCB）与固件源码，可以先从最小可用系统跑起来，再逐级叠加闭环、功率级与整机集成。

Why staged instead of one big design? Because each stage is independently buildable, and each one answers a distinct question: *can it spin?* → *can it hold speed and position?* → *can it drive real loads reliably?* → *can it live inside a joint?*

## Stages / 阶段规划

| Stage | Folder | Focus | Hardware | Firmware | Status |
|:-----:|--------|-------|:--------:|:--------:|:------:|
| 01 | [`01FOCD-Mini`](01FOCD-Mini) | **Minimum viable drive** — get a single motor spinning with open-loop / current-loop FOC on the smallest sensible power stage | Planned | Planned | 🚧 WIP |
| 02 | [`02FOCD-Encoder`](02FOCD-Encoder) | **Feedback stage** — add a magnetic encoder and close the speed / position loops | Planned | Planned | 🚧 WIP |
| 03 | [`03FOCD-Pro`](03FOCD-Pro) | **Full-featured drive** — complete power stage, current sensing, protection, comms interface | Planned | Planned | 🚧 WIP |
| 04 | [`04FOCD-Joint`](04FOCD-Joint) | **Integrated joint module** — driver + reduction + encoder in one mechanical unit | Planned | Planned | 🚧 WIP |

Stage by stage / 逐级说明：

- **01 Mini** — 最小可用系统。单电机、单板，先验证 PWM 时序、电流采样与转子角度估算这条最核心的链路。目标是"能稳定转起来"。
- **02 Encoder** — 在 01 的基础上加入编码器反馈，把开环 / 电流环升级为速度环与位置环，开始能"守住"指令。
- **03 Pro** — 完整功率级与工业级设计：更大电流能力、更完善的过流 / 过压 / 过温保护、外部通讯接口（CAN / UART），面向真实负载长时间运行。
- **04 Joint** — 一体化关节模组。把驱动器、减速机构、编码器装进同一个机械单元，面向机械臂 / 足式机器人关节场景。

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

Hardware source files are published as editable project files where possible, together with exported PDF schematics and fabrication outputs so the board can be rebuilt without the original CAD tool. Firmware is plain C with per-stage build configs.

## Getting started / 快速开始

1. Pick a stage and read its folder README — it lists the board revision, pinout, and build prerequisites.
2. **Hardware**: order the board from the released fabrication files, or open the source in KiCad and modify it. Check the BOM notes for part substitutions.
3. **Firmware**: open the project with the toolchain noted in that stage's README, build, and flash. Defaults are chosen so a board with the stock motor spins on first power-up.
4. **Tuning**: current-loop gains and observer parameters are stage-specific. Follow the tuning notes before connecting a load.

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
