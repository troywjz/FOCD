# FOCD-Mini 连续旋转基线

2026-12-28 实板验收，用户确认连续正反转的平顺程度可接受。固件默认关断。Git固定标签：`mini_motion_baseline_20261228`。

| 项目 | 固定值 |
|---|---|
| BIN | `focd_mini_motion.bin`，49,856字节 |
| SHA256 | `831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7` |
| 电流参考 / 每相截止 | 150 mA / 显式台架选项200 mA |
| 电角频率 | ±2 Hz，7极对下目标约17.14 rpm |
| 实板复测 | 两组正反转各10秒，共四段40秒，无故障 |
| 中性处理 / 周期峰值 | 9次孤立残差事件 / 3208周期，截止3300周期 |
| 结束状态 | 高阻，软件复位后默认off |

`rotation_trace.txt`保存对应此BIN的原始数值；`acceptance_summary.json`给出四段位移和结束状态。
`calibration.json`与`calibration_trace.txt`保存往返13点的相位标定，零位398、方向+1、7极对。
`sensor_profile.json`保存起步相位所需参数。`manifest.json`保留显式出力门，默认未开放常规机械闭环能力。

`stop_previous_image_trace.txt`属于前一镜像`79defb7e...`的独立STOP证据：15秒计划在约4.05秒被外部请求提前关断。该文件的镜像归属单独记录在`baseline.json`。

## 离线核对与重建

在`firmware/focd_mini`目录运行，ARM工具、CMake和Ninja须在PATH中：

```powershell
python -B tools/verify_motion_baseline.py
python -B tools/verify_motion_baseline.py --build
```

默认命令核对BIN大小、SHA256、188个源码文件及运行清单/起始相位配置。`--build`使用`MotionBaseline`预设重建，复用SRAM布局校验，并要求生成相同SHA256。已核对的工具链为Arm GNU 14.3.1（ST 14.3.1+st.2）。常规构建仍默认150 mA截止；此台架预设显式固定200 mA截止及交错采样参数。

## 已验收操作入口

在本目录运行，脚本复用仓库中唯一的工具实现：

```powershell
python -B ../../firmware/focd_mini/tools/continuous_trial.py
python -B ../../firmware/focd_mini/tools/continuous_trial.py --drive --ma 150 --ehz 2 -2 --duration-ms 10000
```

第一条为离线检查。实板起停由项目主会话统一执行。单一ST-LINK工作进程可通过`--stop-file <fresh-path>`在运行中接收STOP请求；控制端保留100 ms租约和每帧停止门。

## 维护约束

当前任务固定此BIN作为可回退实板基线。后续整理须通过源码校验和重建哈希检查；新控制参数或行为单独建立任务与验收记录。速度/位置闭环、音乐和负载能力继续按各自阶段记录。
