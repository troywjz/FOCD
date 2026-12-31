# FOCD-Mini 3S 全圈机械速度基线

冻结标签 `mini_servo_full_turn_20261231`。源码 [cf4406f](https://github.com/troywjz/FOCD/tree/cf4406f126755e8a9b8044db15158904724822c4/01FOCD-Mini/firmware/focd_mini)，Arm GNU 14.3.1+st.2，Release 预设 `MotionServoRipple`。固件 45,960 B，SRAM 15,784 B，SHA-256 为 `30af855cf827dde8d4cac35f81a7e85949c47bd7cd771ae595cc1e305f4a92c7`。

## 验收范围

本台架 3S、2804 空载、7 极对，机械速度指令 ±1,500 计数/秒（±5.49 rpm），每段 14 秒。六段均超过一圈，剔除首 400 ms 后转速拟合误差 2.09%～3.20%。1,224 个有效快照中，段内相邻位置均沿目标方向推进。快照间的瞬时运动、负载、不同装配和 2S 伺服另行评估。提前 STOP 另测，发起至主机读回约 1.33 秒，含计划的 1.3 秒运行时间。

- [六段结果和参数](acceptance.json)包含各段采样速度峰值、反向位移、停滞、故障、高阻和时序。前四段见[原始快照](../../docs/evidence/full_turn_3s_20261231.csv)，最后两段见[现场观察快照](observation.csv)。操作者确认两次观察的转动非常平顺。
- 第六段反向帧主体峰值 2,884 周期，超过 2,880 周期目标 4 周期，未触发固件保护。此基线固定运动效果，保留该时序未通过记录。六段栈余量均为 404 B。
- 原 2S、3S 电角正反转和演奏固件继续使用各自的入口。板上实际固件可能不同，使用前核实镜像。

## 复现

在 `01FOCD-Mini/firmware/focd_mini` 运行离线检查。使用完整 Git 历史，并把 CMake、Ninja、ARM GNU 工具加入 PATH。

```powershell
python -B tools/verify_servo_baseline.py
python -B tools/verify_servo_baseline.py --build
```

`--build` 只编译固定提交的独立副本。追加 `--profile` 和本机安装记录路径可校验 120 字节安装参数的摘要。实测安装记录只留在本地，公开清单保持未标定。不同装配须重新标定。

恢复台架版本时从冻结标签另建工作树，使用此目录的 BIN、清单和符号表，以及标签内的 `tools/servo_trial.py`。在本目录执行以下离线命令，安装记录由台架提供。

```powershell
$tools = '../../firmware/focd_mini/tools'
python -B "$tools/verify_servo_baseline.py" --profile ./launch.json
python -B "$tools/servo_trial.py" launch.json velocity 1500 --duration-ms 14000
python -B "$tools/servo_trial.py" launch.json velocity -1500 --duration-ms 14000
```

实板出力需明确授权、固定空载、断开 ST-LINK 3.3 V 供电线，按[台架说明](../../docs/motion_control.md#台架复核)逐段复位、校验并加 `--drive`。运行中向工作目录写入 `stop.request` 请求停止。每次结束核实高阻。不得用演奏或电角模式的参数替代本机安装记录。
