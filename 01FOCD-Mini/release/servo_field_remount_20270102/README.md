# FOCD-Mini · 磁环重装后的 3S 正反转基线

本包仅适用 2027-01-02 重装磁环的空载台架。2804 电机，正向 MT6701，7 极对，零位 14,649。与[原 K 版](../servo_field_3s_20261231/)分开保留。更换安装后必须重新标定。

固件取自 [55041ac](https://github.com/troywjz/FOCD/tree/55041ac137dab0af5e9aa2820a79d77f8ecdc323/01FOCD-Mini/firmware/focd_mini)，使用 Arm GNU 14.3.1+st.2、MotionServoField 和 `FOCD_SERVO_REMOUNT=ON`。完整仓库内在此目录执行离线核对，追加 `--build` 可从固定提交重新构建并比对二进制。

```powershell
python -B ../../firmware/focd_mini/tools/verify_servo_baseline.py --remount
```

[操作与 STOP](../../docs/motion_control.md#磁环重装后的正反转) · [标定及验收](../../docs/evidence/field_remount_20270102.json)

三组 ±2 电 Hz、125 mA 双向各 10 秒和三次主动 STOP 均确认高阻。现场确认平顺。仅验收本次安装下的同步电角运行，未验证带载、2S、力反馈或旋转演奏。
