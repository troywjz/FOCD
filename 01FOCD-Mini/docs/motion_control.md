# 运动控制与固定台架基线

## 已验收版本

[continuous_rotation_20261228](../release/continuous_rotation_20261228/README.md)固定49,856字节BIN，SHA256 `831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7`。

实测参数为150 mA电流矢量、±2电Hz。最新四段各10秒全部完成，9次孤立残差进入中性输出，零故障，body最大3208/3300周期；用户确认连续且平顺程度可接受。每次结束高阻，最终软件复位默认off。台架每相即时截止显式为200 mA，常规构建仍默认150 mA。

[原始轨迹与标定](logic_power_progress.md)按镜像记录。外部STOP专项来自前一镜像`79defb7e…`，15秒计划约4.05秒提前结束；4.05秒为运行时长。最新镜像的正常停止、中性事件和最终关断另有完整轨迹。

## 2S/3S适配候选版

准备阶段根据实测母线选择保护档位并锁存，驱动配置在供电准入之后执行。运行中持续检查已锁存的上下限，越界立即关断并锁错；复位后才能重新识别。位置、速度、电流沿用同一套控制链，SVPWM按实时母线电压换算占空比，无需切换控制算法或增益。

| 档位 | 准备准入及运行保护窗口 |
|---|---|
| 2S | 6900–8500 mV，含端点 |
| 3S | 10350–12800 mV，含端点 |
| 无电池、窗口间隙及其余电压 | 拒绝准备，保持关断 |

参数集中在`Core/Inc/motion_supply_config.h`；安装配置还能收窄窗口。3S运行中跌到2S区间会关断，档位保持3S。自动识别依据正常电压区间；深度亏电3S与正常2S存在电压重叠，电池BMS负责单节保护。软件总包络为13000 mV，实际运行仍受锁存窗口限制。

构建候选版：在`firmware/focd_mini`执行`cmake --preset MotionAdaptive`和`cmake --build --preset MotionAdaptive`。该预设沿用已验收台架的显式200 mA每相截止、400 mV矢量上限和交错控制节拍；常规构建默认150 mA截止。候选BIN为50,160字节，SHA256 `7c7305a201013162a93dd927b5a2a5d94aa86330e2ff48e2ce9f54b76fe14ee4`。

无电池实板已完成烧录校验、ADC专用供电检查和最终复位：测得2527 mV，档位未识别，供电准入拒绝，控制帧0，三相比较值0，PWM/MOE关闭。该检查采用`tools/check_motion_power.py --manifest <匹配镜像的manifest.json> --connect --expect-no-battery`，仅采样ADC，不启动驱动准备。检查须由唯一台架会话执行。[结构化证据](evidence/multivoltage_logic_20261228.json)保留测量与镜像信息。

主机模型覆盖7.4、8.4、11.1、12.6 V下的电流/速度/位置级联以及运行中母线变化。下一阶段带电验收需分别核对2S/3S实际正反转、STOP、每帧时限和机械闭环；本轮保持无电池。接电池前先断开ST-LINK的3.3 V供电线，保留SWD和共地。

[可编辑图](motion_control.drawio)新增“Supply latch”页。旧旋转BIN、配置和恢复入口保持在固定release目录。

## 模块与实时流程

| 模块 | 职责 |
|---|---|
| `motion_board` | 供电/驱动准备、两状态零点、ADC入口、总线快照和监督时钟 |
| `motion_runtime` | 每50微秒的采样、电流、角度、租约、时长及STOP处理 |
| `encoderless` | Mode6电流旋转参考、相位与幅值渐变，保留已对齐起始相位 |
| `mini_foc` / `mini_adc` | 定点换算、电流PI、圆形电压限幅、SVPWM数值 |
| `motion_pwm` / `motion_endpoint` | 显式准入、实时引脚/时限检查、PWM写入及高阻停止 |
| `motion_console` / `continuous_trial` | 单一ST-LINK工作进程、快照、心跳与运行中STOP请求 |

ADC与电流/STOP保护为20 kHz，SSI和电流FOC交错为10 kHz。编码器用于当前路径的起始相位设置和机械观测；7极对、方向+1、零位398来自往返13点实测。当前基线由受控旋转磁场驱动。

MOL3先完成高阻和中性PWM两轮采集，各有独立检查，再发布工作零点。六方向probe确定UVW相序和正极性。旋转前按当前角度设置起步相位，随后执行电流、频率渐变和定时运动。生命周期与数据流见[可编辑图](motion_control.drawio)。

## 停止与保护

- 默认boot不自动起转，实际出力要求显式`--drive`及固件准备准入。
- STOP在每个50微秒控制帧检查；失联100 ms租约、命令时长和错误锁存继续生效。
- 每相过流、母线范围、nFAULT/硬件break及截止保护保持。孤立残差首帧中性、连续超限关断；中性输出使用固定字段赋值。
- 主循环核对母线DMA完成来源，先发布32位raw/mV快照，再发布转换起始时间；快环检查DMA错误、2 ms新鲜度和范围。
- 活跃采样入口扩展TIM2溢出；独立CC1为200微秒截止。停采样恢复溢出IRQ，保持关断状态时的监督时钟。
- PWM保留动态预装载时限及3300周期整帧截止。正常停止进入高阻，故障保持关断；恢复由新的显式准备流程开始。

## 核对与操作

在`firmware/focd_mini`运行：

```powershell
python -B tools/verify_motion_baseline.py
python -B tools/verify_motion_baseline.py --build
```

默认命令从固定Git提交核对188个基线源码文件、运行配置和冻结BIN；`--build`导出固定提交并重建，检查相同SHA256与SRAM布局。候选源码独立演进，`--working-tree`可额外要求当前工作区与旧源码逐字匹配。实板命令入口和原始数值见[基线README](../release/continuous_rotation_20261228/README.md)。主会话统一管理构建、烧录、测试与Git操作。

常规电流/速度/位置接口及音乐模块保留在源码与各自回归中；[软件计划](software-plan.md)管理其后续验收。[诊断历史图](archive/motion_diagnostics.drawio)和[历史日志](archive/bringup_log_20261228.md)提供此前问题的来源。
