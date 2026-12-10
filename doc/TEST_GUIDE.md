# R00 VS Code 版台架测试

适用于 STM32C552CET6 控制板和 RobStride 00。按顺序完成停机读角、VS Code 状态检查和低速试转。首次试转前固定台架，确认机构有活动余量，并确保能立即停机或切断驱动电源。

## 1. 停机读角

板上已烧录本工程固件时，可以直接打开 VOFA+。本台架用 **COM11、115200、8N1、JustFloat**，其他台架选实际连接的调试串口。固件默认使用 profile 11。

| 通道 | 停机检查 |
| --- | --- |
| I1 | U600 电角度，范围 0～360°。若机构允许轻转，观察角度随转动变化并在 0° 和 360° 之间回绕。 |
| I3 | U600 采样有效标志，应为 `1`。 |
| I4 | FOC 对齐标志，已有有效标定时应为 `1`。 |

采样无效或 FOC 对齐状态异常时，保持停机并记录读数。

## 2. VS Code 状态检查

1. 在 VS Code 打开 `R00_VSCode` 工程目录，按 [README](../README.md) 配置 ST-LINK 工具。在 **运行和调试** 中选择 **R00: Flash and debug (ST-LINK)**。
2. 保持电机停机，按 `F5` 构建并下载。调试器在 `main` 停下后，再按 `F5` 继续，等待固件初始化完成。[ST 官方调试文档](https://dev.st.com/stm32cube-docs/stm32cubeide-vscode/latest/en/docs/markup/development/debug.html)
3. 在 **Live Watch** 添加下列字段。电机运行期间可继续观察这些字段，暂停和断点操作留到停机后。

| 表达式 | 停机时预期 |
| --- | --- |
| `gUserApp[0].state` | `APP_STATE_IDLE`（0） |
| `gUserApp[0].EnableRun` | `0` |
| `gUserApp[0].currentFaults` | `0` |
| `gUserApp[0].occurredFaults` | `0` |
| `gUserApp[0].busVoltage_V` | 与实际母线电压相符，本台架读到约 47 V |
| `gUserApp[0].rotorReady` | `1` |
| `EncAlignCtrl_M1.EncAligned` | `1` |

## 3. CAN 低速试转

需要 R00 CAN 调试台和配套 USB‑CAN 适配器。用适配器对应的 COM 口连接，选择板上的实际 CAN 节点。

1. 确认节点在线、处于停机状态，且 **FOC 对齐和关节零点均有效**。有一项无效时先保持停机。
2. 切到**转速模式**，将**使能限流**设为 **0.20 A**，点击**零转速使能**。确认固件进入 `RUN` 且电机静止。
3. 填入 **+5 rpm**（转子转速），点击**应用转速给定**，观察约 1～2 秒。看转速反馈是否同向，以及 `gDrive101Diag.durationCount` 是否保持为 `0`。
4. 点击**停机**，或在调试台窗口按 `Esc`。确认回到 `APP_STATE_IDLE`，PWM 已关闭，实时故障和锁存故障均为 `0`。

出现抖动、异响、方向异常或故障时立即停机，并在确认故障或复位前记录 `gUserApp[0].occurredFaults`。界面停机未生效时，切断驱动电源。

## 本次台架记录

2026-12-09，GCC 版固件经 ST-LINK 烧录并通过回读校验，编码器标定数据保留。复位后母线 47 V、状态 IDLE、PWM 关闭，实时和锁存故障均为 0。COM11 采到 334 帧完整数据，U600 有效标志和 FOC 对齐标志每帧均为 1。本次记录覆盖停机启动，低速试转待实测。
