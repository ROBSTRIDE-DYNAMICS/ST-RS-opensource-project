# R00 固件 · VS Code 工程

适用于 RobStride 00 的 R00 控制板和 STM32C552CET6。本文件夹包含 R00 固件源码、驱动、MCSDK 和 Arm GNU 库，可以单独复制到另一台电脑。构建使用 Arm GCC、CMake 和 Ninja，无需安装 IAR。

## Windows 构建

1. 安装 VS Code 和 **STM32CubeIDE for Visual Studio Code** 扩展。通过扩展的 STM32Cube Bundles 安装 **GNU Tools for STM32**、**CMake**（3.24 或以上）和 **Ninja**。已经装好的工具也可以通过 `PATH` 使用。[ST 官方安装文档](https://dev.st.com/stm32cube-docs/stm32cubeide-vscode/latest/en/docs/markup/getting_started/installation.html)
2. 在 VS Code 选择 **文件 → 打开文件夹**，打开本文件夹 `R00_VSCode`。按 `Ctrl+Shift+B` 执行 **R00: Build firmware**。
3. 构建产物在 `build/debug` 下。

| 文件 | 用途 |
| --- | --- |
| `C552_R00.hex` | 用 STM32CubeProgrammer 烧录 |
| `C552_R00.elf` | ST-LINK 调试和加载符号 |
| `C552_R00.map` | 查看链接地址和内存占用 |

拷贝工程时可以省去 `build` 目录，首次构建会自动生成。

也可以从本文件夹运行同一个构建任务。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\build.ps1
```

## ST-LINK 调试

1. 从本文件夹运行 `cube bundle install --project` 安装工程锁定的 **GNU GDB for STM32**、**ST-LINK GDB server** 和 **STM32CubeProgrammer**。在 Pack Manager 安装 **STMicroelectronics::stm32c5xx_dfp**。连接 ST-LINK 的 SWD 接口，确认电机处于停机状态。
2. 查看板上已有固件时，在 **运行和调试** 中选择 **R00: Connect without flashing (ST-LINK)**，按 `F5`。该配置以 Hot Plug 方式连接并加载本地 ELF 符号。本地 `build/debug/C552_R00.elf` 需与板上固件匹配。在 Live Watch 添加 `gUserApp[0].state`、`gUserApp[0].EnableRun` 和 `gUserApp[0].currentFaults` 检查停机状态。
3. 需要更新固件时，选择 **R00: Flash and debug (ST-LINK)**，按 `F5`。此配置在构建后下载 ELF，在 `main` 停住。按继续可以运行到初始化完成。断点用于停机调试，电机运行时用 Live Watch 或串口波形观察状态。[ST 官方调试文档](https://dev.st.com/stm32cube-docs/stm32cubeide-vscode/latest/en/docs/markup/development/debug.html)

应用从 `0x08000000` 启动，`0x0807C000–0x0807FFFF` 的两个 Flash 页留给编码器对齐、关节零位和节点 ID。用 STM32CubeProgrammer 烧录 HEX 时，选择按文件地址擦除对应页，避免全片擦除覆盖这些记录。

## 台架测试

烧录后的停机读角、Live Watch 检查和 CAN 低速试转见 [台架测试指南](doc/TEST_GUIDE.md)。

客户仅使用上位机和配套 HEX 时，按 [客户快速上手](doc/CUSTOMER_QUICK_START.md) 连接、升级和操作。
