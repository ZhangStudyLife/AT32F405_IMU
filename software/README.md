# AT32F405 IMU 固件

目标芯片为 AT32F405KBU7-4。构建使用 Windows 版 Keil MDK 5，已验证的工具版本为 µVision 5.42 和 Arm Compiler 6.23。

1. 首次使用时，双击仓库随附的 [ArteryTek 器件包 2.1.6](vendor/ArteryTek.AT32F402_405_DFP.2.1.6.pack)，按 Keil 提示安装。器件包包含本项目的系统文件、外设驱动、调试寄存器描述和 128 KiB Flash 下载算法。
2. 打开 [imu_readout.uvprojx](imu_readout.uvprojx)，选择 `AT32F405_IMU` 目标，执行 **Rebuild**。µVision 按选定芯片定位器件包，CMSIS 5.9.0 的 Cortex-M4 头文件随工程提供，支持离线构建。
3. 在仓库根目录执行 `python software/build_ota.py`，一次生成首次烧录的 HEX 和后续升级的 `.imu` 包。脚本使用同一 Keil 工程和仓库内的器件包，Keil 默认安装在 `C:/Keil`，其他路径由 `KEIL_ROOT` 指定。调试符号是 `objects/imu_readout.axf`。模块接线和命令见 [UART 协议](UART协议.md)。

GitHub Actions 另用 GNU Arm Embedded 自动编译固件，生成相同格式的 `.imu` 和 HEX。可在成功运行的 `AT32F405-IMU-firmware-GCC` 附件下载。Keil 与 GCC 各自产生独立的镜像 CRC，同一次断点续传请使用同一个文件。构建命令见[开发说明](../CONTRIBUTING.md)。

## 首次安装与串口升级

- **首次走完整串口安装流程**时，通过 SWD 按扇区擦除并烧录 `objects/AT32F405_IMU_bootloader.hex`。该文件使板子停在加载器等待串口，保留最后的参数页。接 CH340，打开 IMUStudio，选择 COM 口，点“串口升级”，选择 `objects/AT32F405_IMU.imu`。程序会分块传输、核对应用区 CRC，启动应用后再读回固件标识。
- **首次一次烧好**时，可通过 SWD 按扇区烧录 `objects/AT32F405_IMU_factory.hex`，它包含 Bootloader、应用和应用描述记录。两种方式都应关闭整片擦除，以保留 `0x0801FC00` 的标定和通信配置。Keil 常规目标生成的 `imu_readout.hex` 只包含应用区，不能用于首次安装。
- **后续升级**只需 CH340。加载器固定为 115200、8N1，应用继续使用保存的波特率。中断后重新选择同一升级包，未完成的 1 KiB 页会重传。下载期间旧应用保留；覆盖安装开始后，复位会继续复制已校验的暂存镜像。升级期间停止姿态输出和加热。
- IMUStudio 也可从命令行运行 `IMUStudio.exe --flash COM15 AT32F405_IMU.imu [baud]`，退出码 0 表示已从运行中的应用核对大小、CRC。PowerShell 脚本可用 `Start-Process -Wait -PassThru` 获取退出码。

## 姿态解算

使用实测采样间隔积分陀螺，在陀螺积分得到的参考系对加速度做二阶低通（时间常数 2 秒），再校正倾角。Flash 标定继续生效。连续静止时学习三轴剩余零偏，仅保存在 RAM；实际转动没有固定死区。启动时保持静止约 2 秒有助于取得初始零偏。原始陀螺任一轴达到 1930 °/s 后，待确认静止再用重力对齐横滚、俯仰，航向继续使用相对积分。

随库器件包取自 [ArteryTek 官方仓库](https://github.com/ArteryTek/Open-CMSIS-Pack/blob/main/ArteryTek.AT32F402_405_DFP.2.1.6.pack)。Arm 头文件取自 [CMSIS 5.9.0](https://github.com/ARM-software/CMSIS_5/tree/5.9.0/CMSIS/Core/Include)，许可见 [Apache 2.0](vendor/CMSIS/LICENSE.txt)。
