# AT32F405 IMU

AT32F405KBU7-4 与 LSM6DSV16X 六轴 IMU。仓库包含 KiCad 硬件、板载姿态解算、支持断点续传的串口 Bootloader 和 Windows x64 上位机 IMUStudio。

- [固件构建、Keil 首次烧录与 CH340 升级](software/README.md)
- [UART 协议与参数](software/UART协议.md)
- [IMUStudio 使用和构建](IMUStudio/README.md)
- [开发规范和提交前验证](CONTRIBUTING.md)

打开一次成功的 [GitHub Actions 构建](https://github.com/ZhangStudyLife/AT32F405_IMU/actions/workflows/imustudio.yml)，可在 **Artifacts** 下载 `IMUStudio-Windows-x64` 和 `AT32F405-IMU-firmware-GCC`。固件压缩包包含两个首次安装用的 HEX、串口升级用的 `.imu` 和 SHA-256 清单。已安装串口 Bootloader 的板子，直接在 IMUStudio 里选择 `.imu`。
