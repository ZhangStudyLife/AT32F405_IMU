# 开发与提交

## 改动范围

固件代码在 `software/`，上位机在 `IMUStudio/`。提交保留可独立验证的一项改动，标题说明模块和行为。修改串口字段或升级包格式时，同一 PR 更新收发两端、协议文档和对应测试。涉及 Flash 布局时，核对 Bootloader、两个镜像区、元数据页和最后的标定参数页。

C 固件沿用 C99，桌面端使用 C++20。第一方 C/C++ 使用 clang-format 21.1.8，四空格缩进、120 列，不调整 include 顺序。CI 只检查本次修改的行。`software/vendor/` 保留上游格式。提交源码和随库器件包即可，本地构建输出、串口日志和 KiCad 编辑历史留在本机。

在仓库根目录执行以下命令可格式化已加入 Git 的改动。工具报告修改文件后，检查差异并重新暂存。

```sh
python -m pip install clang-format==21.1.8
git-clang-format --extensions c,h,cpp,hpp HEAD -- IMUStudio/src IMUStudio/tests software ':!software/vendor'
```

## 提交前验证

- **固件**。Ubuntu 24.04 安装 `gcc-arm-none-eabi` 和 `libnewlib-arm-none-eabi` 后运行 `python3 software/build_gcc.py`。脚本从 Keil 工程读取应用源文件、向量表和分区，输出到 `build/firmware-gcc/`。本机 Keil 构建使用 `python software/build_ota.py`，输出到 `software/objects/`。两种编译器共用升级包格式，镜像内容和 CRC 随工具链变化。
- **解算与温控**。在仓库根目录运行下方命令。解算测试覆盖恒速慢转、水平加速脉冲和陀螺超量程恢复；温控测试使用模拟 PWM。
- **上位机与升级链路**。按 [IMUStudio 构建说明](IMUStudio/README.md) 执行 CTest。Windows CI 另外将 Linux 任务生成的真实 `.imu` 传给 `imustudio_firmware_test.exe`，在模拟 Flash 上覆盖断连、页内掉电、重新上电、暂存区复制和 CRC 校验。
- **上板记录**。涉及启动、Flash、串口时序或解算性能的改动，在 PR 写明已测的板卡、工具链、CRC 及现象。动态姿态测试记录动作、采样率和比较基准，便于复测。

```sh
cc -std=c99 -Wall -Wextra -Werror software/tilt.c software/tests/tilt_test.c -lm -o /tmp/imu-tilt
/tmp/imu-tilt
cc -std=c99 -Wall -Wextra -Werror software/heater.c software/tests/heater_test.c -lm -o /tmp/imu-heater
/tmp/imu-heater
```

## CI 与发布

Push、PR 和手动运行均执行增量格式检查、ARM 交叉编译、固件主机测试、Windows Release 构建和 OTA 集成测试。CodeQL 分析 Windows 构建包含的 C/C++，包括上位机和 Bootloader 协议引擎。Dependabot 每周检查 Actions 依赖。

普通提交的产物在 Actions 的 Artifacts。发布 IMUStudio 时，标签 `imustudio-v<版本号>` 必须匹配 EXE 的产品版本。检查通过后，发布任务把 Windows EXE、同次构建的固件和固件 SHA-256 清单附到 GitHub Release。
