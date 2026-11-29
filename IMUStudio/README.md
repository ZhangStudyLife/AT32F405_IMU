# IMUStudio · C++

AT32F405 / LSM6DSV16X 串口上位机。Windows 10/11 x64 双击 `IMUStudio.exe` 即可运行。EXE 内置 SQLite、板体模型和图标。

## 使用

- 串口默认 2 Mbps、8N1。连接后查询状态与诊断。配置先写入 RAM，确认后可显式保存到 Flash。
- 实时页同时显示波形和三维姿态。波形页点击图例切换通道，滚轮缩放时间，Ctrl + 滚轮缩放纵轴，拖动平移。三维视图支持拖动和滚轮。
- 标定与诊断页可采集姿态、查询参数和查看阶段计时。字段和命令使用 AT32 串口协议 v1。
- 日志页兼容旧版 SQLite `.imulog`，可限时段导出数据和事件 CSV。回放打开后，在实时或波形页查看数据。
- 启动时自动检查更新，也可点击右上角手动检查。找到新版时可下载，SHA-256 校验成功后点击“重启更新”。EXE 需要放在当前用户可写的目录。手动下载的文件名包含发布版本号；应用内更新会替换当前运行的 EXE，保留原路径和文件名。1.0.5 额外提供旧更新器识别的同内容附件 `IMUStudio.exe`。

## 构建

在本目录执行。需要 CMake 3.24+ 和 Windows x64 工具链。首次配置会下载并校验构建依赖。

**MinGW-w64 + Ninja**

```powershell
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
```

如果 MSYS2 的 CMake 首次下载时找不到 CA 证书，可在配置命令末尾加 `"-DCMAKE_TLS_CAINFO=C:/Program Files/Git/mingw64/etc/ssl/certs/ca-bundle.crt"`，使用 Git for Windows 自带的证书包。

**Visual Studio 2022**

安装 C++ 工作负载和 Windows SDK 后使用。

```powershell
cmake -S . -B build -G 'Visual Studio 17 2022' -A x64
```

配置后，编译、测试并打包单文件。

```powershell
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
cmake --install build --config Release --prefix dist
```

产物为 `dist/IMUStudio.exe`。

## GitHub 发布

仓库的 IMUStudio 工作流在源码变更时构建、测试和上传单个 EXE。发布时将 `CMakeLists.txt` 中的版本与 Git 标签保持一致，例如版本 `1.0.1` 对应 `imustudio-v1.0.1`。将该标签推送到 GitHub 后，工作流通过测试并核对 EXE 版本，再创建 Release。

更新器查询 `ZhangStudyLife/AT32F405_IMU` 的正式 IMUStudio Release，选择比当前版本新的 `IMUStudio-v<版本号>.exe`，并使用 GitHub 提供的资源摘要校验。CI 从所在仓库写入更新地址，本地可用 `-DIMUSTUDIO_REPOSITORY=owner/repo` 指定公开仓库。

板体网格 `assets/board.bin` 包含从 AT32F405_IMU.SLDPRT 导出的 652 个三角形，沿用传感器坐标。SQLite 为公有领域，nlohmann/json 的 MIT 许可嵌入 EXE 并附在 `assets/JSON-LICENSE.txt`。
