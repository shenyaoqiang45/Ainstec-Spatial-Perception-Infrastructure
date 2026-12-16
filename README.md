# Ainstec Spatial Perception Infrastructure

从零搭建的空间感知 SDK。P0 提供统一的 SpatialFrame、会话、Mock、`.acam` 回放和可选真机适配；P1 场景几何与局部地图只定义接口，调用返回 `UNSUPPORTED`；P2 提供 MCP 与 ROS 2 适配。

核心不依赖 ROS、MCP 或厂商 SDK。默认验证只使用 Mock 和回放，不会打开相机、改曝光或启动激光。

## 构建

需要 CMake、C++17 和带 pybind11 的 Python。本机可用：

```powershell
cmd /c "call `"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat`" && cmake -S . -B build -DPython_EXECUTABLE=F:/ProgramData/miniconda3/envs/ainstec_ros/python.exe && cmake --build build --config Release"
```

厂商 SDK 若位于 `C:/3DCameraViewer/CamSDK/CamSDK_CPP`，会编译可选 LIVE 适配器。没有该 SDK 时仍可构建 Mock 与回放。

## 使用

```cpp
auto session = ainstec::spatial::open_session({ainstec::spatial::SourceKind::MOCK, "fixture-a"});
session.value().start({"depth-only", ainstec::spatial::Mode::MANUAL, std::nullopt});
auto frame = session.value().capture(1000);
```

```powershell
$env:PYTHONPATH = "build/python"
python examples/capture.py
python python/mcp_server.py
rem ROS 2 需要先激活 ainstec_ros 环境
python ros2/spatial_node.py --kind MOCK --locator rgbd --profile visual
```

单位为米和弧度。深度是光学坐标系的 +Z，不是欧氏距离。`frame_id` 是坐标系。查询一帧不会再次取图。

## 边界

- `get_scene_geometry`、`get_planes`、`get_obstacles`、`get_free_space`、`create_local_map` 目前只返回 `UNSUPPORTED`。
- LIVE 适配器会打开指定序列号的相机并设置软件触发。测试不会调用它。
- 旧 `.acam` v1 按毫米读入，在适配器边界转换为米。缺少的标定、时间映射和外参保持未知。
- 厂商头文件未暴露 IMU 接口，LIVE 源的 IMU 能力记为 `CAPABILITY_UNKNOWN`。
