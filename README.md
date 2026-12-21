# Ainstec Spatial Perception Infrastructure

从零搭建的空间感知 SDK。P0 提供统一的 SpatialFrame、会话、Mock、`.acam` 回放和可选真机适配；P1 提供场景几何与有界三态局部地图；P2 提供 MCP 与 ROS 2 适配，统一只读空间查询。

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
rem MCP: spatial_get_depth 返回深度图/RGBD（见下方 MCP 一节）
rem ROS 2 需要先激活 ainstec_ros 环境
python ros2/spatial_node.py --kind MOCK --locator rgbd --profile visual
```

单位为米和弧度。深度是光学坐标系的 +Z，不是欧氏距离。`frame_id` 是坐标系。查询一帧不会再次取图。

## 验收状态（离线）

- P0：Mock / 回放下跨来源身份、单位、时间、标定一致性由 `test_spatial` 覆盖。**实机可靠性验收未完成**（默认验证不打开相机）。
- P1：`get_free_space` / `LocalMap` 共享观测判定；无效深度不判空；缺变换拒绝融合；§7.3 向量可复核；平面法向/offset/`residual_rms_m` 可用 `fixture-plane` / `fixture-plane-noisy` 复核。
- P2：MCP 与 ROS 2（`spatial/query_*` Trigger 服务）提供同一套只读空间查询；移走适配后核心 C++ 测试仍通过。


## MCP（GPT / Grok）

只读 MCP stdio 服务：`python/mcp_server.py`。默认只用 Mock / 回放，不会打开真机。

接入示例（Cursor / Claude Desktop 等 MCP 客户端；Grok 与 GPT 作为 MCP 客户端时同理）：

```json
{
  "mcpServers": {
    "ainstec-spatial": {
      "command": "python",
      "args": ["python/mcp_server.py"],
      "env": { "PYTHONPATH": "build/python" }
    }
  }
}
```

常用工具：

| 工具 | 作用 |
| --- | --- |
| `spatial_open` / `spatial_start` | 打开 Mock/回放/LIVE 会话并启动 profile |
| `spatial_capture` / `spatial_latest` | 只返回帧摘要（含 depth/rgb 形状与对齐字段，不含像素） |
| **`spatial_get_depth`** | **按相机能力分支：相机有 RGB 则返回 RGBD（深度已 SDK 对齐到 RGB 时原样返回，仍在 IR 网格时重投影到 RGB）；无 RGB 则返回对齐到 mono/IR 的深度图** |
| `spatial_scene_geometry` 等 | P1 只读几何 / 自由空间 / 局部地图 |

分支依据是**相机是否具备 RGB 能力**（capabilities），不是当前 profile 是否启用了 RGB。有 RGB 且已是 `TO_RGB` 时直接返回 RGBD；若深度是 IR/mono 对齐，则用点云或深度+内参，加上深度→RGB 外参，重投影到 RGB 网格后再返回 RGBD（`alignment.basis=reproject_to_rgb`）。缺少标定/点云时才 `isError` 并写明缺什么。无 RGB 相机返回 mono 深度。对齐依据是 SDK 枚举或实际重投影，不是宽高相同。

Ainstec RGBD 规则（LIVE）：rgbStatus == 0 表示有 RGB。有 RGB 时打开相机后显式设置 Algo_DepthMapType = 1（depthType = 1，纹理/RGB 对齐），每次采集后回读 Algo_DepthMapType 以确定深度尺寸和对齐。depthType = 1 时 depthmap 尺寸为 textureWidth × textureHeight，每个值就是该 RGB 像素在 RGB 坐标系下的 Z，原样返回，不做 IR→RGB 变换；alignment.z_frame = rgb、z_transformed = false，并附 alignment.rgb_intrinsics（fx, fy, cx, cy），可用 X = (u - cx) * Z / fx、Y = (v - cy) * Z / fy 还原 RGB 坐标系下的 X、Y。frameData.point3D 始终是 IR 网格（irWidth × irHeight × 3），即使深度已对齐到 RGB 也标记为 /depth 坐标系，不作为 RGB 网格点云使用。只有深度仍在 IR 网格（depthType = 2）时才走重投影兜底。标定文件 cameraParam.json 的 RGB 内参与 Get3DCameraIntrinsic 是否一致，留待后续验证。

`spatial_get_depth` 返回内容：

1. 文本元数据：`product`（`rgbd` 或 `depth_mono`）、宽高、`dtype`、单位米、无效值约定、`alignment`（坐标系 / 参考图像尺寸 / 是否对齐到 RGB）
2. 有 RGB 时：RGB PNG
3. 深度可视化 8-bit PNG
4. 深度度量 16-bit PNG（`depth_m = pixel_u16 * 0.001`，`0` 表示无效）

Mock 验收（无相机）：

```bash
export AINSTEC_SPATIAL_PYTHON=$PWD/build/python
python -m pytest tests/test_mcp_depth.py -q
```

## 边界

- LIVE 适配器移植自 `libainstecmono` 已验证路径（`Open` → `TriggerMode=SoftTrigger`，每次 `Capture()` 一次软触发；`OutputSettings` 按 profile 重置；深度/点云毫米在边界转米；外参平移毫米转米）。`Session.stop` 不关设备，析构才 `Close`。测试默认不调用 LIVE，不会打开相机。
- 旧 `.acam` v1 按毫米读入，在适配器边界转换为米。缺少的标定、时间映射和外参保持未知。
- 厂商头文件未暴露 IMU 接口，LIVE 源的 IMU 能力记为 `CAPABILITY_UNKNOWN`。
- 不做 SLAM / 定位 / 场景重建 / 动态跟踪 / 运动规划；Robot / World 变换由外部提供。
- 性能与首发机型场景预算未定，不宣称时延或精度达标。
