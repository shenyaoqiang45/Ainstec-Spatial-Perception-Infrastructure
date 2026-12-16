# Spatial API v1 技术规范

- **状态：** 1.0 评审草案，2026-12-16。本文中的签名、类型和示例均为目标接口，不是现有 SDK 的使用说明。
- **上位约束：** [产品愿景](../PRODUCT_VISION.md) §2、§4、§5、§7–9。
- **数据契约：** [SpatialFrame v1](SPATIAL_FRAME_V1.md)。`Id`、`Version`、`Instant`、`Plane`、`Calibration`、`RigidTransform`、`ImuSample` 等类型沿用该规范。
- **设计依据：** [现有架构、技术债与迁移顺序](ARCHITECTURE_ASSESSMENT.md)。

## 1. 核心调用模型

**先确定观测，再查询观测。** 获取一份 `SpatialFrame` 后，所有图像、点云、变换及单帧几何查询都针对这份不可变快照。不得在 getter 内触发相机、弹出另一帧、读取当前设备的新标定，或隐式更新地图。

- `Session` 负责输入源、能力协商、流生命周期和健康状态。每个 Session 只绑定一个来源。
- `Reader<T>` 是单个订阅者的独立有界队列，多个订阅者共享不可变载荷，不竞争同一次出队。
- `SpatialFrame` 支持只读查询。会话停止后，已取得的帧仍可用于离线计算。
- `LocalMap` 持有有限窗口的三态数据。只有显式 `integrate()` 推进地图；`get_spatial_map()` 只读取已提交版本。

**交付顺序：** P0 实现第 2–5 节的数据基础；P1 增加第 6–7 节的几何与地图；P2 将相同语义映射到 ROS 2 和 MCP。未交付的功能必须通过能力发现如实标明，不得用空集合或仿真真值冒充成功。

以下签名是与语言无关的逻辑接口，省略成功结果外层的 `Result<T>`。C++17 使用 `Result<T>` / `Result<void>` 表达预期失败；Python 成功直接返回对象，失败抛出带同一状态码的 `SpatialError`。核心不得依赖 ROS、MCP、模型、机器人类型或厂商 SDK。

## 2. 来源、能力与会话（P0）

### 2.1 发现与打开

```text
SourceRef = { kind: LIVE | MOCK | PLAYBACK, locator: string }
SourceInfo = { source: SourceRef, source_id: Id, display_name: string }

discover_sources(kind, timeout_ms: u32) -> SourceInfo[]
open_session(source: SourceRef, api_version: Version = {1,0}) -> Session
Session.get_capabilities() -> Capabilities
Session.start(config: StreamConfig) -> StreamInfo
Session.stop() -> void
Session.close() -> void
```

`discover_sources` 显式选择 `LIVE` 或 `MOCK`；成功但未发现目标返回空列表，发现流程失败返回错误。设备 `locator` 为发现结果提供的选择器；`PLAYBACK` 由调用方显式给出记录位置，无需发现。打开指定源失败不得回退到其他设备；Mock 或回放不得隐式连接真机。

`open_session` 成功后可查询实际能力，尚未开始采集。更换设备必须关闭旧会话并打开新会话。若适配器复用底层 Pipeline，必须使新会话与旧队列、旧缓存及迟到回调隔离。

### 2.2 能力与流协商

```text
Support = SUPPORTED | UNSUPPORTED | CAPABILITY_UNKNOWN
VisualStream = rgb | depth | points | ir | normals
StreamName = VisualStream | imu
PlaneSpec = { format: PlaneFormat, origin: NATIVE | DERIVED, shape?: u32[] }
Profile {
  profile_id: Id, streams: StreamName[], modes: (MANUAL | CONTINUOUS)[]
  planes: Map<VisualStream, PlaneSpec>
  depth_alignment?: NATIVE | TO_RGB | TO_IR
}
Capabilities {
  source_id: Id, api_version: Version, schema_version: Version, build_id: Id
  streams: { rgb: Support, depth: Support, points: Support,
             ir: Support, normals: Support, imu: Support }
  imu: { gyroscope: Support, accelerometer: Support,
         camera_time_sync: Support, camera_extrinsics: Support }
  features: { scene_geometry: Support, free_space: Support, local_map: Support }
  profiles: Profile[]
}
StreamConfig = { profile_id: Id, mode: MANUAL | CONTINUOUS, target_hz?: f64 }
StreamInfo = { source_id: Id, stream_epoch: Id, profile: Profile, mode: MANUAL | CONTINUOUS }
```

1. `streams` 说明来源能提供什么，`profiles` 说明允许同时开启什么，`SpatialFrame.streams` 表示一次观测实际收到什么。不能用其中之一替代另外两者。`features` 表示本 SDK 对该来源可提供的计算能力，不是传感器本身的物理属性。
2. 每个 Profile 至少启用一个视觉通道。`planes` 按启用的视觉通道逐项声明格式、原生或派生来源以及已知的固定形状；形状可变时以帧为准。启用深度时必须声明 `depth_alignment`。调用方按能力选择配置，不按名称或固定槽位猜测。
3. 实现必须提供无需 IMU 的视觉配置。无 RGB、无 IMU 是独立情形。支持 IMU 的来源还需描述角速度、加速度、同步与外参各自的可用性。
4. `MANUAL` 表示由调用方明确触发或逐条读取回放；`CONTINUOUS` 表示连续流，`target_hz` 若给出必须有限且大于零，只是请求频率。手动模式不得携带频率。无法接受配置时必须拒绝，不得悄悄删流或切换模式。
5. 协商不支持的能力返回 `UNSUPPORTED`，无法判定时返回 `CAPABILITY_UNKNOWN`。无效的配置标识或矛盾参数返回 `INVALID_ARGUMENT`。失败不得留下半启动会话。以成功返回的 `StreamInfo` 为实际配置。

### 2.3 生命周期与并发

- 正常路径为 `OPEN → RUNNING → STOPPED → CLOSED`。`OPEN` 或 `STOPPED` 可 `start()`，每次成功分配新的 `stream_epoch`，清空最新帧、历史窗口和读者关联。运行中再次 `start()` 返回 `INVALID_STATE`；变更配置先停止再启动。
- 文件读尽进入 `ENDED`。按序读完已入队数据后返回 `END_OF_STREAM`，不得用超时替代。v1 从头回放通过重新打开源完成。失去设备且无法继续时进入 `FAILED`，等待者收到 `DISCONNECTED` 或具体失败；恢复须重新打开。
- `stop()` 终止本次生产，取消未完成等待并使读者失效；`close()` 包含停止且释放源。重复停止、关闭幂等；`CLOSED` 不可重启。旧读者不得转接到新会话。
- 允许不同 Reader 并发读取、多个线程并发查询一帧。单个 Reader 只允许一个未完成的 `next()`；一次只允许一个手动采集请求。冲突返回 `BUSY`。生命周期变更与地图更新必须串行提交，不得向读者暴露半完成状态。

## 3. 采集、订阅、IMU 与健康（P0）

```text
Session.capture(timeout_ms: u32) -> SpatialFrame
Session.get_latest_frame(max_age_ms?: u32) -> SpatialFrame
Session.subscribe_frames(capacity: u32 = 2) -> Reader<SpatialFrame>
Session.subscribe_imu(capacity: u32) -> Reader<ImuSample>
Session.get_imu_samples(begin: Instant, end: Instant, max_error_ns: u64) -> ImuSample[]
Reader<T>.next(timeout_ms: u32) -> Delivery<T>
Reader<T>.close() -> void
Delivery<T> = { item: T, dropped_before: u64 }
Session.get_health() -> Health
```

### 3.1 触发、最新帧和下一帧

创建订阅、触发采集和查询缓存要求 `RUNNING`。对于 `OPEN`、`STOPPED`、`CLOSED` 返回 `INVALID_STATE`；`ENDED` 返回 `END_OF_STREAM`；`FAILED` 返回导致失败的状态。已建立读者的排空与取消规则见第 2.3 节。这些限制不影响已取得的帧和地图快照。

- `capture()` 仅用于运行中的 `MANUAL`，一次调用对应一次新观测或下一条回放记录。返回的必须是该请求对应的帧，而非“触发已排队”。成功时更新最新帧并向订阅者分发同一快照。超时后的迟到结果不得充当下一请求的响应；底层无法关联时，必须丢弃迟到结果或结束该会话。
- `get_latest_frame()` 读取当前会话最后一次成功发布的快照，不触发、不出队、不等待。尚无快照返回 `NOT_READY`。给出 `max_age_ms` 时，以主机单调时钟减去 `time.received`；超过上限返回 `STALE_FRAME`。此年龄不是曝光到现在的总延迟，也不是录像的原始拍摄年龄。
- 订阅从成功订阅后的新数据开始。容量必须大于零，队满丢最旧的数据项。`dropped_before` 是本读者自上次成功交付以来、首次交付则自订阅以来丢弃的数据项数。慢读者不得阻塞采集或改变其他读者的队列。
- `next()` 取本读者下一项；超时为 0 时只检查一次。`capture()` 的超时必须大于零。等待使用单调时钟；确定的采集失败、停机、断流或 EOF 必须唤醒等待者并返回对应状态。连续模式失败事件不得静默丢弃为普通超时。
- 同一订阅内按会话序号递增交付。`Reader.close()` 仅取消该订阅。`stop()` 或 `close()` 时未完成的等待返回 `CANCELLED`；之后继续使用失效读者返回 `INVALID_STATE`。不得以缓存成功掩盖终止状态。

### 3.2 IMU 的独立流与窗口

`subscribe_imu()` 交付原始带时钟域的 IMU 样本，不要求与视觉等频。`get_imu_samples()` 只读取当前会话保留的历史，不触发新采集。

1. 先检查 IMU 能力与启用状态：分别返回 `UNSUPPORTED`、`CAPABILITY_UNKNOWN` 或 `STREAM_DISABLED`。不影响视觉流。
2. `begin`、`end` 必须同域且 `begin < end`。按样本采集时间或已映射的时间选择 `[begin,end)`，以时间、`imu_sequence` 排序。跨域无有效映射、映射误差上界超过 `max_error_ns`，或仅有无误差保证的主机估计时间时，返回 `UNSYNCHRONIZED`，不以主机到达顺序配对。
3. 已完全覆盖且没有样本的时间窗返回成功空列表。右端尚未覆盖返回 `NOT_READY`；左端已被淘汰或窗口有已知丢失返回 `HISTORY_LOST`，不得伪装成完整窗口。
4. 查询 IMU 原始量不要求相机外参；将 IMU 数据表达在相机坐标系必须有有效外参。该接口不推算机器人的位姿、线速度或轨迹。

### 3.3 运行健康

```text
Health {
  state: OPEN | RUNNING | STOPPED | ENDED | FAILED | CLOSED
  source_id: Id, stream_epoch: Id | null
  published_frames: u64, capture_failures: u64, empty_frames: u64
  source_drops: u64 | null, reader_drops: u64
  last_success: Instant | null, last_error: Error | null
}
```

计数以本次 `stream_epoch` 为界，启动时归零，停止后保留到下一次启动。`published_frames` 按快照计，不按订阅者计；`capture_failures` 不含空帧、普通空闲超时和正常 EOF；`empty_frames` 单列。`source_drops` 不能测量时为 `null`，`reader_drops` 按各读者丢弃项累计，不是硬件掉帧数。`last_success` 为最后成功视觉帧的接收时刻。健康查询不采集、不清空错误记录。

## 4. 数据与坐标查询（P0）

```text
SpatialFrame.get_rgb() -> Plane
SpatialFrame.get_depth() -> Plane
SpatialFrame.get_pointcloud() -> Plane
SpatialFrame.get_ir() -> Plane
SpatialFrame.get_normals() -> Plane
SpatialFrame.get_calibration() -> Calibration
SpatialFrame.get_coordinate_transform(from_frame: Id, to_frame: Id,
                                      context?: TransformContext) -> RigidTransform

TransformContext {
  context_id: Id
  edges: { transform: RigidTransform, validity: STATIC | {begin: Instant, end: Instant} }[]
  max_error_ns: u64
}
```

### 4.1 原数据

五个 getter 对应 `rgb`、`depth`、`points`、`ir`、`normals`。槽位为 `PRESENT` 时返回该帧的只读平面，保留其掩码、置信度和坐标系；否则以槽位状态为错误码。`get_pointcloud()` 不隐式启动深度采集或把未启用点云伪装成已到达。适配器如提供计算生成的点云，必须在协商配置时声明并使用同一帧标定。

缺标定时 `get_calibration()` 返回 `CALIBRATION_UNAVAILABLE`；这不阻止读取结构完整的图像。深度全部无效时仍允许读取诊断数据，空间计算另行检查有效性。

### 4.2 坐标查询

`get_coordinate_transform(A,B)` 返回 `T_B_from_A`，单位米；矩阵布局、乘法方向见 [SpatialFrame v1](SPATIAL_FRAME_V1.md) 第 5 节。只允许使用帧内标定和本次显式传入的只读 `TransformContext`，不得隐式读取最新 ROS TF 或估计运动。

- 无 `context` 时仅能使用设备内已知关系。同一个已知坐标系到自身返回单位矩阵。缺少外部路径或变换过期返回 `TRANSFORM_UNAVAILABLE`；缺失必要的设备标定返回 `CALIBRATION_UNAVAILABLE`。
- `STATIC` 用于明确固定的关系。动态边对 `[begin,end)` 有效；必须按帧的观测时间求值，不能选最近的过期样本。不同域或 `HOST_ESTIMATE` 需有合格时间映射，误差上界不得超过 `max_error_ns`，且整个误差区间须在变换有效期内。时间无法可靠比较时返回 `UNSYNCHRONIZED`。
- 上下文内容改变必须更换 `context_id`。允许求逆与路径复合；非法矩阵、互相矛盾的路径或同名坐标冲突返回 `INVALID_ARGUMENT`。不得以单位矩阵替代缺失变换。

## 5. 统一结果与状态码

```text
Error = { code: Status, message: string, source_id?: Id,
          stream_epoch?: Id, snapshot_id?: Id, backend_code?: string }
Result<T> = { code: OK, value: T } | { code: Status, error: Error }
```

失败分支中 `Status` 不含 `OK`，外层与 `Error.code` 必须一致。上层用状态码分支，不解析 `message`；厂商错误号仅作诊断。Python 使用 `SpatialError.code`，C++ 使用 `result.error().code`。返回空数组、零值或上一次成功结果不能替代失败。

- **来源和调用**：`NOT_FOUND` 未找到指定源；`INVALID_ARGUMENT` 参数不合法；`INVALID_STATE` 调用阶段或会话不匹配；`BUSY` 操作冲突；`VERSION_MISMATCH` 契约不兼容；`RESOURCE_EXHAUSTED` 请求超出可用缓存或地图预算。
- **能力和数据**：`UNSUPPORTED` 明确不支持；`CAPABILITY_UNKNOWN` 尚无法判断；`STREAM_DISABLED` 未启用；`DATA_MISSING` 该次缺失；`INVALID_DATA` 结构损坏；`EMPTY_FRAME` 无视觉载荷；`NO_VALID_DATA` 数据存在但没有足够可信的空间证据。
- **等待和生产**：`NOT_READY` 暂无首帧、完整窗口或已提交地图；`TIMEOUT` 在时限内未收到结果且没有更具体失败；`CANCELLED` 等待被主动取消；`CAPTURE_FAILED` 采集或输入读取失败；`DISCONNECTED` 设备断开；`END_OF_STREAM` 正常读尽；`HISTORY_LOST` 所需历史已丢失；`STALE_FRAME` 超出新鲜度要求。
- **空间关系**：`CALIBRATION_UNAVAILABLE` 必要标定不可用；`TRANSFORM_UNAVAILABLE` 变换不存在或过期；`UNSYNCHRONIZED` 无法可靠对时。以上状态均不得触发自动位姿推断。

## 6. 当前观测的场景几何（P1-A）

```text
GeometryQuery = { input: depth | points, frame_id: Id, context?: TransformContext }
SpatialFrame.get_scene_geometry(query: GeometryQuery) -> SceneGeometry
SpatialFrame.get_planes(query: GeometryQuery) -> GeometryResult<PlaneGeometry[]>
SpatialFrame.get_obstacles(query: GeometryQuery) -> GeometryResult<ObstacleGeometry[]>
SpatialFrame.get_free_space(grid: GridSpec, input: depth | points,
                            context?: TransformContext) -> ObservationGrid
```

`input` 明确选择有效深度反投影或现有点云，不能在缺失时悄悄改用其他通道。`frame_id` 为结果参考系，默认不假设机器人存在。`method_id` 标识计算方法及参数版本。复用结果时必须把快照、输入选择、目标坐标系、变换上下文、方法版本及适用的网格参数计入缓存键。

```text
ResultMeta {
  snapshot_id: Id, time: ObservationTime, input: depth | points, frame_id: Id
  calibration_id: Id | null, context_id: Id | null, method_id: Id, flags: string[]
}
GeometryResult<T> = { meta: ResultMeta, items: T }
SceneGeometry = { meta: ResultMeta, planes: PlaneGeometry[],
                  obstacles: ObstacleGeometry[], boundaries: Boundary3D[] }
PlaneGeometry = { normal: f64[3], offset_m: f64, boundary: Boundary3D,
                  residual_rms_m: f64, confidence: f32 | null }
Boundary3D = { vertices_m: f64[][3], closed: bool }
ObstacleGeometry = { bounds: AABB, boundary?: Boundary3D, confidence: f32 | null }
AABB = { min_m: f64[3], max_m: f64[3] }
```

- `get_planes`、`get_obstacles` 分别是相同查询下 `SceneGeometry` 的对应投影，元数据和结果必须一致，不能再次取帧。
- 平面满足 `normal · p + offset_m = 0`，法向量为单位向量，`residual_rms_m` 为点到平面的均方根距离。边界为有序的三维顶点，闭合时首尾隐式相连。包围盒沿结果坐标轴对齐，每轴 `min_m ≤ max_m`。
- `confidence` 有值时位于 `[0,1]`，解释绑定 `method_id`；未知为 `null`。有效观测中没有符合条件的几何体为成功空列表；无可信输入为 `NO_VALID_DATA`。结果不包含语义身份、跨帧关联、速度、轨迹或通行决策。
- `get_free_space` 返回当前观测完整的三态网格，不把未知单元当作空闲。其输出与局部地图的关系由第 7 节定义。

## 7. 共享三态观测与局部地图（P1-A / P1-B）

### 7.1 网格与单帧判定

v1 选择有界、各轴同分辨率的三维体素网格；单层网格可令 `nz=1`。网格轴与 `frame_id` 轴重合，`origin_m` 为最小角点而非首格中心。`size_xyz` 是正整数单元数 `(nx,ny,nz)`，`resolution_m` 是有限正数 `r`。范围为逐轴半开区间 `[origin_m, origin_m + r * size_xyz)`。

```text
GridSpec = { frame_id: Id, origin_m: f64[3], size_xyz: u32[3], resolution_m: f64 }
Cell = UNKNOWN(0) | FREE(1) | OCCUPIED(2)
ObservationGrid = { meta: ResultMeta, grid: GridSpec, cells: Buffer<u8> }
```

坐标 `p` 的索引为逐轴 `floor((p-origin_m)/r)`。数组形状 `[nz,ny,nx]`，X 最快变化；线性偏移 `(iz*ny+iy)*nx+ix`。不得把范围外命中点夹到边缘。分配前检查维度乘积和容量预算。

`get_free_space()` 与 `LocalMap.integrate()` 必须使用同一观测判定，不得各写一套空闲逻辑：

1. 初始化为 `UNKNOWN`。只处理通过有效掩码和质量规则的观测。无效像素、无返回、未覆盖区和遮挡后方不提供空闲证据。
2. 将有效命中点以及必要的光心用同一变换移至目标系。范围内的命中单元记为 `OCCUPIED`。不能用缺少光心或可见性保证的点云推断沿途空闲。
3. 仅 `VERIFIED` 深度射线可从 `free_from_m` 起到命中点之前提供 `FREE` 证据。只计与可信射线段有正长度交集的单元，不包含命中单元；裁剪到网格范围，不能穿透命中点。`ENDPOINT_ONLY` 只标记命中。
4. 同一观测中同格冲突按 `OCCUPIED > FREE > UNKNOWN` 处理。若完全没有可信空间输入，返回 `NO_VALID_DATA`。有效观测仅在范围外且没有可信射段进入时，范围内保持 `UNKNOWN`。

### 7.2 地图状态与有限融合

```text
MapConfig = { grid: GridSpec, input: depth | points, window_frames: u32,
              reference: FIXED_CAMERA | EXTERNAL }
create_local_map(config: MapConfig) -> LocalMap
LocalMap.integrate(frame: SpatialFrame, context?: TransformContext) -> MapSnapshot
LocalMap.get_spatial_map() -> MapSnapshot
MapSnapshot {
  map_id: Id, version: u64, grid: GridSpec, cells: Buffer<u8>
  source_id: Id, stream_epoch: Id, snapshot_ids: Id[]
  first_capture: Instant, last_capture: Instant, method_id: Id
}
```

- `window_frames=K` 必须大于零且容量受限。首次读取尚无成功提交的地图时返回 `NOT_READY`。首次提交版本为 1，之后每次成功接纳新帧加 1。`map_id` 区分不同地图实例，同一版本内容不可变。
- v1 一个地图实例绑定首次接纳帧的来源、会话、输入配置、标定版本和参考系。配置、会话或标定改变时创建新实例，不得混合旧证据。新实例分配新 `map_id`。多机能同时接入不意味着 v1 承诺多机联合建图。
- `FIXED_CAMERA` 需要调用方明确保证相机相对网格固定；不同坐标系仍须有有效静态关系。`EXTERNAL` 对每个观测要求可追溯到同一稳定参考系的外部变换。不能通过重复使用相机系名称代替移动相机变换。缺失、过期或失同步时拒绝本次融合，保留原地图和单帧查询能力。
- 只按递增的 `sequence` 接纳。立即重试最近一次相同快照及上下文为幂等读取，不增加版本；更旧帧、同一帧改用不同上下文或跨会话输入返回 `INVALID_STATE`。任何失败均不得部分修改地图或推进窗口。
- 默认融合规则：仅保留最近 K 个已接纳的单帧网格。逐格取窗口内**最近一次非 `UNKNOWN` 的证据**；窗口内没有证据则为 `UNKNOWN`。有效的新空闲证据可替代旧占据；缺测不等于空闲。过期证据不能永久保留。
- `snapshot_ids` 按窗口顺序记录来源，`first_capture`、`last_capture` 对应该窗口首尾观测时间。地图只输出三态空间及其元数据；障碍地图是 `cells == OCCUPIED` 的视图，不是第二套地图或对象跟踪系统。

### 7.3 可复核测试向量

使用 [SpatialFrame v1](SPATIAL_FRAME_V1.md) 第 9 节样本。下面的 JSON 是测试用例，`expected_cells` 为展平的期望结果，不是 `MapConfig` 参数。

```json
{
  "snapshot_id": "snap-a7-0",
  "config": {
    "grid": {
      "frame_id": "a/depth",
      "origin_m": [-0.125, -0.125, 0.0],
      "size_xyz": [1, 1, 6],
      "resolution_m": 0.25
    },
    "input": "depth",
    "reference": "FIXED_CAMERA",
    "window_frames": 1
  },
  "expected_cells": [0, 1, 1, 1, 2, 0]
}
```

有效点为 `(0,0,1)` m。第 0 格位于盲区，第 1–3 格有空闲证据，第 4 格包含命中点，第 5 格在遮挡后方。若忽略第二个像素的掩码，1.25 m 会在第 5 格产生错误命中，因此该格必须保持 `UNKNOWN`。

`get_free_space()` 与首次 `integrate()` 的结果必须逐格相等。若改为 `ENDPOINT_ONLY` 并移除 `free_from_m`，期望值为 `[0,0,0,0,2,0]`。

## 8. 跨语言调用示例

以下为设计伪代码，假定已打开第 7.3 节的测试源，该源不支持 RGB 和 IMU。两种绑定的成功结果和错误码必须一致，不要求函数内部实现或内存地址相同。

```python
with session:
    caps = session.get_capabilities()
    profile = next(p for p in caps.profiles
                   if set(p.streams) == {"depth"} and "MANUAL" in p.modes)
    session.start(StreamConfig(profile_id=profile.profile_id, mode="MANUAL"))
    frame = session.capture(timeout_ms=1000)
    depth = frame.get_depth()
    try:
        rgb = frame.get_rgb()
    except SpatialError as exc:
        if exc.code != Status.UNSUPPORTED:
            raise
    # 读取最新帧不会再次触发相机。
    assert session.get_latest_frame().snapshot_id == frame.snapshot_id
```

```cpp
// C++17：调用方持有 Session；假设已按相同配置启动。
auto result = session.capture(1000);
if (!result.ok()) return result.error().code;
const auto& frame = result.value();
auto depth = frame.get_depth();
if (!depth.ok()) return depth.error().code;
auto rgb = frame.get_rgb();
if (!rgb.ok() && rgb.error().code != Status::UNSUPPORTED)
    return rgb.error().code;
return Status::OK;
```

连续采集时，调用方改用 `CONTINUOUS` 配置和独立 Reader。需要多个结果时，对一次 `reader.next(timeout_ms).item` 返回的同一帧调用多个 getter；不要分别等待下一帧。Python 上下文退出和 C++ RAII 析构均应释放会话资源。

## 9. 版本、外围适配与验收

API 版本、SpatialFrame Schema 版本和 SDK 构建标识独立。主版本不匹配或请求了服务端无法提供的必需功能时，必须返回明确状态。次版本可增加可选能力，不得修改原有单位、默认行为、错误含义或所有权。发布前需对实际安装包核验 `build_id`、公共符号和契约测试，不能只核对包版本字符串。

旧 C ABI、`pyainstec.Sample`、`.acam` v1 和 ROS 毫米点云保持原约定。新 ROS 2 适配器使用明确区分的米制契约；同一观测的图像、CameraInfo 与点云共用同一映射时间并保留各自参考系。MCP 工具只读查询有界结果，显式传递快照或地图版本和新鲜度，不承担感知算法、运动规划或语义决策。

### 最小一致性测试

1. **A01 · P0 会话隔离**：A 残留两帧后打开并以手动模式启动 B，B 未触发时最新帧为 `NOT_READY`；不得返回 A 数据。停止后再启动必须产生新的 `stream_epoch`。
2. **A02 · P0 流与按需**：两个读者接收同一 `snapshot_id`，慢读者独立报告丢弃。手动模式下重复调用 getter 不改变设备采集计数。
3. **A03 · P0 错误分离**：分别构造空闲、采集失败、空帧、正常 EOF、断流、主动停止和超龄快照，断言返回第 5 节的不同状态。
4. **A04 · P0 IMU**：无 IMU 的视觉会话正常工作，IMU 请求返回 `UNSUPPORTED`。有 IMU 时验证半开时间窗、时钟偏差预算、历史丢失及外参方向。
5. **A05 · P0 坐标**：通过 SpatialFrame 的 F02、F03。缺外部变换和过期变换均不能得到 Robot / World 坐标；相机系查询不受影响。
6. **A06 · P1 几何**：有观测但无匹配平面为成功空列表；全无效输入为 `NO_VALID_DATA`。组合查询和分项查询对同一快照的输出一致。
7. **A07 · P1 地图**：通过第 7.3 节两组向量。窗口 K=2 时某格依次输入占据、未知、未知，期望输出占据、占据、未知。相同提交幂等，缺变换失败后地图内容和版本均不变。
8. **A08 · P2 适配**：给定同一快照及上下文，在 C++、Python、ROS 2、MCP 比较单位、标识、有效性、状态和地图版本。关闭外围适配器后，核心离线测试仍须通过。
