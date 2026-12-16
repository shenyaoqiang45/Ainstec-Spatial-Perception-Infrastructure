# SpatialFrame v1 技术规范

- **状态：** 1.0 评审草案，2026-12-16。定义 P0 目标数据契约，不代表现有 `pyainstec` 已实现。
- **上位约束：** [产品愿景](../PRODUCT_VISION.md) §2、§4、§8。
- **关联文档：** [架构评估](ARCHITECTURE_ASSESSMENT.md) · [Spatial API v1](SPATIAL_API_V1.md)。

## 1. 定义与适用范围

`SpatialFrame` 是**一个来源、一个采集会话、一次视觉观测**的不可变快照。它把视觉数据和解释这些数据所需的时间、坐标、标定、有效性及质量信息绑定在一起。场景几何和局部地图必须能使用同一份快照，不必访问相机或依赖 ROS 2。

一帧不要求所有通道齐全，不要求有 IMU，不表示多台相机已同步。IMU 是独立的高频数据流，见第 7 节。场景几何、地图、机器人位姿和执行指令都不是原始帧字段。Robot / World 坐标变换由调用方显式提供，不从图像或 IMU 估计。

本文的“必须”“不得”用于一致性验收，“建议”允许等价实现。下列类型描述逻辑数据，不规定 C++ 类布局、C ABI、网络协议或 `.acam` 文件格式。所有新接口遵守本契约，旧接口保留其原始含义。

## 2. 结构与身份

`Id` 是非空、区分大小写的不透明 UTF-8 字符串。`uN` / `iN` 为 N 位无符号 / 有符号整数，`f32` / `f64` 为 IEEE 754 浮点数。`?` 表示字段可缺省；`T | null` 表示键必须存在，未知时显式为 `null`。固定长度数组的元素数量必须准确。

```text
Version = { major: u16, minor: u16 }

SpatialFrame {
  schema_version: Version                  // 本草案为 {major:1, minor:0}
  snapshot_id: Id
  source_id: Id
  source_kind: LIVE | MOCK | PLAYBACK
  stream_epoch: Id
  sequence: u64
  source_index?: u64
  profile_id: Id
  time: ObservationTime
  calibration: Calibration | null
  streams: {
    rgb: Slot, depth: Slot, points: Slot, ir: Slot, normals: Slot
  }
  imu: ImuLink
  quality: FrameQuality
}
```

- `source_id` 标识实际输入源，不使用可能变化的 IP 或枚举下标替代设备身份。回放源必须与原在线设备可区分。
- `stream_epoch` 标识一次连续采集。每次启动、换绑、重连、回放重启、配置重启或采集时钟重置必须分配新值。未发布的旧数据、时间映射及标定缓存不得混入新会话。
- `sequence` 是 SDK 在同一会话内严格递增的视觉序号，允许从 0 开始、允许有间断。`source_index` 仅保存设备或记录原始帧号，可缺失、重置或回绕。二者不得混用。
- `snapshot_id` 与 `(source_id, stream_epoch, sequence)` 一一对应。一个快照分发到不同语言、读者和适配器时保持同一 ID；重放同一条记录是新的采集会话。消费者不得解析 ID 推算时间或顺序。
- `profile_id` 标识实际生效的流组合、格式和对齐配置，与硬件型号、`schema_version`、`calibration_id` 不同。
- `frame_id` **仅表示空间坐标系**，不表示图像序号。位置数据必须标明自己所在的坐标系，不得用一个整帧的默认坐标系覆盖所有数据平面。

## 3. 时间与同步

```text
Instant = { clock_id: Id, value_ns: i64 }
ClockProjection = { at: Instant, mapping_id: Id, error_bound_ns: u64 }
ObservationTime {
  capture: Instant
  basis: SENSOR | HOST_ESTIMATE | RECORDED
  received: Instant
  aligned: ClockProjection | null
}
```

1. `capture` 为观测时间。`SENSOR` 表示采集端时钟；在线设备没有可信设备时间时，可使用真实的主机接收时间作 `HOST_ESTIMATE`，且必须标记降级。`RECORDED` 表示回放文件中保存的时间，保留其原始时间轴，不能改写为当前播放时刻。
2. `received` 为本次输入到达 SDK 的主机单调时钟读数，用于测量接收后的排队时间和缓存年龄。设备时间、主机单调时间和 UTC 不是同一时钟。纳秒是表示单位，不保证纳秒测量精度。
3. `clock_id` 必须区分时钟域及其重置代次。只有同一时钟域的时间才能直接比较；数值相同、帧号相同或来自同一主机都不足以证明多设备同步。
4. `aligned` 记录到公共时钟域的**已验证映射**、映射版本和绝对误差上界。未知则为 `null`，不得填写零误差。比较不同来源时，必须投影到同一时钟并检查误差预算。`HOST_ESTIMATE` 只有在误差上界也覆盖采集到接收的延迟时才能用于同步，否则只允许独立读取。
5. 同一次采集共用观测标识和时间。若来源无法证明两个视觉通道属于同一观测，必须独立发布或报告缺失，不得用上一张 RGB 填补本次深度。时间回退不能靠修改时间戳伪造顺序；检测到时钟重置时按第 2 节开新会话。

## 4. 视觉流与数据布局

### 4.1 支持、启用和到达是不同状态

```text
Slot {
  state: PRESENT | UNSUPPORTED | CAPABILITY_UNKNOWN | STREAM_DISABLED
         | DATA_MISSING | INVALID_DATA
  value?: Plane
}
```

五个视觉槽位必须全部出现。仅 `PRESENT` 携带 `value`；其余状态不得附带上一次数据、零长度图像或伪造数组。按以下语义解释：

- `UNSUPPORTED`：已确认设备或记录不提供该流。
- `CAPABILITY_UNKNOWN`：没有足够证据判断支持性，例如旧录像没有相关描述。
- `STREAM_DISABLED`：支持，但当前配置未启用。
- `DATA_MISSING`：已启用，本次未收到该数据。
- `INVALID_DATA`：收到了数据，但尺寸、格式或其他结构不合法，不能构造该平面。
- `PRESENT`：结构合法且有载荷。测量是否有效还需看掩码，不能只检查该状态。

至少一个视觉槽位必须为 `PRESENT`。若没有任何视觉载荷，采集接口返回 `EMPTY_FRAME`；若仅收到结构损坏的数据则返回 `INVALID_DATA`。不得发布全空的成功快照。整幅深度结构完整但像素全部无效时，可保留诊断帧，规则见第 6 节。

### 4.2 标准平面

```text
PlaneFormat = RGB8 | DEPTH_F32_M | XYZ_F32_M | IR8 | NORMAL_F32
Plane {
  frame_id: Id
  format: PlaneFormat
  shape: u32[]
  data: Buffer
  valid_mask?: Buffer<u8>
  confidence: { method: Id, values: Buffer<f32> } | null
  intrinsics_id?: Id
  alignment?: NATIVE | TO_RGB | TO_IR
  ray_model?: VERIFIED | ENDPOINT_ONLY
  free_from_m?: f64
}
```

标准视图采用行主序、通道交错、连续无填充布局，所有维度均为正数。`data` 元素数为各维之积，字节数为元素数乘格式的标量字节数。SDK 使用宿主字节序；跨进程编码必须明确字节序，不能直接转储指针或结构体。不同源的内部布局由适配器转换。

- `rgb`：`RGB8`，`u8[H,W,3]`，顺序为 R、G、B，不是 BGR。
- `depth`：`DEPTH_F32_M`，`f32[H,W]`，单位米，数值是该光学坐标系沿 +Z 的深度，不是到光心的欧氏距离。斜距输入须先正确转换。
- `points`：`XYZ_F32_M`，`f32[N,3]`，单位米，顺序 X、Y、Z。默认无组织，不得假设第 `v*W+u` 个点对应像素 `(u,v)`。
- `ir`：`IR8`，`u8[H,W]`，单通道强度。其他位深需要显式协商新格式，不得静默截断。
- `normals`：`NORMAL_F32`，`f32[H,W,3]`，有效向量是所在坐标系的单位法向量，无长度单位；坐标变换仅应用旋转。

### 4.3 深度对齐与可见性

`depth` 必须给出 `alignment` 和 `ray_model`。`NATIVE` 表示原生深度视图，`TO_RGB` / `TO_IR` 表示已映射到相应目标图像网格。`frame_id`、内参、分辨率和 Z 轴含义必须与实际输出一致。尺寸相同不能证明对齐；`points_to_rgb` 也不等于任意深度图到 RGB 的变换。

- `VERIFIED` 表示适配器能证明从当前光心沿该像素视线到有效命中点的可见性。必须给出非负、有限的 `free_from_m`，表示从光心沿射线量起的可信起始距离。更近的盲区不产生空闲证据。
- `ENDPOINT_ONLY` 表示只能证明命中位置，不保证沿途可见，不提供 `free_from_m`。重投影、填洞或点云来源无法证明视线时，不得仅因目标像素有深度就清除沿途空间。

`ray_model` 是整幅平面的保证。若部分像素不满足这一保证，应屏蔽这些像素，或将整个平面降级为 `ENDPOINT_ONLY`。无组织点云本身只提供命中证据。

## 5. 坐标、标定和变换

### 5.1 参考系约定

采用右手坐标系、米、弧度。相机光学系为 +X 向图像右、+Y 向图像下、+Z 向前。像素坐标 `(u,v)` 以左上角像素中心为 `(0,0)`，数组按 `[v,u]` 访问。不同设备的光学系使用不同标识。Robot / World 坐标轴由外部提供的参考系和变换定义，不根据名称猜测。

```text
Calibration {
  calibration_id: Id
  intrinsics: CameraModel[]
  extrinsics: RigidTransform[]
}
CameraModel {
  id: Id, frame_id: Id, width: u32, height: u32
  fx: f64, fy: f64, cx: f64, cy: f64
  distortion: NONE | BROWN_5 | UNKNOWN
  coefficients?: f64[5]
}
RigidTransform {
  from_frame: Id, to_frame: Id
  matrix: f64[16]
}
```

标定为采集时冻结的快照，可共享不可变存储。内参、外参或对齐定义变化必须更新 `calibration_id`，即使分辨率未变。缺整份标定时 `calibration=null`；部分可用时只提供已知模型和变换，不能补单位矩阵、虚构 RGB 或 IMU 外参。

图像平面的 `intrinsics_id` 如存在，必须唯一引用本快照中 `frame_id`、宽高均匹配的模型。焦距单位为像素，必须有限且大于零，主点必须有限。`NONE` 仅用于已确认无畸变或已校正的图像。`BROWN_5` 的参数顺序为 `(k1,k2,p1,p2,k3)`；仅该模型携带 `coefficients`。`UNKNOWN` 不等同于零畸变。缺少所需模型或畸变信息时，仍可读取原数组，但依赖该标定的计算必须返回 `CALIBRATION_UNAVAILABLE`。

### 5.2 投影与外参方向

对于已校正的针孔图像及有效深度 `Z > 0`：

```text
X = (u - cx) * Z / fx          u = fx * X / Z + cx
Y = (v - cy) * Z / fy          v = fy * Y / Z + cy
```

`BROWN_5` 在正向投影时先对归一化坐标 `x=X/Z, y=Y/Z` 应用以下畸变，再乘焦距并加主点；反投影时必须先求逆，逆解失败的点无效。

```text
r2 = x*x + y*y
s  = 1 + k1*r2 + k2*r2^2 + k3*r2^3
xd = x*s + 2*p1*x*y + p2*(r2 + 2*x*x)
yd = y*s + p1*(r2 + 2*y*y) + 2*p2*x*y
```

`matrix` 是行主序 4×4 齐次刚体变换，作用于列向量。标记 `T_B_from_A` 表示 `from_frame=A`、`to_frame=B`：`p_B = T_B_from_A · [x_A,y_A,z_A,1]ᵀ`。复合顺序为 `T_C_from_A = T_C_from_B · T_B_from_A`。旋转必须正交且行列式为 +1；平移单位为米，索引为 3、7、11；末行 `[0,0,0,1]`。反向变换必须求逆。

外部手眼或运行中变换按 [Spatial API v1](SPATIAL_API_V1.md) 的查询上下文传入，不修改历史帧。缺少变换时不得把两套不同的坐标系当作重合。

## 6. 有效性、置信度与健康

```text
FrameQuality {
  flags: string[]
  depth_count?: u64
  depth_valid?: u64
}
```

- 深度、点云、法线必须有 `valid_mask`。掩码分别为 `u8[H,W]`、`u8[N]`、`u8[H,W]`；仅允许 `0` 和 `1`。RGB、IR 如携带掩码也按像素对应。无效位置的数值没有测量意义，禁止用于投影、拟合或判空。
- 深度有效至少要求数值有限、`Z > 0`、通过来源有效性检查，并满足已知测量范围；XYZ 有效要求三分量有限且来源未判无效。不得通过替换 NaN、补零或插值将无效样本自动升级为有效测量。
- `confidence` 必须明确给出或为 `null`。存在时 `values` 对图像和法线为 `[H,W]`，对点云为 `[N]`，每项为 `[0,1]` 内有限值，数值越大表示该方法下越可信；仅对有效位置有意义。`method` 标识方法和版本。未知不等于 0 或 1，不同方法的分数不得默认可比。
- 当且仅当深度为 `PRESENT` 时给出 `depth_count=H*W`、`depth_valid=sum(valid_mask)`。有效率不是精度或置信度。`depth_valid=0` 时设置 `NO_VALID_DEPTH`；不得将整幅失效深度解释为全部空闲。
- `flags` 是无重复的诊断标记。已启用视觉流缺失或损坏时加入 `INCOMPLETE`；使用主机估计时间时加入 `HOST_ESTIMATED`；所需标定缺失或未知时加入 `CALIBRATION_UNAVAILABLE`。正常未选配的传感器不算故障。
- 采集失败、队列丢弃、断连及最后成功时刻属于会话健康信息，不能通过改写已发布快照报告。若没有可信几何输入，计算返回 `NO_VALID_DATA`，不产生新地图版本。

## 7. IMU 选配与异步数据

```text
ImuLink {
  state: ENABLED | UNSUPPORTED | CAPABILITY_UNKNOWN | STREAM_DISABLED
  frame_id?: Id
}
ImuSample {
  source_id: Id, stream_epoch: Id, imu_sequence: u64
  frame_id: Id, time: ObservationTime
  angular_velocity_rad_s?: f64[3]
  acceleration_m_s2?: f64[3]
}
```

- 视觉帧的 `imu` 记录本会话的能力与启用快照，不内嵌“最近一条”IMU 冒充同步读数。`ENABLED` 时必须提供对应 `frame_id`；不支持时不得提供虚拟坐标、零向量或假外参。
- `imu_sequence` 独立递增，不与视觉序号对齐。每条样本至少包含一种有效的三轴读数，按 IMU 坐标系的 X、Y、Z 排列，均为有限值。角速度为 rad/s；加速度为加速度计比力，单位 m/s²，不暗含重力补偿。两路采样时刻不同则分条记录。
- 带 IMU 产品需要同时提供角速度和加速度能力、可追溯的时间关系和 `T_camera_from_imu` 外参。缺少其中一项时必须如实报告，不能宣称已完成相机与 IMU 联合标定。单独读取有时间戳的原始量不等于已同步。
- 同步窗口采用 `[begin,end)`，允许零条、一条或多条样本。不同时间域且无合格映射时返回 `UNSYNCHRONIZED`，不能按到达顺序配对。无 IMU 型号的 IMU 查询返回 `UNSUPPORTED`，不影响视觉调用。

## 8. 内存所有权、版本与旧栈适配

- 发布后元数据和载荷均只读。C++ 返回保有所有权的只读视图，Python 数组必须持有其底层所有者；停止、换绑、关闭会话或回收原帧对象后，仍被调用方持有的视图不得失效。需要写入时显式复制。
- 允许零拷贝，不要求零拷贝。原缓冲不符合标准单位、布局或生命周期时必须转换或复制。任何优化都不得改变字段语义。
- `schema_version` 独立于 SDK 包版本、构建标识、API 版本和录像容器版本。主版本不同必须拒绝并返回 `VERSION_MISMATCH`；同主版本的次版本只能增加可忽略的可选字段。改变单位、坐标方向、必填项或状态语义需要新主版本。未知数据格式不得猜测解码。
- 旧 `Sample.depth`、`Sample.points` 及 `points_to_rgb` 的平移均由毫米乘 `0.001` 转米，旋转不缩放。旧 `depth_scale_m` 只用于旧值，不得再缩放 v1 数据。`timestamp_s` 确认单位后乘 `10^9` 并舍入至最近整数纳秒，保留时钟来源；不得假定是 UTC。
- 旧 `.acam` 只能提供记录中可证明的信息。缺 RGB 标定不表示设备一定无 RGB；不能从当前设备读取标定覆盖历史数据。遇到无法可靠解释的配置变化，标记相应信息不可用，不得静默沿用不匹配的标定。

## 9. 最小一致性样本

以下为合成的深度单帧测试向量，不是现有硬件的输出承诺。JSON 仅用于阅读和互测：缓冲按行主序展平，`i64` / `u64` 使用十进制字符串防止精度损失。第一个像素在光轴正前方 1 m 处命中。第二个像素故意保留有限正值 1.25 m，但来源已判无效，用来检验实现是否真正使用掩码。对应的三态网格见 [Spatial API v1](SPATIAL_API_V1.md) 第 7 节。

```json
{
  "schema_version": {"major": 1, "minor": 0},
  "snapshot_id": "snap-a7-0",
  "source_id": "fixture-a",
  "source_kind": "MOCK",
  "stream_epoch": "run-7",
  "sequence": "0",
  "profile_id": "depth-only",
  "time": {
    "capture": {"clock_id": "sensor-a-7", "value_ns": "1250000000"},
    "basis": "SENSOR",
    "received": {"clock_id": "host-boot-1", "value_ns": "9850000000"},
    "aligned": null
  },
  "calibration": {
    "calibration_id": "cal-a-1",
    "intrinsics": [
      {"id": "k-d", "frame_id": "a/depth", "width": 2, "height": 1,
       "fx": 16.0, "fy": 16.0, "cx": 0.0, "cy": 0.0, "distortion": "NONE"}
    ],
    "extrinsics": []
  },
  "streams": {
    "rgb": {"state": "UNSUPPORTED"},
    "depth": {
      "state": "PRESENT",
      "value": {
        "frame_id": "a/depth", "intrinsics_id": "k-d",
        "format": "DEPTH_F32_M", "shape": [1, 2],
        "data": [1.0, 1.25], "valid_mask": [1, 0], "confidence": null,
        "alignment": "NATIVE", "ray_model": "VERIFIED", "free_from_m": 0.25
      }
    },
    "points": {"state": "STREAM_DISABLED"},
    "ir": {"state": "STREAM_DISABLED"},
    "normals": {"state": "UNSUPPORTED"}
  },
  "imu": {"state": "UNSUPPORTED"},
  "quality": {"flags": [], "depth_count": "2", "depth_valid": "1"}
}
```

## 10. P0 一致性验收

1. **F01 身份隔离**：同次观测的各视图保持同一 `snapshot_id`。换绑、重新启动或从头回放时，即使原始帧号相同也必须产生不同会话与快照身份。
2. **F02 单位和方向**：将光轴上的点 `(0,0,1000)` mm 经过无旋转、沿 X 正向平移 25 mm 的变换，得到 `(0.025,0,1)` m；逆变换恢复输入点 `(0,0,1)` m。
3. **F03 标定冻结**：相同尺寸切换对齐目标或内参后，新旧帧的模型与参考系各自正确。缺标定时不得伪造内参或外参。
4. **F04 有效性**：第 9 节有效数为 1，第二个像素不产生空间证据。全无效深度与未收到深度、禁用深度、完全空帧的结果必须可区分。
5. **F05 时钟与选配**：同一消费程序覆盖无 IMU、带 IMU、未知能力和未启用配置。不同域无映射拒绝同步；恰在窗口右端的样本只属于下一个窗口。
6. **F06 生命周期**：保留只读数组后释放帧和会话，仍可读出原值；获取下一帧不得覆盖旧视图。C++ 和 Python 对同一测试向量的形状、值、状态和标识一致。
7. **F07 兼容性**：可忽略同主版本新增的可选字段，拒绝未知主版本；旧录像缺失的时间映射、置信度和外参保持未知。
