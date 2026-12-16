# Ainstec Spatial Perception Infrastructure
## 产品战略、目标定义与技术架构边界

**产品名称：** Ainstec Spatial Perception Infrastructure

**产品定位：** 面向通用具身智能（General Embodied AI）的空间感知基础设施。

**核心使命：** 将真实物理世界中的视觉传感器数据转换为标准化、结构化、可查询、可计算的空间信息，为机器人和 AI Agent 提供统一的空间感知接口。

**当前产品焦点：** 为通用具身智能提供标准化空间数据、场景几何和局部空间地图，不包含 SLAM、机器人自定位、场景重建或动态目标跟踪。

---

# 1. 战略目标（Vision）

Ainstec 的长期目标不是成为一个普通的 3D Camera SDK 厂商，而是成为连接物理世界与具身智能系统的空间感知基础设施提供商。

未来，不同厂商的机器人将运行不同的 AI 模型、Agent、VLA 和运动控制系统，但它们都需要理解自己所处的物理空间。

Ainstec 希望解决的问题是：

**无论机器人使用什么 AI 模型、什么机器人操作系统、什么运动控制框架，都能够通过统一的 Spatial API 获取可靠的物理空间信息。**

核心价值：

- 不需要每个机器人厂商重复开发底层空间几何处理能力。
- 不需要每种深度相机重新定义一套空间数据接口。
- 将原始 RGB-D 数据转换成机器人可以直接使用的结构化空间信息。
- 降低具身智能系统从视觉感知到空间计算的开发成本。
- 为未来不同类型的机器人建立统一的空间感知数据接口。

长期愿景：

成为通用具身智能系统的标准化 Spatial Perception Infrastructure。

---

# 2. 产品定位与能力边界

Ainstec 的产品范围仅包含 L1 + L2；L3 Agent Intelligence 由上层系统承担。

## L1：Vision Hardware & Sensor Abstraction

负责获取真实世界的视觉传感器数据，并保证数据质量。

输入来源：

- RGB Camera
- Depth Camera
- Stereo Camera
- Structured Light Camera
- IMU（选配，提供角速度和加速度数据）
- 其他兼容的视觉或深度传感器

核心能力：

- RGB Image Acquisition
- Depth Acquisition
- IMU Data Acquisition（IMU 型号）
- Point Cloud Generation
- Camera Intrinsics / Extrinsics
- RGB-D Alignment
- Timestamp Synchronization
- Camera–IMU Time Synchronization / Extrinsic Calibration（IMU 型号）
- Coordinate Calibration
- Sensor Health Monitoring
- Depth Quality Assessment

L1 的职责不仅是输出数据，还需要保证数据的准确性、一致性和可靠性。

不同硬件设备应该通过统一的 Sensor Abstraction Layer 接入上层系统。

### 硬件产品形态与 IMU 选配

Ainstec 硬件产品分为带 IMU 和不带 IMU 两种形态：

- **无 IMU 版本：** 提供 RGB、Depth、Point Cloud 及基础空间感知数据。
- **IMU 版本：** 在相同视觉能力基础上，提供带时间戳的角速度和加速度数据，以及 Camera–IMU 时间同步和外参标定信息。

IMU 是硬件选配能力，不能假设所有设备均配备 IMU。两种硬件形态共享统一的核心 Spatial API，通过能力发现查询设备是否配备 IMU 及其数据能力；IMU 相关能力在设备不支持时必须返回明确状态。

IMU 型号仅扩展传感器数据输入，不扩展 L2 的核心能力范围。

## L2：Spatial Intelligence Engine

这是 Ainstec 的核心产品和长期软件竞争壁垒。

负责将原始视觉数据转换为机器可理解的空间表达。

核心模块：

### 2.1 Spatial Data

基础空间数据管理。

- RGB Image
- Depth Map
- Point Cloud
- IMU Data Stream（IMU 型号）
- Camera Coordinate System
- Robot Coordinate System
- World Coordinate System
- Coordinate Transformation

Spatial Data 提供带有统一时间、坐标、标定和质量信息的空间数据帧与数据流，是 Scene Geometry 和 Spatial Map 的共同输入。Robot / World 坐标表达依赖外部提供的位姿或坐标变换。

### 2.2 Scene Geometry

场景几何分析。

- Plane Detection
- Obstacle Geometry
- Free Space Estimation
- Spatial Boundaries
- 3D Bounding Geometry

核心目标：让系统理解当前观测中的空间几何结构，而不是仅仅获得点云。

几何结果只描述当前观测中的形状、位置和边界，不包含语义身份、跨帧目标关联、速度或轨迹。

### 2.3 Spatial Map

局部空间地图。

- Local Occupancy Map
- Free / Occupied / Unknown Space
- Local Spatial Grid / Voxel Map
- Obstacle Map（Occupied 数据视图）
- Local Multi-frame Occupancy Fusion

Spatial Map 在明确坐标系和有限范围内，使用栅格或体素表达 Occupied、Free、Unknown 三种空间状态。地图必须具有明确的范围、原点、分辨率、参考坐标系、时间和版本。

多帧融合仅使用固定相机或外部提供的位姿 / 坐标变换；Ainstec 不生成这些位姿，也不估计机器人自身轨迹。

Spatial Map 的输出仅限局部三态空间数据及其地图元数据。Free Space Estimation 与 Spatial Map 必须共用一致的空闲、占据和未知空间判定逻辑。

---

# 3. 明确不属于 Ainstec 的能力

Ainstec 必须保持清晰的产品边界。

以下能力属于上层 AI Agent、机器人应用或其他专业系统：

### Agent Intelligence

- Natural Language Understanding
- Task Understanding
- Semantic Reasoning
- Task Planning
- Decision Making
- VLA Model

### Robot Intelligence

- Motion Planning
- Inverse Kinematics
- Manipulation Planning
- Reinforcement Learning
- Robot Locomotion
- Motor Control
- PID Control

### 高阶环境理解

- 复杂场景语义推理
- 用户意图理解
- 长期环境记忆
- 通用物体身份识别

Ainstec 可以为这些系统提供可靠的空间信息。这些上层能力不属于 Ainstec 产品范围。

核心原则：

**Ainstec 负责提供可计算的空间数据与几何状态，不负责决定机器人应该做什么。**

---

# 4. Spatial API：核心产品接口

Ainstec 不应该停留在传统 Camera SDK 的数据接口层。

传统 Camera SDK：

```python
get_rgb()
get_depth()
get_pointcloud()
```

这些接口只能获取原始传感器数据。

Ainstec 应该进一步提供空间信息接口：

```python
# 基础数据
get_rgb()
get_depth()
get_pointcloud()

# 空间几何
get_scene_geometry()
get_planes()
get_obstacles()
get_free_space()

# 空间地图
get_spatial_map()

# 坐标系统
get_coordinate_transform()
```

上述 API 是目标能力定义，不代表所有接口都需要立即实现。当前接口仅覆盖 Spatial Data、Scene Geometry 和 Local Spatial Map。

## API 设计原则

1. 与具体相机硬件解耦，并通过能力发现区分带 IMU 和不带 IMU 的设备。
2. 与 ROS2 解耦。
3. 与具体机器人型号解耦。
4. 与 GPT、Gemini、Claude、VLA 等模型解耦。
5. 支持 Python 和 C++。
6. 支持实时数据流和按需查询。
7. 空间数据具有明确的坐标系、时间戳和置信度。
8. 数据结构应具有版本兼容性。
9. 尽可能使用开放的数据标准。

---

# 5. 系统架构

建议采用分层架构：

```text
             Embodied AI Ecosystem
                       |
           +-----------+-----------+
           |                       |
        AI Agent                 VLA
           |                       |
           +-----------+-----------+
                       |
                 Spatial API
                       |
          Spatial Intelligence SDK
                       |
          Spatial Intelligence Engine
                       |
              +--------+--------+
              |                 |
       Scene Geometry      Spatial Map
              |                 |
              +--------+--------+
                       |
              Sensor Abstraction
                       |
          +------------+------------+
          |            |            |
       RGB-D       Stereo Camera   Other Sensors
          |            |            |
          +------------+------------+
                       |
                Physical World
```

外围适配层：

```text
Spatial SDK
    |
    +---- Python SDK
    |
    +---- C++ SDK
    |
    +---- ROS2 Adapter
    |
    +---- MCP Server / Agent Tools
```

ROS2 是机器人生态适配层，不是 Ainstec 的核心架构依赖。

MCP 是 Agent 调用空间能力的一种适配方式，也不应该成为底层 Spatial Engine 的运行依赖。

---

# 6. Real-time Spatial Perception

Ainstec 聚焦真实运行环境中的实时空间感知，服务于真实运行的机器人和 AI Agent。

```text
Physical World
      |
   RGB-D
      |
Ainstec Spatial Engine
      |
  Spatial API
      |
Robot / Agent
```

典型应用：

- 机器人避障
- 机械臂抓取
- 场景几何感知
- 可通行空间分析
- 局部占据地图查询

---

# 7. 产品开发优先级

采用分阶段建设，避免一开始就开发过多复杂功能。

## P0：Spatial Foundation

建立统一空间数据基础。

- Sensor Abstraction
- RGB / Depth / Point Cloud
- IMU Data / Camera–IMU Synchronization（IMU 型号）
- Coordinate System
- Calibration
- Timestamp
- Spatial Data Structure
- Real-time Data Streaming
- Python / C++ API

交付目标：

不同相机可以通过统一接口输出标准化空间数据。带 IMU 与不带 IMU 的设备使用统一核心接口，消费对象可以查询设备的 IMU 配置及对应数据能力。

## P1：Spatial Geometry

建立空间几何与局部地图能力。

- Plane Detection
- Obstacle Geometry
- Free Space Estimation
- 3D Bounding Geometry
- Local Spatial Map

交付目标：

开发者不再需要自行从原始点云重复实现基础几何分析和局部占据空间表达。

## P2：Ecosystem Integration

建立 AI Agent 与机器人生态适配接口。

- MCP Server / Agent Tools
- ROS2 Adapter
- Agent-oriented Spatial Schemas

交付目标：

AI Agent 和机器人系统可以通过统一适配接口查询和使用实时空间信息。

## P3：暂不定义

当前不定义后续阶段，不预设超出现有产品边界的能力扩展。

---

# 8. 核心技术原则

整个项目遵循以下原则：

### 8.1 Spatial First

所有功能围绕空间数据及其表达构建，而不是围绕某一种 AI 模型构建。

### 8.2 Hardware Independent

空间算法与具体相机硬件解耦。

### 8.3 Model Independent

不绑定 GPT、Gemini、Claude、VLA 或其他模型。

### 8.4 Robot Independent

不绑定某一种机器人结构，不假设所有机器人都使用机械臂或双足结构。

### 8.5 ROS2 Independent

核心 Spatial Engine 不依赖 ROS2，ROS2 通过 Adapter 集成。

### 8.6 Open Ecosystem

优先考虑开放的数据格式、标准坐标系和通用 API。

### 8.7 Reliability First

空间数据必须明确表达：

- Coordinate Frame
- Timestamp
- Confidence
- Validity
- Measurement Quality

不能将不可靠的深度数据当作确定的空间事实输出。

### 8.8 Focused Product Scope

当前产品范围限定为 Spatial Data、Scene Geometry 和 Local Spatial Map。

外部位姿和坐标变换仅作为输入，Ainstec 不生成机器人自身位姿或轨迹。IMU 选配仅扩展传感器数据输入，不改变上述范围。

---

# 9. 非目标（Non-Goals）

以下能力不属于当前产品范围。动态目标跟踪相关能力为当前暂缓项，不自动进入后续路线图；其余条目不属于产品方向。

1. 开发大语言模型、VLA 模型或 AI Agent。
2. 开发机器人运动规划、运动控制、操作规划或强化学习系统。
3. 开发复杂场景语义推理、通用物体身份识别或长期环境记忆。
4. 开发 SLAM、视觉或激光里程计、机器人自定位、回环、重定位或全局一致地图。
5. 开发场景重建、网格或纹理模型、数字孪生或仿真资产。
6. 开发动态目标跟踪、跨帧目标关联、目标速度或轨迹估计。
7. 开发 Isaac Sim / Isaac Lab 集成、替代品或仿真适配。
8. 绑定单一机器人厂商。

---

# 10. 产品成功标准

Ainstec 的成功不应该仅通过深度相机的分辨率、点云数量或单一算法精度衡量。

更重要的是：

### 技术指标

- 空间测量精度
- 空间数据完整率
- 端到端处理延迟
- 空间地图更新频率
- 局部地图一致性与完整性
- 多硬件数据一致性

### 产品指标

- SDK 接入复杂度
- API 稳定性
- 支持的传感器数量
- 机器人适配数量
- 第三方开发者数量
- 实际部署项目数量

最终希望达到：

开发者接入 Ainstec 后，不需要从头开发 RGB-D 数据处理、空间几何分析和局部空间表达，就可以直接使用统一的 Spatial API 构建具身智能应用。

---

# 11. 给 Codex 的项目理解要求

在参与 Ainstec 项目开发时，请始终遵循以下理解：

1. Ainstec 的长期产品目标是 Spatial Perception Infrastructure，而不是传统 3D Camera SDK。
2. Spatial Intelligence Engine 是核心软件资产。
3. Camera SDK 是底层数据接入能力。
4. Spatial API 是面向开发者的核心产品接口。
5. ROS2、MCP、Python SDK 都是外围适配层。
6. 上层 Agent 和 VLA 负责语义理解、决策与任务规划。
7. 机器人控制系统负责运动规划与执行。
8. 所有新功能都需要评估是否符合 Spatial Perception 的产品边界。
9. 不要为了实现某一个 Demo 而破坏底层架构的通用性。
10. IMU 是选配硬件能力，硬件产品分为带 IMU 和不带 IMU 两种形态；接口和算法不能默认所有设备均具备 IMU。
11. 当前核心能力仅包括 Spatial Data、Scene Geometry 和 Local Spatial Map；SLAM、机器人自定位、场景重建和动态目标跟踪不属于当前交付范围，外部位姿仅作为可选输入。

当提出技术方案时，请区分：

- 当前已经实现的能力。
- 当前正在开发的能力。
- 未来规划的能力。
- 尚未验证的技术假设。

不要把产品愿景描述成已经具备的技术能力。

---

# 最终产品定义

**Ainstec Spatial Perception Infrastructure**

A standardized spatial perception infrastructure for embodied AI.

Ainstec transforms visual sensor data into structured, queryable, machine-readable spatial information, enabling robots and AI agents to perceive and interact with the physical world through a unified spatial interface.

**中文定义：**

Ainstec 是面向通用具身智能的空间感知基础设施，通过统一的传感器接入、空间几何计算、局部空间地图和标准化 Spatial API，将真实物理世界转换为机器可理解、可查询、可计算的空间信息，为不同类型的机器人和 AI Agent 提供通用的空间感知能力。

**核心战略：**

从 3D Vision Hardware 出发，以 Spatial Intelligence Engine 为核心，通过 Spatial API 建立开发者生态，最终成为连接真实物理世界与具身智能系统的空间感知基础设施。
