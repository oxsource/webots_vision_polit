# Webots 视觉自动驾驶 Demo — 初步设计

- 状态：Draft v0.9（M2 + E1/E2 + E3.0 + E3.1 + E3.2 空场景借道绕行 + E3.3.0 动态前车跟随已完成）
- 日期：2026-11-25
- 适用环境：Webots R2025a / macOS (Apple M4) / Python 3.11+（本机 3.14.7 已验证控制器可用）

## 决策摘要（2026-11-24）

| 项 | 决策 | 说明 |
| --- | --- | --- |
| 算法路线 | **传统 CV 基线** | 当前目标是打通 client/server/控制链路；学习模型后续按需再评估 |
| 场景 | **自建平路封闭环道 + 本地化 traffic 资产** | E3.0 为同向双车道 2 × 3.5 m；Road 部件做表面/路缘，标志与停车区由 `track.json` 的 `scenery` 生成 |
| 训练环境 | **暂不搭建** | 当前不引入 PyTorch/ONNX |
| 相机 | **1280×960 @20 Hz** | E3.1/E3.2/E3.3.0 受控场景不增加双目/毫米波/激光雷达；320×240 仅用于极简冒烟验证 |
| 双车道策略 | **同向右车道起步，E3.2 空场景借道** | E3.0 不变道；E3.2 只在相邻左车道空闲、无后方来车的场景假设下绕静态障碍物 |
| 障碍物策略 | **静态检测/跟停 + 空场景借道 + 动态前车跟随** | E3.1 用颜色/尺寸 + 地面反投影；E3.2 用 `--avoid` 显式启用借道；E3.3.0 用 `--follow` 启用单目前车跟踪与保距，均不使用仿真识别真值 |
| 绕障边界 | **空场景、相邻左车道、无后/侧感知** | 前视相机确认相邻车道空闲后借用左车道，完成超车并回原车道；不宣称真实交通下的变道安全 |
| 动态跟车边界 | **同车道慢速前车、单目、保距停车** | E3.3.0 前车由场景控制器驱动；ego 只从相机观测，目标速度用间距比例律，不把单目距离变化率当前馈；不含切入/行人 |
| 阶段定位 | **AEB 的纵向跟停/前车跟随子集/演示** | 不是完整 AEB；E3.1 做静态目标跟停，E3.3.0 做同车道慢速前车保距，仍不做切入/TTC/冗余制动 |
| 传感器边界 | **≤15 m 单目足够；20–50 m/TTC 用雷达，原型已落地** | 2026-11-27 实测：单目 10–14 m MAE 0.4–1.3 m、18–28 m 2–3 m、距离率不可用；雷达融合 12–28 m 距离 MAE 0.15 m、距离率 RMSE 0.31–0.34 m/s；单前向雷达仍有弯道视场盲区 |

## 1. 目标与范围

### 1.1 目标

在 Webots 中搭建一个**以视觉为主**的闭环自动驾驶 demo：

1. `client` 负责场景、车辆模型、传感器采集与执行器下发，是一个"薄适配层"。
2. `server` 负责全部感知、决策与控制算法，输入图像 + 底盘状态，输出转向角与目标速度。
3. 车辆采用**阿克曼转向模型**，而不是差速模型。
4. 全流程可复现、可回放、可量化评测；策略接口保留，学习模型后续按需接入。

### 1.2 非目标（首期不做）

- 真实车辆/硬件在环部署。
- 完整交通规则、多车博弈、红绿灯、行人。
- 动态切入、行人、无保护变道和交通规则；E3.2 只在“空场景、相邻左车道空闲、无后方来车”的假设下借用左车道绕行；E3.3.0 只跟随同车道慢速前车，不是真实交通下的安全跟车/变道。
- 多传感器融合（毫米波雷达、激光雷达、双目）与高精地图；当前单目满足受控静态场景，触发条件见 8.3.1。
- ROS 2 / 车端中间件集成（但架构上预留替换点）。
- 训练与部署学习模型（当前不做；后续按需再开）。

### 1.3 验收标准（首期）

| 指标 | 目标 |
| --- | --- |
| 闭环 | 自建环道连续 10 圈不驶出车道 |
| 速度 | 平均 ≥ 6–8 m/s（可按场景下调） |
| 横向误差 | 有真值评测时，95 分位横向误差 ≤ 0.3 m |
| 控制频率 | 20 Hz（50 ms 一个控制周期） |
| 端到端时延 | p95 ≤ 50 ms（本机回环） |
| 故障安全 | server 被杀/断网/置信度持续过低时，车辆在 1 s 内停车 |
| 可回放 | 任一次运行可由落盘数据离线复现感知与控制输出 |
| E3.0 双车道 | 8 m/s 连续多圈、按目标车道 0 越界，不切换到相邻车道 |
| E3.1 静态障碍物 | 交通锥/静态车可检测；在 ego lane 前方跟停且 0 越界，不绕行；定位为 AEB 演示子集，不宣称完整 AEB |
| E3.2 空场景绕行 | 静态车挡道、相邻左车道空闲时借道绕行并回原车道；0 碰撞、0 驶出道路；不借对向车道 |
| E3.3.0 动态前车 | 同车道慢速前车可稳定跟踪、减速、停车并再起步；0 越界，最小检测间距保持在安全范围 |

## 2. 设计原则

这些是后续实现的硬约束，写进代码时应有对应的断言、单测或可观测指标。

1. **视觉为主**：横向控制只依赖相机；轮速、转角、IMU 仅用于速度闭环、状态滤波与评测，不参与"抄近路"式的横向控制。
2. **真值隔离**：Supervisor 读取的车辆真值仅用于评测与可视化，禁止进入 server 控制链路。
3. **同步确定性**：一个控制周期 = 一帧图像 + 一条指令，帧有自增 `seq`，服务端与客户端都可回放。
4. **安全降级**：通信超时、图像异常、置信度低时，输出"保持/减速/停车"，绝不保持高速盲开。
5. **当前只做传统 CV**：先把传统 CV + 几何控制跑通，得到基线；学习模型只保留接口，不进入首期排期。
6. **边界清晰**：client 不含感知算法，server 不直接推进仿真。

## 3. 可行性结论

### 3.1 结论

**可行**。本机已完成最小冒烟验证：Webots R2025a 在 `--batch --mode=fast` 下可正常渲染并输出相机图像，Python 控制器可读取图像、控制阿克曼车辆，回环通信与图像编解码开销远低于 50 ms 的控制预算。

### 3.2 已验证的环境事实（2026-11-24，本机实测）

| 项 | 结果 |
| --- | --- |
| Webots | R2025a，`/Applications/Webots.app` |
| 硬件 | Apple M4，macOS 24.6，arm64 |
| Python | 3.14.7（Homebrew），控制器通过 `ctypes` 加载 `libController.dylib`，不依赖特定 Python 小版本 |
| 依赖 | numpy 2.5.2、OpenCV 4.14.0 已安装；PyTorch 未安装。已验证在 Webots 控制器进程内可直接导入二者并完成 JPEG 编码 |
| 相机采集 | 320×240 冒烟原型、含 numpy/cv2 JPEG 编码，200 帧耗时 0.237 s（fast 模式，约 844 帧/s，**不是实时帧率**，仅说明渲染+取图不是瓶颈）；正式 client 使用 640×480 |
| 图像格式 | `Camera.getImage()` 返回 `w*h*4` 字节，即 **BGRA**（320×240 时为 307200 字节） |
| 相机朝向 | 默认朝 **+X**；图像右侧对应车身 **-Y**（实测：+Y 处物体出现在图像左侧） |
| 车辆控制 | `Car`（继承 `AckermannVehicle`）配合 `vehicle.Driver`：`setSteeringAngle(rad, 正=右)`、`setCruisingSpeed(m/s)` |
| 车辆设备 | 驱动电机 `left_front_wheel` / `right_front_wheel` / `left_rear_wheel` / `right_rear_wheel`；前轮转向电机 `left_steer` / `right_steer`；各轮 `*_sensor`、`*_brake` |
| JPEG 开销 | 320×240 编码 0.81 ms / 解码 0.49 ms；640×480 1.66 / 1.32 ms；1280×720 4.95 / 4.16 ms（随机噪声图，属最坏情况） |
| 依赖下载 | R2025a 安装包内除模板外未附带 `.proto` 源文件，样例世界通过 `EXTERNPROTO` 指向官方 URL；首次打开需联网（之后走缓存）。本 demo 已将车辆依赖本地化 |
| M0 链路实测 | 640×480 @20 Hz：server 处理 p50 ≈0.7–1.1 ms / p95 ≈1.0–1.5 ms，RTT 0.9–1.6 ms；杀 server 后约 1 s 内降级停车；server 重启或晚启动均可重连 |
| M1 闭环实测 | 5 m/s、realtime：3.363 圈 / 787.7 m，GT 横向误差 p95 0.553 m、0 越界；感知+控制 p95 5.13 ms；19.14 Hz；弯道单边检测置信度约 0.55 |
| M2 闭环实测 | 8 m/s、realtime：10.83 圈 / 2537.8 m，GT 横向误差 p95 0.410 m、最大 0.490 m、0 越界；19.0 Hz；感知+控制 p95 6.11 ms；弯道 restart 后恢复；400 帧回放偏差 0 |
| E3.0 双车道实测 | 8 m/s、fast：11.435 圈 / 2678.54 m，按右车道 GT 平均 0.147 m、p95 0.444 m、最大 0.528 m、0 越界；auto 6736 / degraded 80 / stop 0；server p95 4.04 ms |
| E3.1 静态障碍物实测 | 车辆/交通锥挡道 8 m/s smoke：`follow` 后 `stop` 锁存，car/cone 均被检测，0 越界；无障碍 smoke 仍 0 false obstacle |
| E3.2 空场景绕行实测 | 8 m/s fast：2.05 圈 / 480.3 m，2 次借道完成，0 驶出道路；最近横向间距 2.48 m；server p95 8.25 ms；400 帧避障回放 0 偏差 |
| E3.3.0 动态前车实测 | 5 m/s：1.433 圈 / 335.69 m；8 m/s：1.427 圈 / 334.17 m；各 1 次 hold/resume；最小检测间距 10.63–10.72 m；0 越界；server p95 5.79–5.84 ms |

### 3.3 重要工程事实与约束

1. **`SimpleVehicle` 不能直接配 `vehicle.Driver`**：它只提供阿克曼转向关节和外形，没有轮驱电机与制动器；`Car` 才会生成 `axisDevices*`（轮电机、编码器、制动）以及 `customData`，`Driver` 库依赖这些。因此自定义车辆应**继承 `Car`**。
2. **proto 本地化**：为保证离线可复现，`client/protos/` 中应固化 `AckermannVehicle.proto`、`VehicleWheel.proto`、`VehicleLights.proto`、`Car.proto` 及 `VisionCar.proto`，并改用相对路径 `EXTERNPROTO`。轨道可只用内置节点（`Solid`/`Box`/`Shape`）搭建，避免其他外部依赖。
3. **多实例端口**：若本机已有 Webots 在运行，默认 1234 端口会被占用，需要 `--port=<n>`。这与本 demo 业务端口（建议 8765）无关。
4. **Python 版本**：当前 CV 基线无需 PyTorch，仿真控制器与 server 都可用系统 Python 3.14（已验证 numpy/cv2 可用）。若后续引入学习模型，再单独建 3.11/3.12 venv 训练并导出 ONNX。
5. **fast 模式不是实时**：算法评估用 `--mode=realtime`；`--mode=fast` 仅用于批量采数、回归和快速冒烟。
6. **R2025a 项目结构**：world 需放在项目根目录的 `worlds/` 下，项目根需有 `webots.yaml`；否则 Webots 找不到 `controllers/`，会静默改用 `<generic>` 控制器（实测踩过）。`client/` 必须按此结构组织。
7. **速度单位边界**：`vehicle.Driver.setCruisingSpeed()` / `getCurrentSpeed()` 使用 **km/h**，协议、server 与所有算法统一使用 **m/s**；client 必须在边界做 `×3.6` / `÷3.6`（已由 `client/controllers/autopilot/units.py` 与单测锁定）。

### 3.4 主要风险

| 风险 | 影响 | 对策 |
| --- | --- | --- |
| 首次运行需要下载 proto/资源 | 离线环境无法启动 | 固化本 demo 所需 proto 与贴图；轨道用内置节点 |
| BGRA 与 BGR 混淆 | 颜色阈值/车道线识别异常 | 控制器入口统一做 BGRA→BGR，并加一帧颜色单测 |
| 转向与图像左右符号不一致 | 闭环反向震荡 | 单测锁定符号约定（见 8.2），直线/单弯道先验验证 |
| 同步阻塞导致仿真变慢 | 体验差、评测失真 | 先做同步基线；后续改为异步 + 最新指令 + 看门狗 |
| IPM 依赖平路假设 | 坡道/大曲率下误差变大 | 首期平路赛道；大曲率用近场拟合与低阶多项式 |
| 学习模型分布漂移（后续阶段） | 闭环驶出赛道 | 若启动：DAgger 式补采恢复数据；输出限幅 + 置信度门控 + 传统算法兜底 |
| 障碍物颜色/尺寸约定 | 换车色/光照/材质时漏检 | E3.1 用场景约定验证链路；后续换学习检测/深度传感器并保留同一 `ObstacleObservation` 接口 |
| 变道后方盲区 | E3.2 借道时无法感知后车 | 仅在空场景假设下启用 `--avoid`；真实变道前必须补后/侧相机或雷达，并保留保守停车兜底 |
| 单目距离噪声/前车遮挡车道线 | E3.3.0 距离变化率噪声大，近距离跟车时前车遮挡部分白线 | 控制只用间距比例律；距离取短时中值；最小间距 10 m、时距 1.5 s；E3.3.0 8 m/s 实测 0 越界 |

## 4. 总体架构

### 4.1 进程与数据流

```text
client (Webots 进程)                                   server (Python 进程)
┌──────────────────────────────┐  frame（JPEG + 状态）  ┌──────────────────────────────┐
│ track.wbt / track_obstacle  │ ─────────────────────► │ 解码 → 感知(车道 + 障碍物)   │
│ VisionCar（Car/Ackermann）   │                        │      → 决策(限速/安全)       │
│ Camera / GPS / IMU / 轮速    │ ◄───────────────────── │      → 控制(纯跟踪/PID)      │
│ autopilot.py                 │  control（转向/速度）  │      → 日志/回放/指标        │
└──────────────────────────────┘  20 Hz，同步一问一答   └──────────────────────────────┘
```

client 内：相机与底盘状态进入控制器，控制器编码后经 TCP 发给 server，收到指令后通过 `vehicle.Driver` 下发；相机、传感器、执行器都在同一个 Webots 机器人节点内。

### 4.2 职责边界

| 模块 | 负责 | 不负责 |
| --- | --- | --- |
| `client` | 场景与车辆、传感器采样、图像编码、协议收发、指令限幅与执行、故障降级 | 车道/障碍物检测、轨迹规划、参数整定 |
| `server` | 图像解码、车道/障碍物感知、状态滤波、横向/纵向控制、跟停/安全策略、日志与评测 | 推进仿真、直接访问 Webots API、读取障碍物场景真值 |
| `docs` | 设计、协议、调参记录、实验结论 | — |

### 4.3 同步策略

首期采用**同步请求-响应**：

1. 每 50 ms（20 Hz）client 发送一帧 `frame`，携带图像与底盘状态。
2. server 在同一条连接上返回 `control`。
3. client 应用指令，继续推进物理步。
4. 单次回复超过 250 ms：保持上一条转向指令，目标速度线性收敛到 0；累计 1 s 无有效回复：保持最后转向、制动停车。一次超时不立即断开 socket，使用单帧在途等待，避免录制/短卡顿触发重连风暴。

同步模型简单、可复现，且 20 Hz 下 50 ms 预算足够。若后续 server 算法变重（分割网络），再改为异步：client 持续以最近一次有效指令行驶，server 返回时按 `seq` 丢弃过期结果。

### 4.4 目录规划

```text
one/
├── client/
│   ├── webots.yaml                   # R2025a 项目标记（必需）
│   ├── worlds/track.wbt              # 无障碍基础世界，由 tools/gen_track.py 生成
│   ├── worlds/track_obstacle*.wbt    # E3.1/E3.2 静态障碍物场景，由 scenario 生成
│   ├── worlds/track_dynamic_lead.wbt # E3.3.0 动态前车场景，由 scenario 生成
│   ├── protos/                       # 本地化的车辆依赖
│   │   ├── AckermannVehicle.proto
│   │   ├── Car.proto
│   │   ├── VehicleWheel.proto        # tireAppearance 改为纯 PBR，去掉贴图依赖
│   │   ├── VehicleLights.proto
│   │   ├── VisionCar.proto           # 继承 Car，挂相机/GPS/IMU/Gyro
│   │   ├── road/                     # Road/StraightRoadSegment/CurvedRoadSegment
│   │   ├── traffic/                  # 交通标志/ParkingLines/TrafficCone
│   │   ├── appearances/              # Asphalt/Pavement
│   │   ├── geometries/               # Extrusion/TexturedParallelepiped
│   │   └── street_furniture/         # Fence（CrashBarrier 依赖）
│   ├── controllers/autopilot/
│   │   ├── autopilot.py              # 采样 + 通信 + Driver 执行 + 降级
│   │   ├── protocol.py               # 与服务端一致的帧编解码
│   │   └── units.py                  # km/h ↔ m/s 边界换算
│   ├── controllers/lead_car/
│   │   └── lead_car.py               # E3.3.0 场景前车轨迹控制器
│   └── config/client.json
├── track/track.json                  # 赛道参数唯一来源（世界与 GT 共用）
├── track/scenarios/                  # E3.1/E3.2 静态、E3.3.0 动态场景（只用于生成世界）
├── tools/gen_track.py                # 从 track.json + 可选 scenario 生成 .wbt
├── server/
│   ├── config.json
│   ├── src/
│   │   ├── main.py                   # TCP 服务入口（装配）
│   │   ├── protocol.py               # 帧协议
│   │   ├── pipeline.py               # 薄编排：感知→决策→控制 + 安全门控
│   │   ├── faults.py                 # 故障注入（blur/noise/.../freeze）
│   │   ├── teleop.py                 # 终端命令遥控 / 模式切换
│   │   ├── common/safety.py          # clamp / rate_limit 工具
│   │   ├── perception/               # 感知处理层
│   │   │   ├── lanes.py              # 地面 BEV + 车道拟合
│   │   │   ├── obstacles.py          # 颜色检测 + 地面反投影
│   │   │   ├── tracking.py           # 目标关联 + 距离中值/滚动变化率
│   │   │   └── radar.py              # 雷达+相机融合（纵向雷达/横向相机）
│   │   ├── decision/                 # 决策层
│   │   │   ├── avoidance.py          # E3.2 空场景借道状态机
│   │   │   ├── following.py          # E3.3.0 前车保距/停车/再起步
│   │   │   ├── lanes.py              # 控制车道仲裁 + 借道后 handover + 车道丢失
│   │   │   ├── obstacle_gate.py      # E3.1 静态障碍物跟停/减速 + stop 锁存
│   │   │   └── safety_gate.py        # 计时安全门控（冻结帧/超速/漂移/低置信）
│   │   ├── control/                  # 控制/输出层
│   │   │   ├── pure_pursuit.py       # Pure Pursuit + 曲率限速
│   │   │   └── types.py              # Control / TeleopCommand 输出类型
│   │   └── eval/                     # 评测（仅主程序/tools 用，不进控制）
│   │       ├── track.py              # 中心线几何 + GT 投影（仅评测）
│   │       └── logger.py             # JSONL/预览/叠加图/指标
│   ├── tools/replay.py               # 回放回归
│   ├── tools/perception_audit.py     # 单目/雷达离线审计
│   ├── tests/                        # 180 个单测
│   └── requirements.txt
├── docs/
│   ├── design.md                     # 本文
│   ├── e3_obstacle_avoidance.md      # E3 双车道/障碍物设计
│   ├── perception.md                 # 感知契约与能力矩阵
│   ├── perception_audit.md           # 单目/雷达实测报告
│   ├── radar_fusion.md               # 雷达融合设计与结果
│   └── prototypes/camera_smoke/      # 最小相机冒烟工程
├── Makefile                          # check/smoke/regression/demo
└── README.md                         # 运行说明
```

> 说明：`protocol.py` 首期可在两端各放一份（字段与魔数版本一致），由单测保证一致；后续可抽成独立小型包。

### 4.5 技术栈

| 层 | 选型 | 理由 |
| --- | --- | --- |
| 仿真 | Webots R2025a | 已具备阿克曼车辆、相机、物理与场景编辑 |
| client 控制 | Python 3.14（系统解释器）+ `vehicle.Driver` | 控制器 API 简单；高层速度/转向接口已验证 |
| server | Python + numpy + OpenCV（基线可用 3.14；学习阶段单独 3.12 venv） | 迭代快；传统 CV 生态成熟 |
| 传输 | 原生 TCP + 长度前缀 + JSON 头 + JPEG | 零额外依赖、易调试；后续可换 gRPC/ZeroMQ |
| 学习（暂不引入） | 后续如需要：PyTorch 训练 → ONNX Runtime 推理 | 当前 CV 路线不安装；训练与部署解耦 |
| 评测 | Supervisor + JSONL/CSV | 与业务链路隔离，可离线复算 |

## 5. 仿真端设计（client）

### 5.1 场景

当前使用自建的**平路封闭环道** `stadium_v2`。几何参数只写在 `track/track.json`，`tools/gen_track.py` 生成 `client/worlds/track.wbt`，server 用同一份 JSON 计算评测真值。E1/E2 升级了道路表面和路边环境；E3.0 把单车道改为同向双车道，并保留平路、环道和 20 Hz 控制周期。

| 参数 | 值 | 说明 |
| --- | --- | --- |
| 形状 | 体育场形 | 两条直道 + 两个半圆 |
| 直道长度 | 70 m | 圆心距 |
| 中心线半径 | 15 m | 弯道曲率限速按 `lat_accel_max=5.0` |
| 中心线单圈长度 | 234.25 m | `2×70 + 2π×15`，用于跨车道进度和圈数 |
| 车道数 | 2 | 同向双车道，索引 0 = 最右侧 |
| 车道宽 | 3.5 m | 道路净宽 7.0 m；右/左车道中心相对道路中心线 `-1.75 / +1.75 m` |
| 标线宽度 | 0.18 m | 外侧白色实线；中心白色虚线，默认 3 m 线段 / 6 m 间隔 |
| 地面 | 120 m × 60 m | 深绿草地色薄 `Box`，作为物理地面 |
| 道路表面 | 4 段 Road PROTO | 2 段直路 + 2 段半圆，宽 7.4 m（7.0 m 车道 + 2×0.2 m 路肩），两侧 0.8 m 人行道 |
| 路边 | 4 个交通标志 + 停车区 | Stop/SpeedLimit/Caution/Yield，位置由 `scenery.signs` 按弧长/左右侧生成；内场 3 个停车位和 3 辆静态 Car |
| 起点 | 右车道中心 `(-20, 13.25)`，朝向 +X | 顶边直道中段，零速起步 |

- 外侧标线位于道路中心线 `±3.5 m`，中心虚线位于 `0 m`；车道中心不画线。标线仍由约 0.9 m 间距的白色 `Box` 段拼接，略高于地面（11 mm 中心、20 mm 厚），避免 z-fighting，且不需要外部纹理。
- `track.json` 的 `scenery.road.center_line` 控制中心虚线 `dash/gap`；E3.0 中车辆从右车道中心起步，`start_lane=0`。生成器和 `Track`/`TrackEvaluator` 共用同一套车道偏移，避免世界和 GT 不一致。
- 道路使用本地化的 `StraightRoadSegment` / `CurvedRoadSegment`（以及 `Road`、`Asphalt`、`Pavement` 和纹理），不依赖 `webots://projects/...`。本机安装只有模板 PROTO，样例世界首次打开需联网；本地化后世界可离线加载。
- 人行道使用 `Pavement { colorOverride 0.35 0.35 0.35 }` 压暗。实测默认浅色人行道会进入白色车道掩码，导致置信度降到约 0.49、出现 21 帧越界；调暗后恢复到约 0.79、0 越界。更换路缘/人行道材质时需保持亮度低于 `lane.value_min`。
- 交通标志和 E1/E2 的停车区静态车辆仍只做场景。E3.1 通过独立的 `track_obstacle*.wbt` 场景加入可检测的静态车/交通锥；E3.2 增加 `track_obstacle_avoid.wbt`（静态车挡右车道、左车道空）；E3.3.0 增加 `track_dynamic_lead.wbt`（前车巡航/停车/再起步）。切入、行人、交通灯、斑马线和无保护变道留到 E3.3.1+。
- E3.0 的 `LaneDetector` 只跟踪 ego lane 的两条边界，不要求同时识别三条线。车辆从右车道中心起步时，右侧实线始终可见，左侧中心虚线可能处于虚线间隙；逐行跟踪、0.5 s 记忆和单边推断负责跨过间隙。
- 为避免起步时把唯一可见的一条线误认为对侧边界，`LaneDetector` 增加 `start_centered=True` 的初始先验（车辆在车道中心附近）。该先验只在首帧使用；若首帧拟合失败，下一帧回到 bootstrap。弯道冷启动仍使用原有 bootstrap，E3.0 的 60 s 长跑验证了它不会在弯道切换到相邻车道。
- 相机视野内同时可见两侧边线时用双边拟合；弯道内侧边线可能移出视野，此时用"单边 + 3.5 m 车道宽先验"推断中心线。`line_bias` 继续使用 0.17 m，但 3.5 m 车道和中心虚线是新组合，后续换场景时需要重新核对。
- 后续再增加 `city_demo.wbt`（复用官方 `city.wbt`）作为鲁棒性测试；它依赖较多外部资源，不纳入首期验收。`scenery` 已把标志和停车区位置放进 `track.json`，后续可复用为标志/车辆识别标签。

### 5.2 车辆

`VisionCar.proto` 继承 `Car`（即继承 `AckermannVehicle`），关键参数建议：

| 参数 | 建议值 | 说明 |
| --- | --- | --- |
| `wheelbase` | 2.6 m | 控制模型与仿真一致 |
| `trackFront` / `trackRear` | 1.55 m | 常规乘用车 |
| `minSteeringAngle` / `maxSteeringAngle` | ±0.6 rad | 与控制器限幅一致 |
| `type` | `"propulsion"` | 后驱；四驱也可，首期后驱更接近乘用车 |
| `time0To100` | 8 s | 决定轮电机加速度与最大转速 |
| `maxVelocity` | 30 m/s | demo 远低于此值 |
| `supervisor` | `FALSE` | 控制车不需要真值权限 |
| 质量 | ≈ 900 kg | 自定义 `physics` |
| 相机 | 640×480，`fieldOfView` 1.2，`near` 0.1，`far` 120 | 车头前保险杠上方，约 0.20 rad 低头；首期关闭 `noise` 与 `motionBlur`，鲁棒性测试再打开 |
| 其他传感器 | GPS、InertialUnit、四轮 PositionSensor | 速度闭环与日志；不参与横向控制 |

相机安装（已按 R2025a 实测校准）：

```text
Pose {
  translation 3.2 0 0.9
  rotation    0 1 0 0.20       # 实测：绕 +Y 正角度为低头
  children [ Camera {
    name "camera"
    width 640
    height 480
    fieldOfView 1.2
    near 0.1
    far 120
  } ]
}
```

- 车辆前向为 +X、左侧为 +Y、上为 +Z。
- 相机默认朝 +X，无需绕 Z 旋转。
- 图像列 `u` 向右增大，对应车身 **-Y**；即图像左侧 = 车辆左侧。
- 相机离地高度为 `0.4（Robot 平移）+ 0.9（Pose）= 1.3 m`；server 的相机模型按 `mount_x 3.2 / mount_z 1.30 / pitch 0.20 / fov 1.2 / 640×480` 反投影地面。M1 已把预测的边线投回实拍图像核对；E3.0 又把 ego lane 的 ±1.75 m 边界投回双车道画面确认。

相机、GPS、IMU 放进 `Car` 的 `extensionSlot`（它最终是 Robot 的子节点，`getDevice()` 按名字即可访问）。不要覆盖 `Car` 生成的 `customData` 与 `axisDevices*`，否则 `vehicle.Driver` 初始化会失败。

### 5.3 控制器主循环

```python
# client/controllers/autopilot/autopilot.py（示意）
import time
import numpy as np
import cv2
from vehicle import Driver

driver = Driver()
cam = driver.getDevice("camera"); cam.enable(50)          # 20 Hz
gps = driver.getDevice("gps"); gps.enable(50)
imu = driver.getDevice("inertial unit"); imu.enable(50)

sock = connect_and_handshake("127.0.0.1", 8765)

cmd = Control(steer=0.0, speed=0.0, brake=1.0)             # 初始停车
last_ok = 0.0
tick = 0

while driver.step() != -1:                                  # basicTimeStep = 10 ms
    tick += 1
    if tick % 5 != 0:                                       # 每 5 个物理步 = 50 ms
        continue

    raw = cam.getImage()                                    # BGRA
    bgra = np.frombuffer(raw, np.uint8).reshape(cam.getHeight(), cam.getWidth(), 4)
    bgr = bgra[..., :3]
    ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])

    state = {
        "v": driver.getCurrentSpeed(),
        "steer": driver.getSteeringAngle(),
        "sim_time": driver.getTime(),
    }
    try:
        send_frame(sock, jpg.tobytes(), state, timeout=0.01)
        cmd = recv_control(sock, timeout=0.05)
        last_ok = time.monotonic()
    except TimeoutError:
        age = time.monotonic() - last_ok
        cmd = degrade(cmd, age)                              # 0.5 s 内收敛到停车

    # 防御性限幅，即使 server 出错也不会打满方向盘
    driver.setSteeringAngle(float(np.clip(cmd.steer, -0.6, 0.6)))
    # 协议/算法用 m/s，Webots Driver 用 km/h
    driver.setCruisingSpeed(mps_to_kmh(max(0.0, min(cmd.speed, 15.0))))
    driver.setBrakeIntensity(float(np.clip(cmd.brake, 0.0, 1.0)))
```

注意：

- `basicTimeStep = 10 ms`，与官方车辆示例一致；控制周期 50 ms，相机 20 Hz。
- 起步时 `brake=1.0`，收到第一条有效指令后释放。
- 所有限幅在 client 再做一次（纵深防御），但**参数真源在 server**。

### 5.4 故障与降级

| 故障 | 行为 |
| --- | --- |
| 启动时连不上 server | 保持停车并指数退避重连 |
| 单次回复 > 250 ms | 保持上一条转向，速度目标线性降到 0 |
| 连续 1 s 无有效回复 | 目标速度 0、制动 1.0、保持最后转向 |
| 图像异常（全黑/尺寸不符/编码失败） | 不上传该帧，按超时处理并计数 |
| 指令越界/NaN | 丢弃，回退到安全指令并记录 |

### 5.5 评测真值（M1 实现，E3.0 按车道扩展）

M1 不启动 Supervisor。client 在每帧 header 中已上报 GPS 与 IMU 航向；server 在**控制指令计算并发送之后**，才把 GPS 传给 `TrackEvaluator`，用 `track/track.json` 计算横向误差、进度与圈数，只写入 `control.jsonl` 和 `metrics.json`：

- 控制链路只使用图像 + `v/steer/yaw_rate`，不使用 GPS/IMU 航向；
- 真值计算顺序（先发控制、后算 GT）是刻意的，避免后续把真值误接进策略；
- E3.0 的 `TrackEvaluator` 使用道路中心线计算进度/圈数，使用目标车道中心线计算横向误差；`lane_index`、`lane_offset_m`、`lane_width_m` 和 `off_lane_threshold` 写入日志与 `metrics.json`；
- 双车道 3.5 m 车道的默认越界阈值为 `1.75 - 0.95 = 0.80 m`；日志同时保留 `e_road` 作为道路级诊断，避免把“偏离目标车道”和“驶出道路”混为一谈；
- 后续如需更严格的隔离，可改为 world 内独立 Supervisor 以 10 Hz 记录位姿，server 完全接触不到。

## 6. 通信协议

### 6.1 传输

- TCP，`127.0.0.1:8765`（可配置），单连接，开启 `TCP_NODELAY`。
- 所有整数字段使用大端（网络字节序）。
- 一帧一请求的同步模式；每帧最大 2 MB，超出直接断开（防错误帧拖死内存）。
- 协议版本 `u16`，server 拒绝不兼容版本并返回 `error`。

### 6.2 帧格式

```text
偏移  长度  字段
0     4     magic = "VAW1"（ASCII）
4     2     version（首期 1）
6     2     type（1=hello, 2=frame, 3=control, 4=reset, 5=error, 6=hello_ack）
8     4     seq（请求自增；响应回填同一 seq）
12    4     header_len（JSON UTF-8 字节数，大端）
16    4     payload_len（二进制负载字节数，大端）
20    header_len  header（JSON，UTF-8）
20+header_len  payload_len  payload（frame 时为 JPEG；其他消息通常为空）
```

### 6.3 消息

**hello（client → server）**

```json
{
  "proto": 1,
  "client": "webots-R2025a",
  "track": "stadium_v2",
  "vehicle": {"wheelbase": 2.6, "max_steer": 0.6, "max_speed": 15.0},
  "camera": {"w": 640, "h": 480, "fov": 1.2, "enc": "jpeg", "q": 80},
  "control_hz": 20
}
```

**hello_ack（server → client）**：返回本次运行的配置与参数，便于不重启仿真调参。

```json
{"ok": true, "run_id": "20261124-153000", "speed_limit": 8.0, "mode": "auto"}
```

**frame（client → server）**

```json
{
  "sim_time": 12.34,
  "v": 7.82,
  "steer": -0.03,
  "yaw_rate": 0.21,
  "gps": [12.0, 4.5, 1.57],
  "enc": "jpeg"
}
```

`gps` 只用于日志与诊断，不参与控制。

**control（server → client）**

```json
{
  "seq": 128,
  "mode": "auto",
  "steer": -0.12,
  "speed": 7.5,
  "brake": 0.0,
  "confidence": 0.92,
  "debug": {"e": -1.62, "psi": -0.457, "kappa": -0.075, "lookahead": 7.75}
}
```

- `steer`：rad，**正=右**（Webots 约定）。
- `speed`：m/s，目标巡航速度。注意 `vehicle.Driver` 内部用 km/h，client 负责换算。
- `brake`：0–1，仅安全/急停使用，正常由 `setCruisingSpeed` 闭环。
- `mode`：`auto` / `degraded` / `stop`。

### 6.4 时延预算（20 Hz，50 ms）

| 阶段 | 预算 | 依据 |
| --- | --- | --- |
| 相机取图 + BGRA→BGR | 1–2 ms | 实测取图不是瓶颈 |
| JPEG 编码 | 1–2 ms | 实测 640×480 约 1.7 ms |
| TCP 回环（含拷贝） | < 1 ms | 本机回环 |
| JPEG 解码 | 1–2 ms | 实测约 1.3 ms |
| 车道检测 + 控制 | 3–6 ms | E3.2 实测 server p95 8.25 ms（双车道检测 + 障碍物检测 + 避障）；E3.3.0 p95 5.79–5.84 ms |
| 障碍物检测 | 1–2 ms | 图像颜色掩码 + 连通域；与车道检测共享 BEV 布局 |
| 合计 | < 25 ms | 留 2× 余量 |

超过预算时记录各阶段耗时，先定位再优化（降分辨率、ROI、抽帧、异步）。

## 7. 服务端设计（server）

### 7.1 模块与接口

```python
@dataclass
class VehicleState:
    v: float
    steer: float
    yaw_rate: float = 0.0
    sim_time: float = 0.0

@dataclass
class LaneObservation:
    valid: bool
    e: float        # 参考点处的车道中心横向偏移（m），正=中心在车辆左侧
    psi: float      # 参考点处航向偏差（rad），正=车道朝左
    kappa: float    # 曲率（1/m）
    confidence: float
    reference_x: float = 7.0
    def y_at(self, x): ...   # 二次局部模型，供 Pure Pursuit 取前视点

@dataclass
class ObstacleObservation:
    kind: str
    forward: float   # 地面接触点纵向距离（m）
    lateral: float   # +Y 左
    width: float
    confidence: float

class Perceiver(Protocol):
    def detect(self, bgr: np.ndarray, sim_time: float | None) -> LaneObservation: ...

class ObstaclePerceiver(Protocol):
    def detect(self, bgr: np.ndarray, sim_time: float | None) -> list[ObstacleObservation]: ...

class Policy(Protocol):
    def act(self, obs: LaneObservation, state: VehicleState,
            target_speed: float, dt: float,
            lateral_offset: float = 0.0) -> PolicyOutput: ...
```

- **`e` 是参考点（默认前方 7 m）处的中心偏移，不是后轴处的横向误差。** 在 15 m 半径弯道上，把曲线模型从 7 m 外推回后轴在数值上不稳定；7 m 前视偏移更接近相机可观测范围，也正好是 Pure Pursuit 的输入。
- 局部车道模型固定为 `y(s) = e + tan(ψ)(s-reference_x) + 0.5κ(s-reference_x)²`，`y` 正方向为车辆左侧。
- `Perceiver` 首期实现 `LaneDetector`；`ObstaclePerceiver` 首期实现 `ObstacleDetector`。E3.1 只把它们的结果交给 Pipeline 的路径门控/跟停；E3.2 增加 `AvoidancePlanner`（cruise → shift → pass → return）；E3.3.0 增加 `ObstacleTracker` 和 `LeadFollower`，仍不引入完整 WorldModel。
- E3.2 额外运行一个目标车道 `LaneDetector`：主检测器跟踪右车道，目标检测器以 `initial_offset=+3.5 m` 跟踪左车道。借道时用目标车道模型加相对偏移，避免跨中心虚线时主模型抖动。
- E3.3.0 的 `ObstacleTracker` 按 kind + 前向/横向门限关联检测，距离取最近 5 帧中值，距离变化率取 0.8 s 最小二乘斜率；`LeadFollower` 只用 `v_target = k × (gap - desired)` 的间距比例律，避免把噪声较大的单目距离变化率作为前馈。
- 障碍物观测统一使用 `kind/forward/lateral/width/confidence`，横向 `+Y` 左；路径门控和日志不依赖具体颜色。
- `Policy` 首期 `PurePursuitPolicy`，增加可选的 `lateral_offset` 输入；学习阶段可新增 `EndToEndPolicy`，仍走同一安全层。
- 所有策略输出都经过 `safety.clamp()`：转向限幅、转向/速度速率限制、曲率限速、置信度门控。

### 7.2 主循环

```python
while conn.open():
    seq, header, jpeg = recv_message(conn)
    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    ctrl = pipeline.step(frame, header, teleop.snapshot())
    send_control(conn, seq, ctrl)
    gt = evaluator.update(*header["gps"][:2])   # 仅日志/评测，不进入控制
    logger.log(seq, header, ctrl, latency, gt)
```

`pipeline.step()` 内部按 `teleop.mode` 选择 auto（感知 + Pure Pursuit）或 manual（直通转向/速度）。单连接、单线程阻塞循环即可；M1 实测感知 + 控制在 p95 约 5 ms，不需要线程池。

### 7.3 日志、回放与调参

- 每次运行创建 `server/artifacts/run_<timestamp>/`（gitignore）：
  - `control.jsonl`：每帧 `seq`、输入状态、感知结果、控制输出、server 时延、GT 横向误差/圈数。
  - `latest.jpg`：最新回传画面（默认每 5 帧）。
  - `frames/`：保存 client 原始 JPEG（默认每 20 帧；`--record-all` 时每帧，`--record-max` 限制数量）。保存原始字节而不是重编码图，保证回放像素完全一致。
  - `overlays/`：车道 BEV、掩码、拟合中心线、`e/ψ/κ/confidence` 叠加图（默认每 10 帧）。
  - `metrics.json`：帧数、有效帧率、模式计数、置信度分位、server 时延 p50/p95、GT 横向误差/圈数、障碍物统计、避障起止和最小近距横向间距。
- `control.jsonl` / 图片落盘由后台写线程完成（trace 和媒体分开）；控制回包先发送，录制/磁盘卡顿不阻塞下一帧控制。
- GT 只由 `track/track.json` 与 GPS 计算，用于评测；不进入感知、策略或安全门控。
- `server/tools/replay.py --run <dir>`：逐帧重跑当前感知/策略，与 `control.jsonl` 的在线输出比较；`replay_report.json` 记录最大偏差、超差帧数和是否通过。回归采集需从 run 第一帧开始且连续（`--record-all`），否则检测器历史状态不一致。M2 实测 400 帧连续回放，所有字段最大偏差 0.000000。
- 调参顺序：相机安装/外参 → BEV 范围 → 白色阈值 → 拟合窗口 → 纯跟踪前视距离 → 限速策略 → 安全阈值。每次只改一组参数，并保留对照运行。

### 7.4 测试

`server/tests` 共 180 个用例：

| 层级 | 内容 |
| --- | --- |
| 协议/单位 | 编解码、非法长度/版本、两端协议一致性、m/s ↔ km/h |
| 几何 | 环道长度/位姿/曲率、GPS 最近点投影、左右符号、圈数解包 |
| 车道拟合 | 直线居中/偏移、15 m 圆弧（`e/ψ/κ`）、单边缺失推断、无车道失效、合成 BEV 行跟踪、双车道线跟踪 |
| 控制 | 直线回正、左偏产生 Webots 负转向、前视距离随速度、曲率限速、低置信降速、转向速率限制 |
| 管线 | manual 限幅、零速停车、无帧停车、auto 生效、车道丢失停车、持续低置信 0.6 s 停车 |
| 故障 | 注入器（blur/noise/darken/occlude/black/missing/freeze）、调度、冻结帧、丢帧周期 |
| 链路回退 | client 超时保持最后转向、降速、1 s 停车；不因单次晚回复重连 |
| 安全门控 | 横向漂移、超速、冻结帧（stale）、低置信、车道丢失、障碍物跟停/锁存 |
| 车道仲裁 | 车道选择与 path offset、借道后 handover 稳定帧回主检测器、目标车道丢失/无车道停车、handover 计数重置 |
| 离线回放 | 头部重建、目标速度传播、字段对比与容差 |
| SR 场景流 | trace→scene.json：世界坐标换算、雷达世界点、轨迹/道路边界、帧拷贝、stride |
| 世界生成 | 中心线黄/边界线白、抑制 Road PROTO 默认白线、标线无镜面高光 |
| 障碍物 | 图像颜色检测、底部中心反投影、车道走廊门控、减速曲线、stop 锁存、感知错误停车 |
| 避障 | 相邻车道占用/过近不启动、offset 限速爬升、通过后回原车道、目标车道丢失停车、借道后 handover、相邻车道物理间距门控 |
| 动态跟车 | 目标关联/新目标、超时删除、滚动距离变化率、时距目标速度、停车/再起步滞回、近距离丢失停车、相邻目标忽略 |
| 闭环 | 5 m/s 连续 3 圈不越界；断连 1 s 内停车；弯道 restart 后恢复；8 m/s 单车道连续 10.8 圈；E3.0 双车道 8 m/s 连续 11.4 圈；E3.1 静态障碍物跟停；E3.2 空场景借道；E3.3.0 动态前车跟停/再起步（Webots 实测，见第 10 节） |

## 8. 模型与算法

### 8.1 算法总览

| 环节 | 输入 | 输出 | 首期实现 |
| --- | --- | --- | --- |
| 感知 | 单帧 BGR 图像 | 前视横向偏移 `e`、航向偏差 `ψ`、曲率 `κ`、置信度 | 地面 BEV + 白色阈值 + 多项式拟合 |
| 决策 | 感知结果、当前速度 | 目标速度、模式（auto/degraded/stop） | 曲率限速 + 置信度门控 |
| 横向控制 | `e`、`ψ`、`κ`、`v` | 前轮转角 `δ` | Pure Pursuit（Stanley 备选） |
| 纵向控制 | 目标速度、当前速度 | 速度指令/制动 | `Driver.setCruisingSpeed()` |
| 安全 | 所有中间量 | 限幅后的指令 | 限幅、速率限制、超时/置信度门控 |

### 8.2 车辆运动学（Ackermann / 自行车模型）

符号：轴距 `L`，前轮转角 `δ`，纵向速度 `v`，航向 `θ`，曲率 `κ`。

```text
转弯半径        R = L / tan(δ)
偏航角速度      θ̇ = v / R = v·tan(δ) / L
曲率            κ = tan(δ) / L ≈ δ / L   （小角度）
横向加速度      a_y = v²·κ
曲率限速        v_max(κ) = sqrt(a_y_max / |κ|)
```

**符号约定（必须单测锁定）**

| 量 | 约定 |
| --- | --- |
| 世界/车身坐标 | +X 前、+Y 左、+Z 上（右手系，与 ISO 8855 一致） |
| 内部前视横向偏移 `e` | 正 = 车道中心在车辆左侧（参考点 7 m） |
| 内部航向误差 `ψ` | 正 = 车道方向相对车头向左偏 |
| Webots 转向指令 | 正 = 向右（`wbu_driver_set_steering_angle` 的约定） |
| 边界换算 | `steer_webots = -δ_iso` |

建议单测：目标点在正前方 10 m、左偏 2 m 时，`δ_iso > 0`，下发 `steer_webots < 0`，车辆左转。

### 8.3 视觉感知（首期：传统 CV）

输入 `640×480` BGR，输出 `LaneObservation`。M1 实现位于 `server/src/perception/lanes.py`，E3.0 扩展为双车道 ego lane 跟踪。

1. **相机模型 → 地面 BEV**：用内参（`fov=1.2`，`fx≈468 px`）和外参（`mount_x=3.2 m`、`mount_z=1.30 m`、低头 `pitch=0.20 rad`）把地面平面直接反投影成鸟瞰图，使用真实透视变换而不是手工四点标定：
   - 前向 6–22 m、横向 ±7 m、0.04 m/px（400×350）；
   - 近处横向视场只有约 ±1.5 m，因此检查与拟合从前方 **6.8 m** 开始；3.5 m 车道的自身边界比原 4 m 车道更靠近车身，近场覆盖足够，但仍需用投影验证。
   - 图像外区域由 warp 的有效掩码剔除，避免把黑边当路面。
2. **标线候选**：BEV 转 HSV 后取两路掩码——白色 `V ≥ 140` 且 `S ≤ 85`，黄色 `H ∈ [12, 45]`、`S ≥ 90`、`V ≥ 90`——合并后再做 3×3 闭运算。跟踪跑在严格掩码的并集上；黄色另有一路宽松掩码（`S ≥ 55`、`V ≥ 70`）只用于判色，因为透视 warp 会让漆面褪色，严格阈值会把黄色中心线读成白色。结果写入 `debug.ego_lane.markings`：`["unknown", "yellow", 0.74]` / `["unknown", "white", 0.58]`。

   **线型在原始帧上测，不在 BEV。** BEV 在 9 m 处把线压成约 4 px，6 m 的空隙和实线分不开——窗口短于 dash（3.7 m）时整段落在线上判成 solid（fill 1.0），拉到 13 m 时远端模糊到实线 0.58、虚线 0.74，**次序反转**。改为把拟合线上的采样点经逆单应变换回 640×480 原图，同一位置线还有十几个像素宽。采样区间 6.5–16 m 覆盖一个完整虚线周期，实测实线 0.96、虚线 0.80，阈值 0.88 / 0.85。原图整体比 BEV 暗，白色掩码的亮度阈值要单独下调 65（`V ≥ 75`）——复用 BEV 的 140 会让远端线整条消失，实线只剩 0.42。

   世界侧另加了斑马线、停止线、车道箭头（`gen_track.marking_blocks`），放在两段直道中间——环道没有路口，无灯人行过街就是它该有的样子。中心线同时改为黄色，否则颜色分类没有正样本。
3. **逐行跟踪**：在前向 6.8–9.5 m 内按 0.08 m 步长从近到远扫描，每行在上一帧预测位置 ±0.75 m 内取白色列中位数；左右边界独立跟踪，丢失时沿用预测并衰减斜率。E3.0 的相邻车道外线位于搜索窗口之外，不会进入 ego lane 拟合。
4. **鲁棒二次拟合**：分别对左右边界点做二次多项式拟合，两轮残差剔除（阈值 ≥0.06 m 或 2.5×RMS）；双边取平均作为中心线，单边则用 3.5 m 车道宽先验平移，两边都丢失则判失效。
5. **只拟合近场是刻意的**：15 m 半径弯道在车辆前向坐标里会"折返"（前向 15 m 处圆弧已折回），把 7–20 m 的数据硬拟合成二次曲线会让曲率偏大 2–3 倍。6.8–9.5 m 的近场拟合在 M1 圆弧上残差 <2 mm，且前视 5–9 m 的 Pure Pursuit 目标点仍落在模型可靠范围内。
6. **输出量**（参考点 `reference_x=7 m`）：
   - `e = c(7)`：车道中心横向偏移，正=中心在车辆左侧；
   - `ψ = atan(c'(7))`，`κ = c''/(1+c'²)^1.5`；
   - 置信度 = 覆盖率（双边行占比）× 车道宽合理性 × 拟合残差；单边结果乘 0.55。
   - 曲率/航向异常（`|κ|>0.35` 或 `|ψ|>1.1`）按失效处理。
7. **时序滤波与记忆**：系数 EMA（α=0.55）；拟合失败时保留上一模型最多 0.5 s，置信度按指数衰减；之后 `valid=False`，管线停车。中心虚空隙通常由单边推断跨过；E3.0 双车道 8 m/s 长跑置信度均值约 0.725、p05 约 0.381。
8. **起步初始先验**：车辆默认从车道中心附近起步。`LaneDetector` 首帧使用 `start_centered=True` 的零中心先验，避免中心虚线恰好处于间隙时，唯一可见的右侧实线被误认成“左边界”，从而把车道中心推到 3.5 m 外。该先验只尝试首帧；失败后回到 bootstrap。它不是 Webots 真值，只是“起步在车道内”的初始化假设。
9. **弯道冷启动**：无历史模型（server 重启、车道长时间丢失）时，在 BEV 中做粗网格 bootstrap：中心偏移 `±5 m`、航向 `±0.8 rad`、曲率 `{0, ±1/15}`，用 7–10 m 的近场边线采样给每个模型打分；用 3.5 m 车道宽和"后轴横向偏移在车道内（`|e_rear| ≤ 1.5 m`）"排除镜面错配。bootstrap 只提供跟踪初值，随后仍由逐行跟踪和二次拟合修正。M2 实测在 15 m 弯道中间停住车辆、杀掉 server、冷启动后能重新识别并回到车道（137 m / 0 越界）。
10. **单边推断**：只有一条边线时，用前一帧/ bootstrap 的中心判断该线在中心左侧还是右侧，再按法向车道宽 `1.75/cos(ψ_line) + line_bias` 平移。`line_bias=0.17 m` 是对白线中心测量偏差的标定值（M2 用 GT 预览中心核对：单边帧的 `e` 偏差从 +0.17 m 降到 0.00 m）。不要用短弧拟合的曲率反推后轴偏移来判定左右：弯道大角度时短弧曲率误差会把车道宽错配判成"更合理"。
11. **后轴偏移 `rear_offset`**：用参考点处的密切圆（或直线）把局部模型外推到后轴，输出到日志用于诊断；仅在双边检测时参与置信度/安全判断，单边时不用于门控（短弧曲率敏感）。
12. **调试可视化**：每个控制帧生成一张 BEV 叠加图（白线掩码、左右跟踪点、拟合中心线、参考点十字、`e/ψ/κ/conf`），按 2 Hz 落盘到 `overlays/`。

**已知限制**：弯道内侧边线可能移出相机视野，横向误差主要来自单边推断和相机外参精度；M2 单车道 8 m/s 的 GT 横向误差 p95 ≈0.41 m，E3.0 双车道 p95 ≈0.444 m、最大 0.528 m，仍未达到原定 0.3 m，但低于 3.5 m 车道的 0.80 m 越界阈值。

### 8.3.1 静态障碍物检测（E3.1）

E3.1 的第一版不追求通用目标检测，只做受控场景下的静态交通锥/车辆：

1. **图像空间颜色/尺寸检测**：在原始 BGR 图上按橙色（锥桶）和蓝色（静态车）阈值生成掩码；去掉地平线以上的天空区域，做小核开闭运算，取连通域。颜色约定属于场景，不是通用视觉结论。
2. **底部中心 → 地面**：取检测框底部中心像素，用相机模型 `unproject(u, v, z=0)` 与平路求交，得到车体坐标 `forward/lateral`；车辆宽度用 `width_px * forward / fx` 估计。不能把障碍物整体投到地面 BEV：车身高于地面，BEV warp 会把车体映射到错误距离/画面外。
3. **路径门控**：`nearest_in_path` 用车道模型在该 `forward` 处取 ego lane 中心，只有障碍物横向范围与车道走廊重叠时才限速或停车；相邻车道的锥桶/车辆保留在日志中，但不会触发跟停。
4. **跟停与锁存**：距离障碍物 ≤8 m 时输出 `stop` 并锁存，直到 server 重启或人工清障/重新起步；否则按 `sqrt(2·a·(forward-stop))` 生成目标速度上限。锁存是为了避免检测闪烁导致停车后再次起步。门控与锁存状态在 `server/src/decision/obstacle_gate.py`。
5. **真值隔离**：场景位置只用于生成世界，server 只读取图像；障碍物检测列表、`obstacle_stop` 和 `obstacles` 统计写入 `control.jsonl`/`metrics.json`，不读取场景真值。

**限制**：颜色和尺寸阈值依赖当前锥桶/蓝色车身和光照；没有类别泛化、动态跟踪或后方感知。E3.2 在其上增加受控借道，但仍只在空场景假设下工作。

**阶段定位**：E3.1 是 AEB 的静态障碍物纵向跟停子集/演示，不是完整 AEB。它只覆盖“同车道静态障碍物 → 距离限速 → 8 m 停车锁存”，没有动态目标、相对速度/TTC、独立制动执行器、传感器冗余和失效运行。

**为什么当前不引入雷达/双目**：

- 场景是封闭平坦环道、白天稳定光照、静态障碍、已知颜色/形状、最高 8 m/s、8 m 停车。单目 + 地面平面假设已经够用；接地点反投影在 8 m 附近误差小，20 m 外只用于提前限速。
- 当前主要失败模式是颜色阈值、遮挡、天际线和检测召回，不是测距。毫米波雷达能提供距离/径向速度，但角分辨率低、分类弱，仍要相机做横向关联；双目能提供深度，但增加标定、视差调参、纹理依赖和算力，对本场景收益有限。
- 引入额外传感器还会牵动协议、时间同步、外参标定、融合与失效策略，超出“验证视觉链路”的阶段目标。

**触发条件**：做动态切入、前车变速或 TTC 制动时，优先加毫米波雷达 + 相机融合；夜间、逆光、雨雾、低纹理或未知形状成为瓶颈时，再评估双目、深度或激光雷达；若要对外称量产级 AEB，还需要独立制动、冗余、故障降级和标定验证。

**为什么先传统 CV**：赛道平直、纹理受控，传统方法 1–2 天可出闭环；输出可解释、可单测，且能为学习阶段提供专家标签与基线。

### 8.3.2 静态障碍物空场景借道（E3.2）

E3.2 在 E3.1 的检测/跟停之上增加一次**受控的借道绕行**，边界刻意收窄：

- 场景：静态车/锥挡住右车道；相邻左车道为空；场景保证无后方来车。
- 感知：前视单目确认 blocker 在 ego lane、相邻左车道在 30 m 内无目标；没有后/侧传感器。
- 动作：减速 → 向左偏移一个车道宽（3.5 m）→ 通过 blocker → 回到右车道。
- 开关：`--avoid` 显式启用，默认关闭；E3.1 场景仍走跟停，不会误触发借道。

**状态机**（`server/src/decision/avoidance.py`）：

```text
cruise -> shift -> pass -> return -> cruise
```

1. **启动条件**：ego lane 最近 blocker 在 `[18, 30] m`，左车道在 30 m 内无检测目标；过近则继续跟停，避免来不及变道。
2. **shift/pass**：`offset` 以 1.6 m/s 的横向速率从 0 爬到 3.5 m；速度上限 4 m/s；完成偏移后保持左车道，直到 blocker 的最近已知纵向距离被 12 m 的行驶距离清掉。
3. **return**：offset 以同样速率回到 0；完成后进入 handover，等主车道模型重新稳定（`|e|≤0.8 m`、`|ψ|≤0.25 rad` 连续 5 帧）再切回主检测器。
4. **目标车道模型**：主 `LaneDetector` 继续跟踪右车道；第二个 `LaneDetector` 在每次借道开始时用 `initial_offset=+3.5 m` 重新初始化并跟踪左车道。借道期间路径偏移写成 `avoidance.offset - lane_width`，以左车道模型为基准，避免跨越中心虚线时主模型抖动。
5. **路径门控**：借道激活后，用 ego 半宽（0.95 m）而不是整条车道半宽判断 blocker 是否仍在路径内；对近距离检测框宽度做上限裁剪，并用 `kappa_limit=0.01` 抑制短弧曲率噪声。这样“已经让开、只是检测框被画面裁切”不会误触发急停。
6. **失败/兜底**：目标车道模型丢失、置信度过低、障碍物进入当前路径 ≤8 m、或实际车速超限时，仍由 Pipeline 的 stop 门控接管；`--avoid` 关闭时完全没有借道状态。

**限制**：没有后/侧感知，不能证明真实交通下的变道安全；只在同向双车道、左车道空闲、静态目标的场景中验证。目标是“建立可测试的借道接口和基线”，不是量产变道。

**实测（8 m/s fast，22 s smoke）**：2.05 圈 / 480.3 m，2 次借道均完成并回到右车道；`off_road=0`，最近近距横向间距 2.482 m，server p95 8.25 ms；400 帧避障回放所有对比字段偏差 0。

### 8.3.3 动态前车跟踪与跟随（E3.3.0）

E3.3.0 在 E3.1 的检测接口上增加**同车道慢速前车**的跟踪与保距，仍只用单目前视相机：

- 场景：`track/scenarios/e33_dynamic_lead.json` 生成蓝色前车，初始位于 ego lane 前方 15 m；0–10 s 4 m/s，13 s 停车，18–22 s 加速，之后 3.5 m/s。
- 前车由 `client/controllers/lead_car/lead_car.py` 按 `track.json` 的车道中心运动；前车真值只用于场景生成，ego 仍只读相机，不读取 Supervisor/`Camera.recognition`。
- `server/src/perception/tracking.py`：按 kind + 4 m 前向/1.5 m 横向门限关联；距离取最近 5 帧中值，距离变化率取 0.8 s 最小二乘斜率；track id 用于在弯道上保持同一前车，避免用 20 m 外二次车道外推做重关联。动态跟随把图像横向门限临时放宽到 20 m 以覆盖 15 m 半径弯道，E3.1/E3.2 仍用 4.2 m。
- `server/src/decision/following.py`：`desired = min_gap + time_gap × v_ego`（默认 10 m + 1.5 s）；`v_target = clamp(k × (gap - desired), 0, max)`（k=0.6）。控制**不使用**距离变化率前馈，因为单目测距抖动会把它放大成数 m/s 的虚假速度。
- 速度目标平滑（2026-11-27，修复 follow 画面点头/抖动）：间距律每 20 Hz 重算，且 `desired` 含当前车速，反馈系数 0.6×1.5=0.9、无阻尼，叠加策略 3 m/s² 限幅会形成约 1 Hz 的三角波（车速前后窜，车身俯仰带动相机上下晃）。两步处理：**(A)** 对**发布给管线**的速度上限做 EMA（`cap_filter_tau_s=0.4`）+ 加速度限幅（`cap_accel_mps2=1.2`）；**(B)** 雷达/融合前车（`sigma_rate` 可信）改用带前馈的 ACC 律 `v_pub = v_lead + gain·(gap − (min_gap + time_gap·v_lead))`，其中 `v_lead = v_ego + range_rate`——把 ego 车速从代数式中移除、只保留间距积分，从源头消掉极限环；单目没有可信测速仍用间距律（`acc_feedforward` 开关，默认开）。间距律本身、hold/resume 与停车仍立即生效、不改。
- 停车/再起步：`gap ≤ 9 m` 或目标速度进入近距区间时锁存 `hold`；目标速度回到 2.0 m/s 以上才解除；`hold` 时平滑状态复位到 0，再起步是缓坡加速。
- 相机画面抖动（2026-11-27 定位并修复）：相机刚性装在车身 `extensionSlot`，**车身俯仰（pitch）**会直接让画面上下点头。用 IMU 实测（已把 `roll/pitch/gyro` 记入 trace）：follow 的高频俯仰（>1 Hz）约 0.18°、gyro pitch-rate 0.029 rad/s，约为纯车道保持的 1.5 倍；跟停瞬间 `brake=1`、3 m/s² 减速会在 0.25 s 内带来约 0.7° 俯仰（1°≈8 px）。这是物理俯仰，不是速度环震荡。**修复在物理层**：`VisionCar.proto` 悬挂弹簧 100000→140000 N/m、阻尼 4000→9000，质心 z 0.55→0.42。同段 5 m/s 雷达跟车实测：俯仰 std 0.40→0.20°、>1 Hz 分量 0.18→0.086°、gyro pitch-rate 0.029→0.014 rad/s（约减半），最小间距 11.67 m、0 越界不变。未采用“急停改缓坡”：把 `cap_accel_mps2` 降到 0.8 会让减速变慢、最小间距从 11.6 掉到 9.0 m，是用安全换舒适，故保留 1.2、只改物理。
- 丢失策略（2026-11-27 复核）：最近距离丢失时，若已经 `hold` 则继续停车。否则**优先用最后一次测得的接近速度**判断——只有传感器支撑的距离率（`sigma_rate` 非空，即雷达/融合）可信：仍在接近（`range_rate < -0.3 m/s`）或间距进入 9 m 停车带则停车，否则按最后速度/3 m/s 低速搜索。单目距离率噪声大不可信，退回旧的保守 x 间距规则（≤15 m 停车）。原因：弯道上看不见前车时 ego-x 间距会低估沿车道间距，仅凭它会在前车实际上正在远离时误停。
- 多圈鲁棒性（2026-11-27，修“多圈后跟丢→停车→被套圈”）：开环脚本前车在闭环跑道上会永远绕行；实测多圈后自车因“丢失时固定 3 m/s 搜索”比前车（3.5–4 m/s）慢而**逐圈落后**，最终停住，并被开环前车**套圈从车上穿过**（240 s 3 圈：off_lane 0→58→1004）。修法（仅雷达可信路径，单目不变）：① 丢失且“正在远离”时按**最后测得的车速**巡航（`lost_search_at_lead_speed`）而非固定 3 m/s，保持车距不落后；② “仍在接近才停”只在该包络内成立（`lost_hold_max_gap_m=28 m`），超出（如停住时 30–60 m 的幻影“接近”）即改搜索，避免永久停车；③ 条件解除时释放陈旧 `hold`。240 s 复测：3.45 圈、每帧都有前车、0 越界、hold 2/resume 2、最小间距 11.6–12.6 m，不再停车/被套圈。边界：若自车因别的原因长时间停住，开环前车仍可能在更长时间后套圈——这属于场景（开环前车）本身的限制，不在丢失策略内。
- 选择前车时按来源优先：同一位置的候选（前向 2 m、横向 1 m 内）优先 `fusion`/`radar` 而非纯 `mono`；但更近的、位置不同的障碍物不会被跳过。
- 开关：`--follow` 显式启用，默认关闭；与 `--avoid` 互斥。

**实测**：

| 场景 | 结果 |
| --- | --- |
| 5 m/s fast smoke（26 s） | 1.433 圈 / 335.69 m；hold 1 / resume 1；最小检测间距 10.63 m；0 越界；server p95 5.79 ms |
| 8 m/s fast smoke（26 s） | 1.427 圈 / 334.17 m；hold 1 / resume 1；最小检测间距 10.72 m；0 越界；server p95 5.84 ms |
| 400 帧跟车回放 | `steer/speed/confidence/e/psi/kappa` 最大偏差 0.000000 |

**限制**：只验证同车道、慢速、蓝色车身的受控前车；不含切入、行人、交通灯和真实交通博弈。近距离跟车会遮挡部分车道线，因此最小间距取 10 m；前车短暂离开单目视野时采用保守 hold/低速搜索，不宣称完整 AEB 或安全跟车。

### 8.3.4 单目测距/测速实测边界（2026-11-27）

用两条录制数据（5 m/s 黄金回放 400 帧、3 m/s 新录制 600 帧）把单目的能力边界量化，工具为 `server/tools/perception_audit.py`（`make perception-audit`），真值只用于离线评估：

- 距离：10–14 m MAE 0.4–1.5 m；18–28 m 为 2–3 m、p95 3–7 m、最大 7.9 m。偏差随距离增大且与视角有关，不能靠滤波消除。
- 距离率：原始逐帧差分 RMSE 9–12 m/s，选中轨迹在接近时 RMSE 1.5–2.5 m/s、12–15% 符号相反；只有 4–56% 的接近帧能给出 TTC，误差 p95 7–25 s。**单目距离率不足以支撑 TTC/AEB。**
- 关联：4 m 前向门限小于远距逐帧跳变，同一前车裂成多条轨迹（11–55% 的帧有多余轨迹）；干净单目跑 27–31% 的帧处于 `lost`。
- 视场：15 m 半径弯道上，前车超过约 18 m 弧长（方位约 34°）就离开 68.8° 水平视场；600 帧中 122 帧无检测，全部在视场外（视场内 0 丢帧）。
- 定义：ego 坐标系 x 间距与沿车道间距在弯道上差 5.4 m（20 m 弧长）到 16 m（30 m 弧长），是几何不是传感器误差；契约里必须分开命名。

完整数据与复现命令见 [perception_audit.md](perception_audit.md)，感知契约、能力矩阵和验收指标见 [perception.md](perception.md)。E3.3.1 切入/急刹前应先引入雷达提供距离/距离率。

### 8.3.5 雷达 + 相机融合原型（2026-11-27）

77 GHz `Radar` 装在车头 `(3.2, 0, 0.5)`，水平 ±45.8°、1–80 m，带测距/测速/测角噪声。client 每帧把目标以 `[distance, speed, azimuth, power]` 放进帧头，server 记入 `radar_raw` 供回放；`--radar` 启用融合（未指定 follow/avoid 时隐含 `--follow`），默认单目路径不变。

- 约定（用录制数据核对）：雷达量到目标**包围盒中心**，方位角正=右，速度正=远离；融合换算为 `forward = 3.2 + (d+0.08)cos(az) − 1.35 − 0.35`，`lateral = −d sin(az)`。换车/换几何要重新标定。
- 融合：一对一门限关联（前向 3 m、横向 2 m）；雷达替换纵向距离/距离率，相机保留类别与横向，融合轨迹带 `source=fusion` 与 `sigma`；未匹配的车道内目标生成 radar-only 轨迹（id≥10000，coast 0.3 s），作为加塞雏形。距离率用 EMA(α=0.3) 平滑，因为 Webots 对遥移动前车的原始速度噪声 sd≈0.66 m/s。
- 实测（同段 599 帧、5 m/s）：单目距离 MAE 1.39 m → 融合 0.15 m（12–28 m 基本平坦），距离率 RMSE 1.5–2.5 → 0.31 m/s，符号翻转 12–15% → 2.3%，被消费的间距误差 2.62 → 0.48 m，覆盖 478 → 505 帧。3 m/s 段距离率 RMSE 0.34 m/s；TTC 4–10 s 误差 0.43/1.21 s（5 m/s）和 0.38/1.35 s（3 m/s）；1–4 s 区间当前场景无样本，需 E3.3.1 急刹场景验收。
- 闭环：`make smoke-radar` 通过（hold 1 / resume 1、最小间距约 11.7 m（物理改动后）、0 越界；smoke 用 `--max-sim-seconds` 固定 26 s 仿真窗口）；雷达录制回放所有对比字段 0.000000。
- 三条闭环规则：雷达有目标时丢弃未被雷达确认的单目 car 轨迹（锥桶保留，零目标回退单目）；雷达几何间距比旧单目视距大约 1.3 m，雷达模式下 hold 带从 1 m 放宽到 2.5 m（`radar.follow_hold_gap_margin_m`），不把雷达偏置回旧参考。
- 速度律（2026-11-27）：雷达/融合前车用带前馈的 ACC 律（见 8.3.3 B），把 ego 车速从速度代数式中移除、只留间距积分，配合发布上限的 EMA + 加速度限幅，抑制跟车时车身前后窜导致的画面点头；单目路径不变。雷达闭环保留（hold 1 / resume 1、0 越界），新基线 `run_20261127-144402` 400 帧回放 0.000000。
- 丢失策略（2026-11-27 复核）：见 8.3.3。雷达模式下用可信距离率区分“仍在接近”（停车）与“正在远离”（低速搜索），不再只看 ego-x 间距。同一段 3 m/s、30 s 窗口（雷达覆盖到约 24 m 弧长后丢前车）实测：停车帧 148 → 25，圈数 0.228 → 0.305，最小间距 12.38 m、0 越界不变；仍 hold 1 / resume 1。前车在弯道远离时 ego 继续低速搜索而不是原地停住。
- 边界：单前向雷达在 15 m 半径弯道约 24 m 弧长后仍丢前车，覆盖传感器仍是前置条件；1–4 s TTC 场景与切进行为未做。E3.3.1 应在雷达路径上做，前置条件是覆盖传感器、1–4 s TTC 场景和切进行为。详见 [radar_fusion.md](radar_fusion.md)。

### 8.4 横向控制（Pure Pursuit 为主，Stanley 备选）

M1 实现位于 `server/src/control/pure_pursuit.py`：

```text
l_d = clamp(5.0 + 0.55·v, 5.0, 9.0)          # 前视距离（m）
y_t = e + tan(ψ)·(l_d - 7) + 0.5·κ·(l_d - 7)²  # 前视点车道中心偏移
α   = atan2(y_t, l_d)                         # 目标点方位角，正=左
δ_iso = atan(2·L·sin(α) / l_d)                # 正=左转，L=2.6 m
steer_webots = -δ_iso                         # Webots 正=右
```

- 前视距离 5 m（低速）到 9 m（≥7.3 m/s），前视点由 8.3 的局部二次模型给出，不再单独拟合轨迹。
- 转向限幅 ±0.6 rad，速率限制 2.0 rad/s（20 Hz 下每拍 0.1 rad）；client 再做一次相同的限幅/限速。
- M1 不使用 Stanley；保留为备选，接口不变。符号单测锁定：目标点左偏 → `δ_iso > 0` → 下发负转向。

### 8.5 纵向控制

首期直接用 `Driver.setCruisingSpeed()`，由 Webots 车辆库完成油门/换挡/制动闭环，server 只给目标速度（client 在调用前把 m/s 换算成 km/h）：

```text
v_target = min(v_cruise, sqrt(a_y_max / max(|κ|, 1e-3)))   # a_y_max = 2.0 m/s²
if confidence < 0.35:  v_target = min(v_target, 2.0)
v_target = rate_limit(v_target, ±3.0 m/s²)
```

- M2 将 `lat_accel_max` 提到 5.0 m/s²，R=15 m 的曲率限速约 8.66 m/s，因此 8 m/s 巡航在弯道不被限速；实测车辆在 8 m/s 下仍能保持车道（GT 最大 0.49 m）。
- M1 的 5 m/s 巡航在旧 `lat_accel_max=2.0` 下弯道限速约 5.5 m/s；现在 5 m/s 也不会触发。
- server 侧速度速率限制 3.0 m/s²，client 侧同样限制；目标速度为 0 时直接 `brake=1.0`。
- 需要更精细的纵向控制时，再切换到扭矩模式：速度 PID → `setThrottle`/`setBrakeIntensity`；首期不做，避免与库内闭环"打架"。

### 8.6 学习路线（当前不实施）

当前范围只做传统 CV。满足以下任一条件时再评估学习模型：

- 光照、阴影、路面材质变化导致阈值方法频繁失效；
- 需要泛化到非结构化道路或更复杂场景；
- 传统 CV 闭环指标已到瓶颈，且数据采集/回放链路稳定。

保留两条候选路径，均不影响首期接口：

1. **学习分割 + 传统控制（优先）**：mask → 车道中心线 → 复用 8.4 的 Pure Pursuit。
2. **端到端行为克隆**：图像 → `(δ, v)`；传统控制器做专家采集，补恢复数据，必须做闭环评测。

若启动：单独 Python 3.11/3.12 venv + PyTorch 训练，导出 ONNX，server 用 onnxruntime 推理；模型输出仍经过 8.7 的安全层。首期不安装这些依赖。

### 8.7 安全监控

M1 实际生效的门控（`pipeline.py`）：

| 条件 | 动作 |
| --- | --- |
| 图像为空、尺寸不符、全帧异常 | 丢弃该帧，返回 `stop`（`brake=1.0`） |
| 车道拟合失败（无历史模型） | 立即 `stop` |
| 车道拟合失败但历史模型 <0.5 s | 用上一模型，置信度指数衰减，继续行驶 |
| 置信度 <0.35 | 目标速度 ≤ 2 m/s，`mode=degraded` |
| 置信度 <0.12 持续 0.6 s | 目标速度 0、转向回正、`brake=1.0` |
| 感知异常（异常/NaN） | 捕获后 `stop`，不保持盲开 |
| 指令越界 | server 与 client 双重 `clamp` |
| 通信中断 >0.25 s | client 保持上一转向，速度在 1.0 s 内线性降级到停车 |
| 通信中断 >1.0 s | client 保持最后转向、`brake=1.0`、目标速度 0 |

M2 新增门控（`pipeline.py`）：

| 条件 | 动作 |
| --- | --- |
| 冻结帧：图像 hash 连续相同且 `v>0.2 m/s` 持续 0.5 s | `stop`，`reason=stale_frame` |
| E3.1 障碍物：ego lane 走廊内最近障碍物 ≤8 m | `stop`，`reason=obstacle_stop`，锁存到重启/人工重新起步 |
| E3.1 障碍物感知异常 | `stop`，`reason=obstacle_perception_error` |
| E3.2 借道：目标车道模型丢失/低置信 | `stop`，`reason=target_lane_lost` / `low_confidence` |
| E3.2 借道：当前路径内障碍物 ≤8 m | `stop`，`reason=obstacle_stop`；借道期间用 ego 半宽 + 近距宽度裁剪做物理间距门控 |
| E3.2 借道：相邻车道在启动时被占用或 blocker 过近 | 不启动，回退 E3.1 跟停 |
| 实际车速 > `max_speed + 2 m/s` 持续 1 s | `stop`，`reason=overspeed` |
| `|ψ|>0.9 rad` 持续 0.5 s | `stop`，`reason=lane_geometry`；`rear_offset` 只记录不参与门控 |

仍未实现：双闪/灯光提示、GT 横向上限的在线门控（GT 只用于评测）。M2 的 GT 最大横向误差 0.66 m，未触发 1.05 m 越界阈值。

### 8.8 故障注入（M2）

`server/src/faults.py` 在解码后、感知前修改图像，按仿真时间调度：

| 模式 | 行为 |
| --- | --- |
| `blur` | 高斯模糊，核大小随 severity 增大 |
| `noise` | 高斯噪声，σ=60×severity |
| `darken` | 亮度乘以 `1-0.9×severity` |
| `occlude` | 黑掉左/右 `severity` 比例的图像宽度 |
| `black` | 全黑 |
| `missing` | 每 `period` 个活动帧返回 `None`（模拟丢帧/解码失败） |
| `freeze` | 返回故障开始前的最后一帧 |

命令行示例：

```bash
python3 server/src/main.py --speed 5 --fault black --fault-after 5 --fault-duration 4
python3 server/src/main.py --speed 5 --fault occlude --fault-side right --fault-severity 0.55
python3 server/src/main.py --speed 5 --fault missing --fault-period 20
```

故障运行会在 `control.jsonl` 每帧记录 `fault` 字段，`metrics.json` 统计各故障帧数；故障运行的 `frames/` 仍是原始 JPEG，回放不自动重放注入，回归请使用无故障采集。

## 9. 里程碑

| 阶段 | 内容 | 交付 | 验收 | 估算 |
| --- | --- | --- | --- | --- |
| M0（已完成） | 骨架、协议、视频直通、键盘/固定指令遥控、断连急停 | 可运行的 client+server 最小闭环 | server 能看到实时画面；遥控可开可停；杀 server 能停车 | 0.5–1 天 |
| M1（已完成） | 自建环道 + VisionCar + 车道检测 + Pure Pursuit | 视觉闭环 | 3 圈不越界，速度 5 m/s | 2–3 天 |
| M2（已完成） | 回放/黄金值回归、冷启动增强、8 m/s 评测、故障注入 | 可评测 demo | 10 圈、8 m/s、0 越界；p95 横向误差 0.41 m，p95 时延 <5 ms | 1–2 天 |
| E1/E2（已完成） | 本地化 Webots traffic 道路/标志资源，升级路面、人行道、标志和内场停车区 | 场景升级 | 8 m/s 2.16 圈、0 越界；400 帧回放偏差 0；标志/车辆暂不参与感知 | 1 天 |
| E3.0（已完成） | 同向右车道起点、双车道几何、中心虚线、按车道评测 | 双车道视觉闭环 | 8 m/s 11.4 圈、0 越界；双车道不会错配到相邻车道；59 单测、400 帧回放偏差 0 | 1 天 |
| E3.1（已完成） | 静态交通锥/车辆检测与跟停，不做绕行；AEB 纵向子集演示 | 障碍物基线 | 车辆/交通锥挡道均 `follow`→`stop` 锁存、0 越界；71 单测（E3.1 阶段） | 1 天 |
| E3.2（已完成） | 空场景借道绕行；静态车挡道、左车道空，越过后回原车道 | 绕行基线 | 8 m/s 2 次借道完成、0 驶出道路、最小横向间距 2.48 m；400 帧回放 0；82 单测 | 1 天 |
| E3.3.0（已完成） | 同车道动态前车跟踪、保距、停车与再起步 | 动态跟车基线 | 5/8 m/s 前车各 1 次 hold/resume，0 越界，最小检测间距 10.72 m；400 帧回放 0；93 单测 | 1 天 |
| E3.3.1（设计已归档，未实施） | 切入车辆、前车急刹（1–4 s TTC）；行人/交通规则仍留 E3.3.2+ | 动态场景 | 设计见 [e331_cutin_braking.md](e331_cutin_braking.md)；场景/1–4 s TTC 验收未实施 | — |

学习阶段不在当前排期；触发条件与候选路径见 8.6。E3 的感知/规划分层和“单目优先、后/侧相机优先于双目”的取舍见 [E3 设计](e3_obstacle_avoidance.md)。

## 10. M0/M1/M2/E3.0/E3.1/E3.2/E3.3.0 落地与下一步

M0 已完成（2026-11-24），交付：

- `client/`：R2025a 项目结构、`VisionCar`、本地化车辆 proto、20 Hz autopilot 控制器、断连降级与自动重连。
- `server/`：长度前缀 TCP 协议、hello 握手、限幅与安全门控、`control.jsonl` / `latest.jpg` / `metrics.json`、可选 OpenCV 预览。
- 两端 `protocol.py` 由单测强制保持一致。
- 实机（本机）结果：640×480 @20 Hz，server 处理 p50 ≈0.7–1.1 ms / p95 ≈1.0–1.5 ms，RTT 0.9–1.6 ms；2 m/s 稳定行驶；转向 +0.1 rad 时实测横摆角速度约 -0.076 rad/s，与 `v·tan(δ)/L` 的 0.077 rad/s 一致；杀 server 后约 1 s 内从 `degraded` 到 `stop`；server 晚启动/重启均可重连。

M1 已完成（2026-11-24），交付：

- `track/track.json` + `tools/gen_track.py`：234.25 m 体育场环道，70 m 直道、15 m 半径、4 m 单车道路面；世界文件由脚本生成，中心线几何同时供评测使用。
- `server/src/perception/lanes.py`：相机模型反投影地面 BEV、白色掩码、逐行跟踪、近场鲁棒二次拟合、单边车道宽推断、EMA + 0.5 s 记忆、BEV 调试叠加图。
- `server/src/control/pure_pursuit.py`：5–9 m 速度自适应前视距离、曲率限速、置信度降速、转向/速度速率限制。
- `server/src/pipeline.py`：auto/manual 双模式；`start/stop/auto/manual/speed/steer/status` 终端命令；低置信度与车道丢失停车。
- `server/src/eval/track.py`：GPS 最近点投影、横向误差、圈数解包；只写日志与 `metrics.json`，不进入控制链路。
- 34 个单测覆盖协议、单位、环道几何、车道拟合、Pure Pursuit 符号/限速、管线门控。

M1 实测（本机，Webots R2025a，`--mode=realtime`，`--speed 5`）：

| 指标 | 结果 |
| --- | --- |
| 行驶 | 3.363 圈 / 787.7 m / 168.1 s 有效时间 |
| 车速 | 5.00 m/s（弯道曲率限速余量足够，未触发降速） |
| GT 横向误差 | 平均 0.216 m，p95 0.553 m，最大 0.658 m |
| 越界 | 0 帧（阈值 1.05 m，即车身外缘触及边线） |
| 控制频率 | 19.14 Hz |
| 感知+控制时延 | p50 3.70 ms，p95 5.13 ms |
| 车道置信度 | 均值 0.789，p05 0.546（弯道单边约 0.55） |
| 断连 | 杀 server 后 client 自动经历 `auto → degraded → stop`，1 s 内停车 |

补充：`--mode=fast --speed 6` 连续 3.7 圈，最大 GT 横向误差 0.611 m、0 越界；说明 5–6 m/s 区间稳定。M2 的 p95 ≤0.3 m 目标尚未达到（M1 p95 = 0.553 m），主要误差来自弯道内侧边线不可见时的单边推断。

M2 已完成（2026-11-24），交付：

- `server/tools/replay.py` + `--record-all/--record-max`：保存 client 原始 JPEG，逐帧重跑管线并与 `control.jsonl` 比对，生成 `replay_report.json`。
- `perception/lanes.py`：弯道冷启动 bootstrap（中心/航向/曲率网格 + 车道内后轴偏移约束）、`line_bias=0.17 m` 单边标定、后轴偏移诊断输出；单边左右由 prior 判定，不再依赖短弧曲率。
- `control/pure_pursuit.py`：`lat_accel_max=5.0`，8 m/s 下 R=15 m 弯道不被曲率限速；`steer_gain` 参数保留（默认 1.0，1.08 实测会失稳，已回退）。
- `server/src/faults.py`：blur/noise/darken/occlude/black/missing/freeze 七种注入，按仿真时间调度；CLI `--fault*`。
- `pipeline.py`：冻结帧（stale）、超速、航向漂移门控；持久故障**锁存** stop，避免每 0.5 s 停/走循环。
- 56 个单测（新增故障注入、回放对比、冷启动、安全门控、scenery 配置）。

M2 实测（本机，Webots R2025a）：

**8 m/s 闭环（fast 模式，10.7 圈）**

| 指标 | 结果 |
| --- | --- |
| 行驶 | 10.71 圈 / 2508.9 m / 48.2 s 有效时间 |
| 车速 | 平均 7.8 m/s，弯道约 7.4–7.9 m/s |
| GT 横向误差 | 平均 0.164 m，p95 0.411 m，最大 0.490 m |
| 越界 | 0 帧（阈值 1.05 m） |
| 控制频率 | 133.8 Hz（fast 模式，非实时） |
| 感知+控制时延 | p95 4.15 ms |
| 模式 | 全部 auto，无降级/停车 |

**8 m/s 实时长跑（10.8 圈）**

| 指标 | 结果 |
| --- | --- |
| 行驶 | 10.834 圈 / 2537.8 m / 343.2 s 有效时间 |
| 车速 | 巡航 7.8 m/s；全程平均 7.39 m/s（含起步与弯道） |
| GT 横向误差 | 平均 0.164 m，p95 0.410 m，最大 0.490 m |
| 越界 | 0 帧（阈值 1.05 m） |
| 控制频率 | 19.0 Hz |
| 感知+控制时延 | p50 4.08 ms，p95 6.11 ms |
| 置信度 | 均值 0.778，p05 0.546 |
| 模式 | 全部 auto |

**弯道冷启动**：在 15 m 弯道中间停车、杀 server、5 s 后重启；server 重新 bootstrap 后恢复，16.8 s 内行驶 140.3 m / 0.599 圈，0 越界，最大横向误差 0.502 m，全部 auto。

**回放回归**：400 帧连续采集（`--record-all --record-max 400`）重放，`steer/speed/confidence/e/psi/kappa` 最大偏差 0.000000，`replay_report.json` 通过。

**故障注入（5 m/s，fast 模式）**

| 故障 | 结果 |
| --- | --- |
| `black` 4 s | 触发 lane_lost，70 帧 stop；故障结束后自动恢复，全程 0 越界、最大 GT 0.489 m |
| `occlude` 右 55% / 8 s | 单边跟踪，全部 auto，0 越界、最大 0.485 m |
| `missing` 每 20 帧丢 1 帧 / 8 s | 8 次 `no_frame` stop（每次 1 帧），其余 auto，0 越界 |
| `freeze` 4 s | 0.5 s 后锁存 `stale_frame` stop，故障结束后恢复，0 越界 |
| `blur` severity 0.8 / 6 s | 白色边线仍可检测，全部 auto，0 越界 |

**E1/E2 场景升级（2026-11-25）**：保留 `stadium_v1` 的 4 m 单车道几何和白线位置，本地化 `Road`/`StraightRoadSegment`/`CurvedRoadSegment`/`Asphalt`/`Pavement` 及 `StopSign`/`SpeedLimitSign`/`CautionSign`/`YieldSign`/`ParkingLines`；路面宽 4.4 m（含 0.2 m 路肩），两侧 0.8 m 人行道，内场 3 个停车位和 3 辆静态 `Car`。8 m/s headless smoke：2.16 圈 / 505.7 m，0 越界，置信度均值 0.792，最大 GT 0.491 m；400 帧回放所有对比字段偏差 0。初始浅色人行道会污染白色车道掩码（置信度约 0.49、21 帧越界），已通过 `Pavement { colorOverride 0.35 0.35 0.35 }` 压暗解决。标志、静态车辆、交通灯和斑马线目前只做场景，不进入感知/控制。

**E3.0 双车道（2026-11-25）**：将 `stadium_v1` 升级为 `stadium_v2`，2 条同向 3.5 m 车道，右车道中心起步 `(-20, 13.25)`；外侧实线 + 中心虚线（3 m / 6 m），中心线单圈仍为 234.25 m。`Track` 增加 `lane_offset/lane_pose/start_pose`，`TrackEvaluator` 用道路中心线计算进度/圈数、用目标车道中心线计算横向误差，并将 `lane_index/lane_offset_m/lane_width_m/off_lane_threshold` 写入日志。`LaneDetector` 增加首帧 `start_centered` 先验，避免中心虚线处于间隙时把右侧实线误判成对侧边界；随后仍由行跟踪、单边推断和记忆维持 ego lane。相机、Pure Pursuit 和 20 Hz 控制周期保持不变。

8 m/s headless smoke（60 s fast）：11.435 圈 / 2678.54 m，0 越界；按右车道 GT 平均 0.147 m、p95 0.444 m、最大 0.528 m；auto 6736 / degraded 80 / stop 0；置信度均值 0.725、p05 0.381；server p50 3.26 ms、p95 4.04 ms。60 s realtime：1.776 圈 / 416.01 m，0 越界；GT 平均 0.130 m、p95 0.417 m；18.75 Hz；auto 1069 / degraded 9；置信度均值 0.746、p05 0.441。400 帧连续回放所有对比字段偏差 0；59 个单测通过。双车道长跑中 `e_road` 始终在右车道附近，没有切换到相邻车道。

**E3.1 静态障碍物跟停（2026-11-25）**：新增 `server/src/perception/obstacles.py`，在图像空间按颜色/尺寸检测橙色交通锥和蓝色静态车，用检测框底部中心与地面平面对射得到 `forward/lateral/width`；不使用 Webots `Camera.recognition`。Pipeline 只对 ego lane 走廊内的最近障碍物限速，距离 ≤8 m 时制动并锁存 `obstacle_stop`，避免检测闪烁导致重新起步。基础 `track.wbt` 保持无障碍；`track/scenarios/e31_static.json`（车辆挡道、锥桶干扰）和 `e31_cone.json`（锥桶挡道、车辆干扰）生成独立场景世界。

实测（8 m/s、fast、15 s）：车辆挡道场景进入 `follow` 后 `stop` 锁存，car 检测 126 帧、cone 39 帧，0 越界；交通锥挡道场景同样 `follow`→`stop` 锁存，cone 71 帧、car 127 帧，0 越界。基础无障碍 8 m/s smoke 为 1.495 圈 / 350.29 m、0 越界、无 false obstacle；E3.0 400 帧回放在开启障碍物检测后仍为 0 偏差；82 个单测通过。另在 8 m/s 行驶中手动 SIGSTOP server 0.6 s：恢复后 1.839 圈 / 430.89 m、0 越界，client 保持最后转向且没有重连。当前检测依赖场景颜色约定，未做绕行、动态障碍物和后方变道盲区。

**E3.2 空场景借道绕行（2026-11-25）**：新增 `server/src/decision/avoidance.py`、目标左车道检测器和 `track/scenarios/e32_static_avoid.json`。静态车挡右车道时，前视检测确认左车道 30 m 内空闲，`--avoid` 下执行 `cruise → shift → pass → return`，减速到 4 m/s、横向偏移 3.5 m、通过后回右车道；默认关闭 `--avoid`，E3.1 场景仍走跟停。目标车道检测器在每次借道开始时重置，避免长时间运行后漂移到主车道；借道完成后再等主车道模型稳定 5 帧才 handover 回主检测器（车道仲裁与 handover 状态在 `server/src/decision/lanes.py`）。

实测（8 m/s、fast、22 s）：2.049 圈 / 480.3 m，`starts=2 / passes=2 / completes=2 / aborts=0`，最大 offset 3.5 m，最近近距横向间距 2.482 m，`off_road=0`；server p95 8.25 ms；5 m/s 同样通过（1.349 圈 / 316.04 m，0 驶出道路）；`make regression-avoid` 400 帧回放所有对比字段偏差 0；82 个单测通过。限制仍是空场景假设和无后/侧感知，不能宣称真实交通下的安全变道。

**E3.3.0 动态前车跟踪与跟随（2026-11-25）**：新增 `server/src/perception/tracking.py`、`server/src/decision/following.py`、`client/controllers/lead_car/lead_car.py` 和 `track/scenarios/e33_dynamic_lead.json`。`ObstacleTracker` 按 kind + 门限关联检测，距离取短时中值、变化率取 0.8 s 斜率；`LeadFollower` 使用 10 m + 1.5 s 时距和间距比例律，间距不足时 hold，目标速度回到 2.0 m/s 以上才再起步。前车由场景控制器沿车道中心运动，ego 只读相机。

实测：5 m/s fast smoke 1.433 圈 / 335.69 m，hold 1、resume 1，最小检测间距 10.63 m；8 m/s fast smoke 1.427 圈 / 334.17 m，hold 1、resume 1，最小检测间距 10.72 m；两者 0 越界，server p95 5.79–5.84 ms；`make regression-follow` 400 帧回放所有对比字段偏差 0；93 个单测通过。

M2 未达成的原定指标：p95 横向误差 ≤0.3 m（单车道实际 0.41 m，双车道 0.444 m），主要来自 15 m 半径弯道的稳态外侧偏差和曲线出口残余偏移；8 m/s 下 0 越界和 10 圈连续行驶已满足功能验收。M3 建议：

1. 车道中心模型从二次多项式升级为圆弧/样条，减少弯道曲率偏差；或引入双边全线检测。
2. 用辨识/前馈补偿车辆的稳态不足转向，而不是简单提高转向增益（1.08 已验证会失稳）。
3. 加入双闪/灯光提示与在线 GT 隔离校验；扩充噪声、暗光、强阴影等故障集。
4. 将回放回归接入脚本化 CI（固定采数片段 + 小容差）。
5. E3.3.0：同车道动态前车跟踪与跟随已完成；前车由场景控制器驱动，ego 只读相机，用短时中值距离 + 间距比例律控制，停车后再起步；默认 `--follow` 关闭。
6. E3.3.1+：切入车辆、行人、交通灯/斑马线和标志/车辆识别；切入/急刹的设计稿已归档（[e331_cutin_braking.md](e331_cutin_braking.md)），本阶段不实施；真实 TTC/变道前补后/侧感知和制动冗余，障碍物真值仍只进入评测。

## 附录 A：最小验证记录（2026-11-24）

目的：确认 Webots 无 GUI 渲染、相机取图、Python 控制器与 numpy/OpenCV 可用。验证工程随文档放在 `docs/prototypes/camera_smoke/`，只使用内置节点，无需联网。

```bash
# 标准 Webots 项目结构：webots.yaml + worlds/ + controllers/
/Applications/Webots.app/Contents/MacOS/webots \
  --batch --mode=fast --stdout --stderr --port=1334 \
  docs/prototypes/camera_smoke/worlds/camera_smoke.wbt
```

控制器跑满 200 帧后打印统计并退出；Webots 进程用 Ctrl-C 结束。该原型为快速冒烟使用 320×240；正式 client 固定 640×480。本机结果：

```text
STAT frames=200 wall_s=0.237 fps=843.5 mean_lum=150.4 last_jpeg_bytes=3786
DEPS python=3.14.7 numpy=2.5.2 cv2=4.14.0 image=320x240
```

补充验证：

- 相机默认朝 +X：+X 处红色方块出现在画面中央；+Y 处红色方块出现在画面左侧、-Y 处蓝色方块出现在右侧。
- `getImage()` 每像素 4 字节（BGRA）；编码 JPEG 前需去 alpha。
- Webots 控制器进程内可直接使用 `numpy 2.5.2` 与 `cv2 4.14.0`，并成功把相机帧编码为 JPEG（`python3` 为 Homebrew 3.14.7）。
- 同机已有 Webots 实例占用 1234 端口，故冒烟测试使用 `--port=1334`。
- world 直接放在 `worlds/` 之外的目录时，控制器会退化为 `<generic>`；`webots.yaml` + `worlds/` 缺一不可。

## 附录 B：参考资料

- AckermannVehicle PROTO（R2025a）：
  <https://github.com/cyberbotics/webots/blob/R2025a/projects/vehicles/protos/abstract/AckermannVehicle.proto>
- Car PROTO（R2025a）：设备命名、轮驱电机与 `customData`：
  <https://github.com/cyberbotics/webots/blob/R2025a/projects/vehicles/protos/abstract/Car.proto>
- SimpleVehicle PROTO（R2025a，无驱动/制动设备）：
  <https://github.com/cyberbotics/webots/blob/R2025a/projects/vehicles/protos/abstract/SimpleVehicle.proto>
- Driver 库头文件（转向正=右、巡航速度接口）：
  <https://github.com/cyberbotics/webots/blob/R2025a/include/controller/c/webots/vehicle/driver.h>
- Webots 官方自动驾驶示例控制器：
  <https://github.com/cyberbotics/webots/blob/R2025a/projects/vehicles/controllers/autonomous_vehicle/autonomous_vehicle.c>
