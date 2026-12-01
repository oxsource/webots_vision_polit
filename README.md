# Webots 视觉自动驾驶 Demo

基于 Webots + 阿克曼车辆的视觉自动驾驶 demo。**M0**（client/server 骨架与 TCP 直通）、**M1**（封闭环道 + 传统 CV 车道检测 + Pure Pursuit）、**M2**（回放回归 + 弯道冷启动 + 8 m/s 评测 + 故障注入）、**E1/E2**（Webots traffic 道路表面、路缘、交通标志与停车区）、**E3.0**（同向双车道 + 中心虚线 + 按车道评测）、**E3.1**（静态交通锥/车辆检测与跟停，AEB 纵向子集演示）、**E3.2**（空场景借道绕行）、**E3.3.0**（动态前车跟踪与跟随）、**雷达+相机融合原型**（2026-11-27）均已完成。

## 快速验证（Makefile）

常用目标（`make help` 查看全部）：

```bash
make check        # py_compile + 180 个单测
make smoke        # 无界面启动 server + Webots 约 12 s，打印圈数/越界/帧数
make smoke-obstacle # 静态障碍物场景，检查检测、跟停和 0 越界
make smoke-avoid  # 空场景借道：静态车挡道、左车道空，检查绕行/回原车道
make smoke-follow # 动态前车：检查跟踪、减速、停车和再起步
make smoke-radar  # RADAR=1 的跟车 smoke，要求雷达帧与融合帧
make regression   # 连续采集 400 帧并做回放黄金值对比
make regression-avoid # 400 帧避障录制 + 回放
make regression-follow # 400 帧动态跟车录制 + 回放
make regression-radar  # RADAR=1 的录制 + 回放
make perception-audit  # 单目/雷达对场景真值的离线审计
make verify       # check + regression
make demo         # 一条命令启动 server + Webots GUI（SPEED=5）
```

可覆盖变量：

```bash
make demo SPEED=8
make server SPEED=5
make webots MODE=fast
make fault FAULT=black FAULT_AFTER=5 FAULT_DURATION=4
make replay RUN=server/artifacts/run_20261124-174205
make gen-obstacle       # 生成带静态障碍物的场景世界
make demo-obstacle      # 带静态障碍物的 Webots GUI demo
make gen-avoid          # 生成空场景借道世界
make demo-avoid         # 空场景借道 Webots GUI demo（server 自动加 --avoid）
make gen-follow         # 生成动态前车世界
make demo-follow        # 动态前车 Webots GUI demo（server 自动加 --follow）
make demo-radar         # 雷达融合跟车 Webots GUI demo（--follow --radar）
make clean-artifacts    # 删除 server/artifacts（会删掉运行证据）
```

`make smoke` / `make regression` 需要 Webots 和一个 `timeout` 命令（Homebrew `coreutils`，或 `make ... TIMEOUT=/path/to/timeout`）。

## 目录

```text
client/
  webots.yaml                     # Webots R2025a 项目标记
  worlds/track.wbt                # 无障碍环道（由 tools/gen_track.py 生成）
  worlds/track_obstacle*.wbt      # E3.1/E3.2 静态障碍物场景
  worlds/track_dynamic_lead.wbt   # E3.3.0 动态前车场景
  protos/                         # 本地化 Car + 道路/交通标志资源
  protos/road/                    # Road/StraightRoadSegment/CurvedRoadSegment + 纹理
  protos/traffic/                 # Stop/SpeedLimit/Caution/Yield/ParkingLines/TrafficCone
  protos/appearances/             # Asphalt/Pavement + 纹理
  protos/VisionCar.proto          # 继承 Car，挂四路相机/GPS/IMU/Gyro
  controllers/autopilot/          # 20 Hz 取图 + TCP + Driver 执行 + 断连降级
  controllers/lead_car/           # E3.3.0 场景前车轨迹控制器（不进入 ego 控制）
  config/client.json
track/track.json                  # 赛道参数唯一来源（世界与评测共用）
track/scenarios/                  # E3.1/E3.2 静态、E3.3.0 动态场景（不进 ego 控制真值）
tools/gen_track.py                # 从 track.json + 可选 scenario 生成世界
server/
  config.json                     # 相机/车道/策略/安全/故障参数
  src/main.py                     # TCP 服务、握手、日志、故障注入、可选预览（装配）
  src/protocol.py                 # 长度前缀协议（与 client 侧保持同步）
  src/pipeline.py                 # 薄编排：感知→决策→控制 + 安全门控
  src/common/safety.py            # clamp / rate_limit 工具
  src/perception/                 # 感知处理层
    lanes.py                      # 地面 BEV、车道拟合、冷启动 bootstrap
    obstacles.py                  # 图像颜色检测 + 地面反投影 + 跟停观测
    tracking.py                   # 目标关联、测距中值、滚动距离变化率
    radar.py                      # 雷达+相机融合原型
  src/decision/                   # 决策层
    avoidance.py                  # E3.2 空场景借道状态机
    following.py                  # E3.3.0 动态前车保距/停车/再起步
    lanes.py                      # 控制车道仲裁 + 借道后 handover + 车道丢失
    obstacle_gate.py              # E3.1 静态障碍物跟停/减速 + stop 锁存
    safety_gate.py                # 计时安全门控（冻结帧/超速/漂移/低置信）
  src/control/                    # 控制/输出层
    pure_pursuit.py               # Pure Pursuit + 曲率限速
    types.py                      # Control / TeleopCommand 输出类型
  src/eval/                       # 评测（仅主程序/tools 用，不进控制）
    track.py                      # 环道几何 + GPS 真值投影
    logger.py                     # JSONL/预览/叠加图/指标
  src/faults.py                   # blur/noise/darken/occlude/black/missing/freeze
  src/teleop.py
  tools/replay.py                 # 回放回归
  tools/perception_audit.py       # 单目/雷达测距、测速、TTC 离线审计
  tools/sr_scene_export.py        # trace → 中立 SR 场景流（感知重建道路 + 拟合 + 曲率）
  tests/                          # 180 个单测
viewer_three/                     # three.js SR HMI 离线回放
  index.html                      # 追尾/俯视/自由 + HUD + 相机/环视 BEV PIP + 局部/全路径
  js/main.js                      # 场景组装/插值/相机控制/感知道路渲染
  vendor/                         # three@0.187.0（MIT，本地 vendored，离线可用）
assets/                           # Kit Cidade 低模资产（CC0，本地下载，gitignored）
tools/fetch_kit_assets.py         # 固定 commit 拉取资产子集，校验 + 记来源
Makefile                          # check/smoke/regression/demo/radar/perception-audit/sr-*/assets
docs/
  design.md                       # 方案设计与落地记录
  e3_obstacle_avoidance.md        # E3 双车道/障碍物设计
  perception.md                   # 感知契约、能力矩阵与传感器选型（草案）
  perception_audit.md             # 单目/雷达距离、距离率、TTC 实测报告
  radar_fusion.md                 # 雷达融合设计、约定与实测结果
  e331_cutin_braking.md           # E3.3.1 切入/急刹设计方案（已归档，未实施）
  sr_reconstruction_feasibility.md # SR 车载 HMI 环境渲染可行性（three.js 主路径）
  sr_render_contract.md           # SR 渲染契约：换渲染器时不能变的东西（Filament 移植约束）
  asset_spec.md                   # 素材规范：米制/锚点/材质槽/道路剖面，换风格不动几何
  prototypes/camera_smoke/        # 最小相机冒烟工程
reports/perception/               # 审计输出（本地生成，不入库）
```

## 运行

### 1. 启动 server

5 m/s 自动起步：

```bash
cd /Users/moks/Develop/git/webots/one
python3 server/src/main.py --speed 5
```

8 m/s：

```bash
python3 server/src/main.py --speed 8
```

空场景借道（E3.2，默认关闭）：

```bash
python3 server/src/main.py --speed 5 --avoid
```

动态前车跟随（E3.3.0，默认关闭）：

```bash
python3 server/src/main.py --speed 5 --follow
```

不带 `--speed` 时车辆静止，连接 Webots 后在 server 终端输入 `start`（3 m/s），用 `speed 5` 加速。

可选参数：

- `--speed N`：初始巡航速度（m/s）。
- `--manual`：以 manual 模式启动（直接用 `steer` 命令转向），默认 auto。
- `--display`：用 OpenCV 窗口显示回传画面。
- `--no-preview` / `--no-frames`：不写 `latest.jpg` / 抽样帧。
- `--record-all --record-max N`：保存前 N 帧连续的 client 原始 JPEG，用于回放回归。
- `--fault MODE --fault-after S --fault-duration S --fault-severity X`：故障注入，见下文。

server 终端命令（需要 TTY）：

```text
start            # 目标速度 3 m/s
speed 5.0        # 目标速度 m/s（auto 模式下即巡航速度）
stop             # 目标速度 0、制动 1
auto / manual    # 车道跟随 / 手动
steer 0.1        # manual 模式转向角 rad，正=右
status / help / q
```

### 2. 启动 Webots

GUI 直接打开 `client/worlds/track.wbt`，或命令行：

```bash
export WEBOTS_HOME=/Applications/Webots.app/Contents
/Applications/Webots.app/Contents/MacOS/webots \
  --mode=realtime --stdout --stderr \
  client/worlds/track.wbt
```

> `--mode=fast` 只适合批量回归；实时验证用 `realtime`。
> 如果本机已有 Webots 实例占用默认端口，追加 `--port=1371`。

### 3. 观察

`server/artifacts/run_<时间戳>/`：

- `latest.jpg`：最新回传画面（默认每 5 帧）；
- `frames/`：原始 client JPEG（默认每 20 帧；`--record-all` 时每帧）；
- `overlays/`：车道 BEV、掩码、拟合中心线、`e/ψ/κ/conf` 叠加图（2 Hz）；
- `surround/`：四路相机地面环视 BEV（2 Hz，`save_surround`）；
- `control.jsonl`：每帧输入/感知/控制/GT/故障标记；
- `replay_report.json`：回放回归结果（运行 replay 后生成）；
- `metrics.json`：帧率、模式计数、置信度分位、时延分位、圈数、GT 横向误差、故障帧数。

## M2 使用

### 回放回归

先采一段从第 1 帧开始、连续 20 Hz 的片段：

```bash
python3 server/src/main.py --speed 5 --record-all --record-max 400
# 另一个终端启动 Webots（fast 或 realtime），采集完成后杀掉 server
python3 server/tools/replay.py --run server/artifacts/run_<时间戳>
```

回放会用当前 `config.json` 重跑感知/策略，并与 `control.jsonl` 的在线结果逐字段比较；`passed=false` 时进程退出码为 1。采集必须从 run 第一帧开始且连续，否则检测器历史状态不一致。

### 故障注入

```bash
# 第 5 秒起全黑 4 秒
python3 server/src/main.py --speed 5 --fault black --fault-after 5 --fault-duration 4

# 第 5 秒起遮住图像右侧 55%，持续 8 秒
python3 server/src/main.py --speed 5 --fault occlude --fault-side right \
  --fault-severity 0.55 --fault-after 5 --fault-duration 8

# 每 20 个活动帧丢 1 帧，持续 8 秒
python3 server/src/main.py --speed 5 --fault missing --fault-period 20 \
  --fault-after 5 --fault-duration 8

# 冻结相机帧 4 秒
python3 server/src/main.py --speed 5 --fault freeze --fault-after 5 --fault-duration 4
```

支持 `blur | noise | darken | occlude | black | missing | freeze`。故障运行只用于安全行为验证，回放不自动重放注入。

## M2 实测（本机，2026-11-24）

### 8 m/s

| 指标 | fast 模式 | realtime |
| --- | --- | --- |
| 行驶 | 10.71 圈 / 2508.9 m / 48.2 s | 10.83 圈 / 2537.8 m / 343.2 s |
| 平均车速 | 7.8 m/s | 巡航 7.8 m/s（含起步/弯道全程 7.39 m/s） |
| GT 横向误差 | 平均 0.164 m，p95 0.411 m，最大 0.490 m | 平均 0.164 m，p95 0.410 m，最大 0.490 m |
| 越界 | 0 帧 | 0 帧 |
| 控制频率 | 133.8 Hz | 19.0 Hz |
| 感知 + 控制时延 | p95 4.15 ms | p50 4.08 ms，p95 6.11 ms |

8 m/s 下弯道约 7.4–7.9 m/s，两种模式均 0 越界、全部 auto。实时长跑 343 s，置信度均值 0.778 / p05 0.546。p95 0.3 m 的原目标未达到（实际 0.41 m），主要误差来自 15 m 半径弯道的稳态外侧偏差与曲线出口残余偏移。

### 弯道冷启动

在 15 m 弯道中间停车、杀 server、5 s 后重启：server 冷启动 bootstrap 重新识别车道，16.8 s 内行驶 140.3 m / 0.599 圈，0 越界，最大 GT 横向误差 0.502 m，全部 auto。

### 回放回归

从第 1 帧采集 400 帧连续画面后重放，`steer/speed/confidence/e/psi/kappa` 最大偏差 0.000000，报告通过。

### 故障注入（5 m/s，fast）

| 故障 | 结果 |
| --- | --- |
| `black` 4 s | lane_lost 停车；结束后自动恢复，0 越界、最大 GT 0.489 m |
| `occlude` 右 55% / 8 s | 单边跟踪继续行驶，全部 auto，0 越界、最大 0.485 m |
| `missing` 每 20 帧丢 1 帧 / 8 s | 8 次 `no_frame` 单帧 stop，其余 auto，0 越界 |
| `freeze` 4 s | 0.5 s 后锁存 `stale_frame` stop，结束后恢复，0 越界 |
| `blur` severity 0.8 / 6 s | 白色边线仍可检测，全部 auto，0 越界 |

## 场景升级 E1/E2（2026-11-25）

E1/E2 当时在保持 `track.json` 的 4 m 单车道几何、白线位置和 server 感知参数不变的前提下，完成了道路与路边环境升级：

- 道路表面改为本地化的 Webots `StraightRoadSegment` / `CurvedRoadSegment`，宽 4.4 m（4.0 m 车道 + 0.2 m 路肩），两侧带 0.8 m 人行道。E3.0 已把车道改为同向双车道 2 × 3.5 m，路面约 7.4 m。
- 增加 `StopSign`、`SpeedLimitSign`、`CautionSign`、`YieldSign`，位置由 `track.json` 的 `scenery.signs` 按弧长/左右侧生成。
- 内场增加 `ParkingLines` 和 3 辆静态 `Car`（`controller "<none>"`，仅视觉/后续识别用）。
- 交通灯、斑马线和动态车辆暂不加入；它们会影响交通规则或白线检测，留到后续阶段。

验证结果：

| 检查 | 结果 |
| --- | --- |
| 8 m/s headless smoke | 2.16 圈 / 505.7 m，0 越界，全部 auto，置信度均值 0.792，最大 GT 0.491 m |
| 5 m/s headless smoke | 1.40 圈 / 327.5 m，0 越界，全部 auto，置信度均值 0.784 |
| 400 帧回放回归 | `steer/speed/confidence/e/psi/kappa` 最大偏差 0.000000 |

一个实测注意点：Webots 默认浅色 `Pavement` 会进入白色车道掩码，导致置信度降到约 0.49、出现 21 帧越界；将人行道 `colorOverride` 调暗到 0.35 后恢复到 0.79 左右、0 越界。后续更换人行道材质时应保持其亮度低于 `lane.value_min`。

## E3.0 双车道（2026-11-25）

E3.0 在 E1/E2 场景上把单车道升级为**同向双车道**，暂不加入障碍物和变道：

- `track.json` 增加 `lane_count=2`、`start_lane=0`，车道宽改为 3.5 m，路面净宽 7.0 m；`scenery.road` 增加 `number_of_forward_lanes` 和中心虚线 `dash/gap` 配置。
- 生成器绘制两条外侧实线和一条中心虚线；车辆从右车道中心 `(-20, 13.25)` 起步。
- `Track` 增加 `lane_offset/lane_pose/start_pose`；`TrackEvaluator` 用道路中心线算进度和圈数，用目标车道中心线算横向误差，日志记录 `lane_index/lane_offset_m/lane_width_m`。
- `LaneDetector` 仍只跟踪 ego lane，不要求同时识别三条线；新增 `start_centered` 初始先验，避免起步时把一条实线/虚线误判成对侧边界。中心虚线间隙由逐行跟踪、记忆和单边推断处理。
- 双车道的 3.5 m 车道宽和单边推断重新核对；`line_bias=0.17 m` 暂沿用，后续换材质/线宽时再标定。相机、Pure Pursuit 和 20 Hz 控制周期保持不变化。
- 详细设计见 [docs/e3_obstacle_avoidance.md](docs/e3_obstacle_avoidance.md)。

验证结果：

| 检查 | 结果 |
| --- | --- |
| 8 m/s headless smoke（60 s fast） | 11.435 圈 / 2678.54 m，0 越界；GT 平均 0.147 m、p95 0.444 m、最大 0.528 m；auto 6736、degraded 80、stop 0 |
| 8 m/s 60 s realtime | 1.776 圈 / 416.01 m，0 越界；GT 平均 0.130 m、p95 0.417 m；18.75 Hz；auto 1069、degraded 9 |
| 置信度 / 时延 | fast：均值 0.725、p05 0.381，server p95 4.04 ms；realtime：均值 0.746、p05 0.441，p95 4.92 ms |
| 400 帧回放回归（5 m/s） | `steer/speed/confidence/e/psi/kappa` 最大偏差 0.000000 |
| 单测 | 59 个通过 |

双车道仍采用“右车道起步、默认不变道”的基线；E3.1 加入静态障碍物跟停，E3.2 在 `--avoid` 下增加空场景借道绕行；动态障碍物留到 E3.3+。

## E3.1 静态障碍物跟停（2026-11-25）

E3.1 在双车道基线上加入静态交通锥/车辆检测，**只做跟停，不做绕行**。定位是 **AEB 的静态障碍物纵向跟停子集/演示，不是完整 AEB**：当前场景（平坦封闭、白天、静态目标、已知颜色、8 m/s、8 m 停车）用单目足够，暂不需要雷达或双目；动态切入/前车变速/TTC 优先加毫米波雷达 + 相机，夜间/低纹理/未知障碍再评估双目/深度/激光。完整 AEB 还需要独立制动、冗余和失效运行。

- `track/scenarios/e31_static.json`：蓝色静态车挡住右车道，橙色交通锥在左车道作为干扰；`e31_cone.json` 反过来让交通锥挡道。
- [server/src/perception/obstacles.py](server/src/perception/obstacles.py)：在图像空间做颜色/尺寸检测，取检测框底部中心反投影到地面，输出 `kind/forward/lateral/width/confidence`。不使用 Webots `Camera.recognition`。
- [server/src/decision/obstacle_gate.py](server/src/decision/obstacle_gate.py)：障碍物路径门控（`Pipeline` 只装配和输出）。只有落在 ego lane 走廊内的最近障碍物会限速；距离 ≤ 8 m 时制动并**锁存 stop**，直到 server 重启或人工 `stop`/重新起步，避免检测闪烁导致再次起步。
- 障碍物真值只用于生成场景，server 控制链路只读相机；`control.jsonl` 记录检测列表、`obstacle_stop` 和 `obstacles` 指标。
- 场景世界通过 `tools/gen_track.py --scenario ... --out ...` 生成，基础 `track.wbt` 仍保持无障碍。

运行方式：

```bash
make gen-obstacle      # 生成 client/worlds/track_obstacle.wbt（车辆挡道场景）
make demo-obstacle     # Webots GUI + server
make smoke-obstacle    # 无界面检查检测、跟停、0 越界
```

换交通锥挡道场景：

```bash
make gen-obstacle OBSTACLE_SCENARIO=track/scenarios/e31_cone.json \
  OBSTACLE_WORLD=client/worlds/track_obstacle_cone.wbt
make smoke-obstacle OBSTACLE_WORLD=client/worlds/track_obstacle_cone.wbt
```

实测：

| 场景 | 结果 |
| --- | --- |
| 基础无障碍 8 m/s smoke | 1.495 圈 / 350.29 m，0 越界；无 false obstacle |
| 车辆挡道 8 m/s smoke | 15 s 内进入 `follow` 后 `stop` 锁存；car 检测 126 帧、cone 39 帧；0 越界 |
| 交通锥挡道 8 m/s smoke | 15 s 内 `follow` 后 `stop` 锁存；cone 检测 71 帧、car 127 帧；0 越界 |
| 400 帧 E3.0 回放 | 开关障碍物检测后仍为 0 偏差 |
| 0.6 s server SIGSTOP（8 m/s） | 恢复后 1.839 圈 / 430.89 m，0 越界；客户端保持最后转向、未触发重连 |

限制：颜色检测依赖场景约定（橙色锥桶、蓝色车身），不是通用车辆检测；E3.1 本身不做绕行、动态障碍物和后方变道盲区；也未引入雷达/双目，触发条件见 [E3 设计](docs/e3_obstacle_avoidance.md) 第 5.3 节。

## E3.2 空场景借道绕行（2026-11-25）

E3.2 在 E3.1 跟停之上增加**受控借道**，边界是“空场景 + 左车道空闲 + 无后方来车”：

- 静态车挡右车道时，前视相机确认相邻左车道 30 m 内无目标；`--avoid` 下减速、向左偏移 3.5 m、通过 blocker、再回右车道。
- [server/src/decision/avoidance.py](server/src/decision/avoidance.py)：`cruise → shift → pass → return` 状态机；默认关闭，E3.1 场景仍只跟停。
- 目标左车道由第二个 `LaneDetector` 跟踪，每次借道开始时重置；主检测器继续跟踪右车道，完成后再 handover。车道仲裁（哪个模型驱动控制、handover 稳定帧、车道丢失）在 [server/src/decision/lanes.py](server/src/decision/lanes.py)。
- 借道期间用 ego 半宽 + 近距宽度裁剪 + 曲率上限判断实际路径间距，避免跨中心虚线时主模型抖动或检测框裁切导致误停。
- `track/scenarios/e32_static_avoid.json` 生成 `client/worlds/track_obstacle_avoid.wbt`；基础 `track.wbt` 和 E3.1 场景不受影响。

运行方式：

```bash
make gen-avoid
make demo-avoid      # server 自动加 --avoid
make smoke-avoid     # 8 m/s 更严格；默认 5 m/s
make regression-avoid
```

实测：

| 场景 | 结果 |
| --- | --- |
| 8 m/s fast smoke（22 s） | 2.049 圈 / 480.3 m；starts 2 / passes 2 / completes 2 / aborts 0；最大 offset 3.5 m |
| 道路边界 | `off_road_frames=0`；最近近距横向间距 2.482 m；server p95 8.25 ms |
| 5 m/s fast smoke（22 s） | 1.349 圈 / 316.04 m；2 次借道完成；0 驶出道路 |
| 400 帧避障回放 | `steer/speed/confidence/e/psi/kappa` 最大偏差 0.000000 |
| 单测 | 82 个通过 |

限制：借道控制仍未使用侧后相机；新增的四路相机只用于地面环视 BEV，不能证明真实交通下的变道安全。只在同向双车道、左车道空闲、静态目标的场景中验证。真实变道前应优先把侧后相机接入目标检测/跟踪。

## E3.3.0 动态前车跟踪与跟随（2026-11-25）

E3.3.0 在静态障碍物基线上加入**单目动态前车**：前车在 ego lane 前方巡航、停车、再起步，自车需要稳定跟车并停在其后。

- [server/src/perception/tracking.py](server/src/perception/tracking.py)：按 kind + 前向/横向门限关联检测，输出 track id、短时中值距离和 0.8 s 滚动距离变化率；距离变化率只用于诊断，不作为控制前馈。
- [server/src/decision/following.py](server/src/decision/following.py)：`desired = 10 m + 1.5 s × v_ego`，目标速度 `0.6 × (gap - desired)`；间距不足时锁存 `hold`，目标速度回到 2.0 m/s 以上才解除，避免检测抖动导致反复停车。
- 速度目标平滑 + 前馈：发布给管线的速度上限做 EMA（`cap_filter_tau_s=0.4`）+ 加速度限幅（`cap_accel_mps2=1.2`）；雷达/融合前车（`sigma_rate` 可信）改用带前馈的 ACC 律 `v_pub = v_lead + 0.6·(gap − desired)`（`v_lead = v + range_rate`，`acc_feedforward` 默认开），把 ego 车速移出代数式、只留间距积分，从源头消掉约 1 Hz 前后窜动。单目无可信测速仍用间距律；间距律、hold/resume 与停车立即生效不改；`hold` 时平滑归零、再起步是缓坡。
- 相机画面点头修复：相机刚性装在车身上，车身**俯仰**会带得画面上下晃。用 IMU（trace 已记 `roll/pitch/gyro`）实测 follow 高频俯仰约为纯车道保持的 1.5 倍；跟停时 `brake=1` 会带来约 0.7° 俯仰（1°≈8 px）。修复在物理层：`VisionCar.proto` 悬挂弹簧 100000→140000 N/m、阻尼 4000→9000，质心 z 0.55→0.42。实测同段 5 m/s 雷达跟车俯仰 std 0.40→0.20°、>1 Hz 分量 0.18→0.086°，最小间距 11.67 m、0 越界不变。没有把急停改成缓坡：降低 `cap_accel_mps2` 会让最小间距掉到 9 m，是用安全换舒适。
- [client/controllers/lead_car/lead_car.py](client/controllers/lead_car/lead_car.py)：场景前车按 `track.json` 的车道中心运动，速度曲线为 0–10 s 4 m/s、13 s 停车、18–22 s 加速、之后 3.5 m/s；前车真值不进入 ego 控制。
- 默认关闭，`--follow` 显式启用；`--avoid` 与 `--follow` 互斥。E3.1/E3.2 的行为不变。
- 目标丢失：最后距离 >15 m 时低速（3 m/s）搜索；近距离或已经停车时保持 `hold`，不继续盲目前进。

运行方式：

```bash
make gen-follow
make demo-follow      # server 自动加 --follow
make smoke-follow     # 默认 5 m/s；SPEED=8 更严格
make regression-follow
```

实测：

| 场景 | 结果 |
| --- | --- |
| 5 m/s fast smoke（26 s） | 1.433 圈 / 335.69 m；hold 1 / resume 1；最小检测间距 10.63 m；0 越界；server p95 5.79 ms |
| 8 m/s fast smoke（26 s） | 1.427 圈 / 334.17 m；hold 1 / resume 1；最小检测间距 10.72 m；0 越界；server p95 5.84 ms |
| 400 帧跟车回放 | `steer/speed/confidence/e/psi/kappa` 最大偏差 0.000000 |
| 单测 | 93 个通过 |

限制：只验证同车道慢速前车，不包含切入、行人、交通灯或真实交通博弈；前车依赖蓝色车身和场景约定，近距离会遮挡部分车道线，因此用较大间距和保守丢失策略。完整 TTC/自动紧急制动和真实变道仍不在本阶段范围。单目的实际误差边界见下文“感知规范与量化审计”。

## 感知规范与量化审计（2026-11-27）

进入 E3.3.1 之前，先用现有录制数据量化单目的实际能力，并把感知接口与能力矩阵固化成规范：

- 审计工具 `server/tools/perception_audit.py`（`make perception-audit`，或 `AUDIT_RUN=... make perception-audit`）只把场景真值用于离线评估，输出逐帧 CSV、summary JSON 和图，证据在 `reports/perception/`。
- 两条独立数据：5 m/s 黄金回放的 400 帧（真值 11.0–24.0 m）和新的 3 m/s 录制 600 帧（11.9–28.3 m）。3 m/s 那组把间距拉到 28 m，覆盖了更远的距离和弯道盲区。

结果摘要（误差对前车后表面的 x 方向间距）：

| 真值间距 | 单目距离 MAE | p95 |
| --- | --- | --- |
| 10–12 m | 0.37–1.13 m | 0.7–2.6 m |
| 16–18 m | 1.58–2.27 m | 5.3–5.4 m |
| 20–24 m | 2.3–2.9 m | 3.1–6.4 m |
| 26–28 m | 3.4 m | 3.9 m |

距离变化率不可用：原始逐帧差分 RMSE 9–12 m/s，跟踪输出在真实接近时 RMSE 1.5–2.5 m/s、12–15% 符号相反，只有 4–56% 的接近帧能给出 TTC 估计（p95 误差 7–25 s）。另有两个结构性问题：

- 4 m 关联门限小于远距逐帧跳变，同一前车会裂成多条轨迹（11–55% 的帧存在多余轨迹，干净单目跑 27–31% 的帧处于 `lost`）。
- 15 m 半径弯道上，前车超过约 18 m 弧长（方位约 34°）就离开 68.8° 水平视场（600 帧里 122 帧无检测，全部在视场外；视场内 0 丢帧）。丢失后 follower 以 3 m/s 盲目前行。

结论：单目只在约 12–16 m 内可用，E3.3.0 成立是因为把间距压在 10–12 m 并配合 hold/丢失降速；它不支撑加塞/急刹所需的 20–50 m 距离与 TTC。感知契约、能力矩阵和验收指标见 [docs/perception.md](docs/perception.md)，完整数据见 [docs/perception_audit.md](docs/perception_audit.md)。

## 雷达 + 相机融合原型（2026-11-27）

车辆增加 77 GHz `Radar`（±45.8°、1–80 m、带噪声），client 每帧上传 `radar.targets`，trace 记录 `radar_raw`，回放可逐位复现。`--radar` 启用融合（未指定 `--follow`/`--avoid` 时隐含 `--follow`）；单目默认路径不变。雷达给纵向距离/距离率，相机保留类别与横向；未匹配的在车道内目标成为 radar-only track（加塞雏形），距离率用 EMA(α=0.3) 平滑。设计、约定和完整数据见 [docs/radar_fusion.md](docs/radar_fusion.md)。

同一段 5 m/s 600 帧的对比：

| | 单目 | 雷达融合 |
| --- | --- | --- |
| 距离 MAE（12–28 m） | 1.39 m，随距离增长 | **0.15 m**，基本平坦 |
| 距离 p95 | 3.1 m | **0.59 m** |
| 距离率 RMSE（接近时） | 1.5–2.5 m/s（单目跑） | **0.31 m/s** |
| 距离率符号翻转 | 12–15% | **2.3%** |
| 被消费的间距误差 MAE | 2.62 m（单目跑） | **0.48 m** |
| 覆盖 | 478/599 帧 | 505/599 帧 |

3 m/s 段距离率 RMSE 0.34 m/s、符号翻转 1.9%；TTC 4–10 s 误差 5 m/s 段 0.43 s MAE / 1.21 s p95，3 m/s 段 0.38 s / 1.35 s。**1–4 s 的 AEB 区间当前场景没有样本**，要等 E3.3.1 的急刹场景才能验收 0.2 s 目标。

另有四条让闭环成立的规则：雷达有目标时，未被雷达确认的单目 car 轨迹会被丢弃（锥桶保留，雷达零目标时回退单目）；雷达给的是几何间距，比旧单目视距大约 1.3 m，因此雷达模式下把 hold 带宽从 1 m 放宽到 2.5 m，而不是把雷达偏置回旧参考；选择前车时同一位置优先 fusion/radar 而非纯 mono（更近的不同障碍物不会被跳过）；**丢失策略用最后测得的接近速度而非只看 ego-x 间距**——可信距离率（带 `sigma_rate`，即雷达/融合）显示仍在接近或间距进入 9 m 停车带才停车，正在远离则低速搜索（单目距离率噪声大不可信，退回旧的 15 m 间距规则）。

验证：`make smoke-radar` 通过（hold 1 / resume 1、最小间距约 11.7 m、0 越界；smoke 用 `--max-sim-seconds` 固定 26 s 仿真窗口）；`make regression-radar` 新录制 400 帧回放 `steer/speed/confidence/e/psi/kappa` 全部 0.000000。

丢失策略实测（3 m/s、30 s 窗口，雷达覆盖到约 24 m 弧长后丢前车）：停车帧 148 → 25，圈数 0.228 → 0.305，最小间距 12.38 m、0 越界、hold 1 / resume 1。前车在弯道远离时 ego 不再原地停住。

多圈鲁棒性（2026-11-27）：开环脚本前车在闭环会永远绕行，旧的“丢失即固定 3 m/s 搜索”比前车（3.5–4 m/s）慢，自车逐圈落后→停住→被前车套圈穿过（240 s 3 圈：off_lane 0→58→1004，最小间距 2.81 m）。修复（雷达可信路径，单目不变）：丢失且远离时按最后测得车速巡航（`lost_search_at_lead_speed`）保持车距；“接近才停”只在 `lost_hold_max_gap_m=28 m` 包络内成立，超出即视为幻影接近改搜索；条件解除释放陈旧 hold。240 s 复测：3.45 圈、每帧都有前车、0 越界、hold 2 / resume 2、最小间距 11.6–12.6 m，不再停车/被套圈。（若自车因其它原因长停，开环前车仍可能更久后套圈——场景固有。）

限制：单前向雷达在 15 m 半径弯道约 24 m 弧长后仍会丢失前车，覆盖传感器仍是前置条件；1–4 s TTC 区间与切进行为尚未实现。E3.3.1 应在雷达路径上实现，并把覆盖传感器、1–4 s TTC 场景和切进行为作为前置条件。

## SR HMI 行车环境渲染（F2，2026-11-30）

用感知输出驱动车载 HMI 风格的 3D 周边画面，**离线、不影响控制链路**。渲染主路径是 three.js；Rerun 仅作 Debug（trace 原文/时序/真值叠加）。

- 为什么这么做、边界在哪：[docs/sr_reconstruction_feasibility.md](docs/sr_reconstruction_feasibility.md)
- 换渲染器（Filament 等）时什么不能变：[docs/sr_render_contract.md](docs/sr_render_contract.md) —— 坐标/单位、`scene.json` 字段语义、几何规则、视觉规则、性能预算、移植待验证项
- 新素材怎么做才合规：[docs/asset_spec.md](docs/asset_spec.md) —— 米制、底面中心锚点、材质槽、道路剖面规范

```bash
make sr-record    # Webots 里录到一圈或停车（SR_LAPS/SR_STALL），产物在 server/artifacts
make sr-play      # 导出最近一次 track.wbt 的 run，并在 :8000 起 viewer（会打印 URL）
```

`sr-record` 自己起 server 和 headless Webots，`sr-play` 自己挑 run，不需要传 `SR_RUN`、`SR_ROAD` 或 `PYTHON`。默认录到 **1 圈**、停车 **8 s** 或硬上限 **180 s** 自动结束，可用 `SR_LAPS`/`SR_STALL`/`SR_SECONDS` 覆盖。`sr-record` 默认 `SR_LANE_SEARCH=1.2`（放宽弯道跟踪窗）并关闭障碍物门限（`track.wbt` 的黄色中心线会被锥桶检测误判）；当前可录满 1 圈：`run_20261201-142706` 为 1.000 圈 / 50.95 s，score p50 0.34 m / p95 0.98 m。第一个弯仍有约 0.4 s 的短暂停车，随后恢复。

选 run 的规则：server 把客户端上报的世界名写进 `run.json`，`sr-play` 只接受 `SR_WORLD`（默认 `track.wbt`）录的那一次，避免把 smoke/跟车/避障的录像当成 SR 场景；旧录像没有 `run.json` 时回退到最新一次并打印 warning，也可以显式 `SR_RUN=...` 指定。

需要细粒度控制时还有：

```bash
make sr-export SR_RUN=server/artifacts/run_xxx SR_ROAD=map SR_SCORE=1   # 地图对照 + 偏差评分
make sr-view   SR_RUN=server/artifacts/run_xxx                          # 只起服务，不导出
make assets                                                            # 拉取 Kit Cidade 资产
```

**道路由感知生成（2026-11-30 变更）**：默认 `--road sensor`，路面由逐帧车道模型（`e/ψ/κ`）沿自车轨迹累积重建，**不读 `track.json`**；`--road map` 仅作对照。重建按 0.5 m 栅格累积多帧观测、按弧长重采样成有序中心线，亮度编码观测次数，没人看过的位置就是空洞。

实测（`run_20261127-144402`，1889 帧，雷达跟车）：779 个栅格 → 重采样 429 点 / 238.8 m（环道周长 234 m），与仿真真值车道中心横向偏差 **p50 0.317 m / p95 0.878 m / max 1.69 m**。可信视距 12 m 是量出来的，不是猜的：

| 视距 | p50 | p95 |
| --- | --- | --- |
| 10 m | 0.28 m | 0.50 m |
| 15 m | 0.52 m | 2.02 m |
| 20 m | 1.26 m | 5.19 m |
| 28 m | 3.01 m | 11.06 m |

**中心线拟合**：栅格累积线逐点仍有 ±0.3 m 横向噪声，直接连成带子，曲率会在 ±0.9 1/m 间跳（赛道最紧的弯才 0.0667 1/m），画面上就是锯齿。每点用 ±7.5 m 邻域做 `x(t)/y(t)` 二次最小二乘，取中心值和一二阶导，得到位置、切向、曲率三者一致的平滑线，且不做积分所以无漂移。拟合后相邻点 |Δκ| p95 从 0.566 降到 **0.0045**，κ 分布 sd 0.0364（真值 0.0325）。

**只画附近**：路面、路侧环境、覆盖带、tiles 和 props 都按自车前方 80 m / 后方 40 m 裁切，窗口外用雾淡出，看不到硬切边。`R` 键或「全路径」按钮切到固定三分之四俯视，关闭裁切与雾，一次展示整条重建路径；再按返回局部视角。闭环段在渲染层把段首复制到段尾，窗口跨越接缝时不会闪断。

**路面是扫掠出来的，不是 tile 拼的**：导出器给一条 14 点横断面（**双车道 7 m**、路缘石顶 0.16 m、人行道 0.8 m、绿化 1 m、中心标线），渲染器沿重建中心线扫掠成连续曲面，**每个站位的路宽都精确等于 7.000 m**。中心线在 `+1.75`——ego 在右车道，路面向左多出一条对向车道，和 Webots 里的 7 m 一致。刚性 tile 拼曲线必留楔形缝（缝宽 ≈ `L²/(8R)`，5.38 m 段在 15 m 弯上就是 24 cm），缩小 tile 只是把缝变小，不会归零。改风格 = 改剖面表或材质表，不动几何——详见 [docs/asset_spec.md](docs/asset_spec.md)。

**路边景物来自仿真，不是编的**：`tools/gen_track.py` 在 Webots 世界里放 33 个简单实体（`Solid` + 一个 `Box`，尺寸按素材档），每个带 `model "<glb 路径>#<序号>"` 和 `recognitionColors`；相机挂 `Recognition { occlusion 1 }`，每帧把"实际看到哪些"写进 trace；导出器只画被报告过的那些，并用「清单目标高度 ÷ glb 自身高度」算缩放，保证画出来的楼和仿真里被识别的那块一样大。`meta.props_source` 为 `sensor` 才是这条路径，`synthetic` 是旧 trace 的兜底（随机布点），看到它就该重录。实测 12 s / 0.75 圈跑完，33/33 全被扫到。

**路边布点**：`static.props` 由导出器生成（33 项 / 10 个模型），渲染器只按 `model + x/y/yaw/scale` 摆 `InstancedMesh`。被用到的 glb 会拷进 `<run>/models/`，每个 run 自包含。

已实现：自车/轨迹、感知重建路面（多段、带洞、曲率连续、两端淡出）、路边资产、相机/雷达覆盖扇区、逐帧感知车道带（`L` 开关）、雷达点（接近红/远离蓝）、融合/radar-only 目标框、相机 PIP、四路环视地面 BEV PIP（前相机弯道丢线时用环视黄线兜底）、速度/间距 HUD；追尾（越肩）/俯视/自由视角，`R` 全路径演示，20 Hz 数据插值回放。

边界：3D 场景只显示前相机 ±34°、雷达 ±45.8° 的观测扇区，不声称 360° 目标感知；右下角 `surround` 是四路相机地面 BEV，只补地面覆盖。**位姿仍来自 `gps/yaw`（仿真定位），所以是"感知几何 + 仿真位姿"，不是纯感知 SLAM**；几何只覆盖车走过和看到过的走廊，第一圈之前没有路；Kit Cidade 资产已下载但尚未布点。进展、复现命令与下一步见可行性稿 [§5.1](docs/sr_reconstruction_feasibility.md#51-进展与交接2026-11-27)。

## 测试

```bash
python3 -m unittest discover -s server/tests -v
```

180 个用例覆盖协议/单位、环道几何与按车道 scenery 配置、双车道线跟踪与冷启动、障碍物检测/路径门控/跟停/锁存、空场景借道/回原车道/目标车道丢失、车道仲裁与借道后 handover、动态目标关联/距离变化率/保距停车与再起步、雷达目标解析/几何约定/融合关联/EMA/TTC、Pure Pursuit 符号/限速/横向偏移、auto/manual 管线、安全门控、链路回退、故障注入、回放对比、世界生成（中心线黄/边界白/抑制 Road PROTO 默认白线/标线无高光）、四路环视 BEV（相机偏航/地面投影/四象限覆盖）和 SR 场景流导出（坐标换算/雷达世界点/道路边界/帧拷贝/感知道路重建/无效帧过滤/15 m 弯道曲率保持/布点不侵入车道/布点可复现）。

## 已知事项

- 速度单位：协议、server、算法统一 **m/s**；Webots `vehicle.Driver` 的 `setCruisingSpeed/getCurrentSpeed` 使用 **km/h**，client 在边界换算（`units.py`，已有单测）。
- 前相机在车头（`translation 3.2 0 0.9`，离地 1.3 m，俯仰 `0.20`），左/右/后相机在车身两侧和尾部（宽 FOV、向下俯视），只用于地面环视 BEV；client 的 `cameras` 列表和 `header.cameras` 携带四路标定/偏移，server 相机模型参数在 `config.json` 的 `camera` 段。
- 雷达安装在车头 `(3.2, 0, 0.5)`，水平 ±45.8°、1–80 m。Webots 雷达量的是目标**包围盒中心**、方位角正=右、速度正=远离；换算常量在 `config.json` 的 `radar` 段（`target_center_offset_m=1.35`、`target_overhang_m=0.35`、`range_bias_m=0.08`、`lateral_sign=-1`），换车或换几何后必须用审计工具重新标定。
- Webots 雷达对脚本前车的原始速度噪声 sd≈0.66 m/s（配置值是 0.05，但遥移动演员会引入抖动），融合用 EMA(α=0.3) 后实测 0.2–0.5 m/s；真实多普勒雷达不需要这么大滤波。
- `--radar` 只影响跟车分支，E3.1 静态障碍逻辑不变；雷达设备始终采样，因此新录制的 trace 都带 `radar_raw` 和融合 debug。5 m/s `make smoke-radar` 是当前验收基线；3 m/s 弯道尾段的“原地久停”已由丢失策略（按接近速度判断）修正，剩下的是覆盖盲区。
- 弯道内侧边线可能移出相机视野，单边推断使用 `line_bias=0.17 m` 标定；后轴偏移只用于诊断，不用于在线门控（短弧曲率噪声大）。
- M2 单车道 8 m/s 下 p95 横向误差 0.41 m；E3.0 双车道 p95 0.444 m、最大 0.528 m，仍低于 0.8 m 的 3.5 m 车道越界阈值。原定 0.3 m 目标尚未达到；提高转向增益到 1.08 会失稳，不建议直接调高。
- `freeze` 依赖图像 hash 检测；图像持续不变 0.5 s 会锁存停车，直到画面恢复变化。
- 链路抖动/录制阻塞：server 的 trace、帧、overlay、preview 写入已放到后台线程；client 一次超时不再立刻断开，而是保持上一转向、降速，累计 1 s 才重连。这样短暂 I/O 卡顿不会把方向盘突然回正导致出轨。
- E3.2 借道默认关闭，必须用 `--avoid`（或 `make demo-avoid` / `make smoke-avoid`）；E3.1 场景不会因目标左车道有锥桶而误触发借道。借道假设左车道空闲且无后方来车，不是真实交通下的安全变道。
- 借道期间 `off_lane` 会按右车道统计并明显增加，这是预期；安全指标改用 `off_road_frames` 和最近横向间距。E3.2 smoke 的判定是“0 驶出道路 + 借道完成 + 近距横向间距 >1.8 m”。
- `track.wbt` 是生成文件，请不要手改；修改 `track/track.json` 的几何或 `scenery` 后重新运行 `tools/gen_track.py`。
- `client/protos/road|traffic|appearances|geometries|street_furniture` 是本地化的 Webots traffic 资源，保留 Cyberbotics license 头；不要依赖 `webots://projects/...`，当前本机安装没有这些 PROTO 源文件。
- 标志和 E1/E2 停车区车辆仍只做场景；E3.1/E3.2 的 `track_obstacle*.wbt` 静态车/交通锥才参与检测；E3.2 的借道只在 `--avoid` 的空场景假设下启用；E3.3.0 的 `track_dynamic_lead.wbt` 前车由场景控制器驱动，ego 只通过相机观测它。标志识别、切入/行人、交通规则是后续工作。
- E3.3.0 的跟车用“期望时距 + 比例间距”控制，不把单目距离变化率直接当前馈。近距离跟车会遮挡车道线，因此最小间距设为 10 m、时距 1.5 s；8 m/s smoke 仍保持 0 越界。前车丢失时远距离低速搜索、近距离停车，不宣称真实交通下的安全跟车。
- Webots 初始 `Viewpoint` 已修正为俯瞰整条赛道；如果 3D 窗口只看到车载相机画面，关闭 `Overlays` → `Camera Overlays` 或点相机图标；如果显示 `No Rendering`，按 `Cmd+4`（Windows/Linux `Ctrl+4`）恢复渲染。
