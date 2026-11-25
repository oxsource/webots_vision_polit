# Webots 视觉自动驾驶 Demo

基于 Webots + 阿克曼车辆的视觉自动驾驶 demo。**M0**（client/server 骨架与 TCP 直通）、**M1**（封闭环道 + 传统 CV 车道检测 + Pure Pursuit）、**M2**（回放回归 + 弯道冷启动 + 8 m/s 评测 + 故障注入）、**E1/E2**（Webots traffic 道路表面、路缘、交通标志与停车区）、**E3.0**（同向双车道 + 中心虚线 + 按车道评测）、**E3.1**（静态交通锥/车辆检测与跟停，AEB 纵向子集演示）均已完成。

## 快速验证（Makefile）

常用目标（`make help` 查看全部）：

```bash
make check        # py_compile + 71 个单测
make smoke        # 无界面启动 server + Webots 约 12 s，打印圈数/越界/帧数
make smoke-obstacle # 静态障碍物场景，检查检测、跟停和 0 越界
make regression   # 连续采集 400 帧并做回放黄金值对比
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
make clean-artifacts    # 删除 server/artifacts（会删掉运行证据）
```

`make smoke` / `make regression` 需要 Webots 和一个 `timeout` 命令（Homebrew `coreutils`，或 `make ... TIMEOUT=/path/to/timeout`）。

## 目录

```text
client/
  webots.yaml                     # Webots R2025a 项目标记
  worlds/track.wbt                # 无障碍环道（由 tools/gen_track.py 生成）
  worlds/track_obstacle*.wbt      # E3.1 静态障碍物场景
  protos/                         # 本地化 Car + 道路/交通标志资源
  protos/road/                    # Road/StraightRoadSegment/CurvedRoadSegment + 纹理
  protos/traffic/                 # Stop/SpeedLimit/Caution/Yield/ParkingLines/TrafficCone
  protos/appearances/             # Asphalt/Pavement + 纹理
  protos/VisionCar.proto          # 继承 Car，挂相机/GPS/IMU/Gyro
  controllers/autopilot/          # 20 Hz 取图 + TCP + Driver 执行 + 断连降级
  config/client.json
track/track.json                  # 赛道参数唯一来源（世界与评测共用）
track/scenarios/                  # E3.1 静态障碍物场景（不进控制真值）
tools/gen_track.py                # 从 track.json + 可选 scenario 生成世界
server/
  config.json                     # 相机/车道/策略/安全/故障参数
  src/main.py                     # TCP 服务、握手、日志、故障注入、可选预览
  src/protocol.py                 # 长度前缀协议（与 client 侧保持同步）
  src/pipeline.py                 # auto/manual + 感知/策略 + 安全门控
  src/perception/lanes.py         # 地面 BEV、车道拟合、冷启动 bootstrap
  src/perception/obstacles.py     # 图像颜色检测 + 地面反投影 + 跟停观测
  src/policy/pure_pursuit.py      # Pure Pursuit + 曲率限速
  src/faults.py                   # blur/noise/darken/occlude/black/missing/freeze
  src/track.py                    # 环道几何 + GPS 真值投影（仅评测）
  src/safety.py
  src/teleop.py
  src/logger.py
  tools/replay.py                 # 回放回归
  tests/                          # 71 个单测
Makefile                          # check/smoke/regression/demo
docs/
  design.md                       # 方案设计与落地记录
  e3_obstacle_avoidance.md        # E3 双车道/障碍物设计
  prototypes/camera_smoke/        # 最小相机冒烟工程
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

双车道仍采用“右车道起步、默认不变道”的基线；静态障碍物已由 E3.1 加入，绕行和动态障碍物留到 E3.2+。

## E3.1 静态障碍物跟停（2026-11-25）

E3.1 在双车道基线上加入静态交通锥/车辆检测，**只做跟停，不做绕行**。定位是 **AEB 的静态障碍物纵向跟停子集/演示，不是完整 AEB**：当前场景（平坦封闭、白天、静态目标、已知颜色、8 m/s、8 m 停车）用单目足够，暂不需要雷达或双目；动态切入/前车变速/TTC 优先加毫米波雷达 + 相机，夜间/低纹理/未知障碍再评估双目/深度/激光。完整 AEB 还需要独立制动、冗余和失效运行。

- `track/scenarios/e31_static.json`：蓝色静态车挡住右车道，橙色交通锥在左车道作为干扰；`e31_cone.json` 反过来让交通锥挡道。
- [server/src/perception/obstacles.py](server/src/perception/obstacles.py)：在图像空间做颜色/尺寸检测，取检测框底部中心反投影到地面，输出 `kind/forward/lateral/width/confidence`。不使用 Webots `Camera.recognition`。
- `Pipeline` 增加障碍物路径门控：只有落在 ego lane 走廊内的最近障碍物会限速；距离 ≤ 8 m 时制动并**锁存 stop**，直到 server 重启或人工 `stop`/重新起步，避免检测闪烁导致再次起步。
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
| 基础无障碍 8 m/s smoke | 1.599 圈 / 374.68 m，0 越界；无 false obstacle |
| 车辆挡道 8 m/s smoke | 15 s 内进入 `follow` 后 `stop` 锁存；car 检测 54 帧、cone 39 帧；0 越界 |
| 交通锥挡道 8 m/s smoke | 15 s 内 `follow` 后 `stop` 锁存；cone 检测 56 帧、car 55 帧；0 越界 |
| 400 帧 E3.0 回放 | 开关障碍物检测后仍为 0 偏差 |
| 0.6 s server SIGSTOP（8 m/s） | 恢复后 1.839 圈 / 430.89 m，0 越界；客户端保持最后转向、未触发重连 |

限制：颜色检测依赖场景约定（橙色锥桶、蓝色车身），不是通用车辆检测；未做绕行、动态障碍物和后方变道盲区；也未引入雷达/双目，触发条件见 [E3 设计](docs/e3_obstacle_avoidance.md) 第 5.3 节。

## 测试

```bash
python3 -m unittest discover -s server/tests -v
```

71 个用例覆盖协议/单位、环道几何与按车道 scenery 配置、双车道线跟踪与冷启动、障碍物检测/路径门控/跟停、Pure Pursuit 符号/限速、auto/manual 管线、安全门控、链路回退、故障注入和回放对比。

## 已知事项

- 速度单位：协议、server、算法统一 **m/s**；Webots `vehicle.Driver` 的 `setCruisingSpeed/getCurrentSpeed` 使用 **km/h**，client 在边界换算（`units.py`，已有单测）。
- 相机安装在车头（`translation 3.2 0 0.9`，离地 1.3 m），俯仰 `rotation 0 1 0 0.20`；server 相机模型参数在 `config.json` 的 `camera` 段。
- 弯道内侧边线可能移出相机视野，单边推断使用 `line_bias=0.17 m` 标定；后轴偏移只用于诊断，不用于在线门控（短弧曲率噪声大）。
- M2 单车道 8 m/s 下 p95 横向误差 0.41 m；E3.0 双车道 p95 0.444 m、最大 0.528 m，仍低于 0.8 m 的 3.5 m 车道越界阈值。原定 0.3 m 目标尚未达到；提高转向增益到 1.08 会失稳，不建议直接调高。
- `freeze` 依赖图像 hash 检测；图像持续不变 0.5 s 会锁存停车，直到画面恢复变化。
- 链路抖动/录制阻塞：server 的 trace、帧、overlay、preview 写入已放到后台线程；client 一次超时不再立刻断开，而是保持上一转向、降速，累计 1 s 才重连。这样短暂 I/O 卡顿不会把方向盘突然回正导致出轨。
- `track.wbt` 是生成文件，请不要手改；修改 `track/track.json` 的几何或 `scenery` 后重新运行 `tools/gen_track.py`。
- `client/protos/road|traffic|appearances|geometries|street_furniture` 是本地化的 Webots traffic 资源，保留 Cyberbotics license 头；不要依赖 `webots://projects/...`，当前本机安装没有这些 PROTO 源文件。
- 标志和 E1/E2 停车区车辆仍只做场景；E3.1 的 `track_obstacle*.wbt` 静态车/交通锥才参与检测和跟停。标志识别、动态交通和交通规则是后续工作。
- Webots 初始 `Viewpoint` 已修正为俯瞰整条赛道；如果 3D 窗口只看到车载相机画面，关闭 `Overlays` → `Camera Overlays` 或点相机图标；如果显示 `No Rendering`，按 `Cmd+4`（Windows/Linux `Ctrl+4`）恢复渲染。
