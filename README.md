# Webots 视觉自动驾驶 Demo

基于 Webots + 阿克曼车辆的视觉自动驾驶 demo。**M0**（client/server 骨架与 TCP 直通链路）和 **M1**（封闭环道 + 传统 CV 车道检测 + Pure Pursuit）已完成。

## 目录

```text
client/
  webots.yaml                     # Webots R2025a 项目标记
  worlds/track.wbt                # M1 封闭环道（由 tools/gen_track.py 生成）
  protos/                         # 本地化的 Car/AckermannVehicle/VehicleWheel/VehicleLights
  protos/VisionCar.proto          # 继承 Car，挂相机/GPS/IMU/Gyro
  controllers/autopilot/          # 20 Hz 取图 + TCP + Driver 执行 + 断连降级
  config/client.json
track/track.json                  # 赛道参数唯一来源（世界与评测共用）
tools/gen_track.py                # 从 track.json 生成 track.wbt
server/
  config.json                     # 相机/车道/策略/安全参数
  src/main.py                     # TCP 服务、握手、日志、可选预览窗口
  src/protocol.py                 # 长度前缀协议（与 client 侧保持同步）
  src/pipeline.py                 # auto/manual 模式 + 感知/策略 + 安全门控
  src/perception/lanes.py         # 地面 BEV + 白色掩码 + 逐行跟踪 + 二次拟合
  src/policy/pure_pursuit.py      # Pure Pursuit + 曲率限速
  src/track.py                    # 环道几何 + GPS 真值投影（仅评测）
  src/safety.py
  src/teleop.py                   # 终端命令遥控 / auto-manual 切换
  src/logger.py                   # JSONL / 预览 / 叠加图 / 指标
  tests/                          # 34 个单测
docs/
  design.md                       # 方案设计
  prototypes/camera_smoke/        # 最小相机冒烟工程
```

## 运行

### 1. 启动 server

自动模式、直接以 5 m/s 起步：

```bash
cd /Users/moks/Develop/git/webots/one
python3 server/src/main.py --speed 5
```

或者不带 `--speed`，启动后连接 Webots，再在 server 终端输入 `start`（3 m/s），用 `speed 5` 加速。

可选参数：

- `--speed 5`：初始巡航速度（m/s）；0 表示等待 `start`。
- `--manual`：以 manual 模式启动（直接用 `steer` 命令转向），默认 auto。
- `--steer 0.05`：manual 初始转向角（rad，正=右）。
- `--display`：用 OpenCV 窗口显示回传画面。
- `--no-preview`：不写 `latest.jpg`。
- `--no-frames`：不写抽样原始帧。

server 终端命令（需要 TTY）：

```text
start            # 目标速度 3 m/s
speed 5.0        # 目标速度 m/s（auto 模式下即巡航速度）
stop             # 目标速度 0、制动 1
auto             # 车道跟随
manual           # 手动模式
steer 0.1        # manual 模式下的转向角 rad，正=右
status
q                # 退出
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
> 如果本机已有 Webots 实例占用默认端口，追加 `--port=1348`。

### 3. 观察

- client 终端每秒输出 `link`、`fps`、`rtt`、车速、指令和模式（`auto/degraded/stop`）。
- server 终端每秒输出帧序号、处理时延、车速、前视横向偏移 `e`、置信度、指令。
- `server/artifacts/run_<时间戳>/`：
  - `latest.jpg`：最新回传画面；
  - `frames/`：抽样原始帧（约 1 Hz）；
  - `overlays/`：车道 BEV、掩码、拟合中心线、`e/ψ/κ/conf` 叠加图（2 Hz）；
  - `control.jsonl`：每帧输入/感知/控制/GT；
  - `metrics.json`：帧率、模式计数、置信度分位、时延分位、圈数、GT 横向误差。

## M1 方案概览

- **赛道**：`stadium_v1`，两条 70 m 直道 + 两个 15 m 半径半圆，单圈 234.25 m，单车道 4.0 m，两侧 0.18 m 白色实线。改参数只需编辑 `track/track.json` 后运行 `python3 tools/gen_track.py`（需重启 Webots）。
- **感知**：用相机内外参把地面反投影成 6–22 m 的鸟瞰图（0.04 m/px），HSV 白色阈值 + 掩码，6.8–9.5 m 内逐行跟踪两侧边线，鲁棒二次拟合得到 `e/ψ/κ`；单边缺失时用 4 m 车道宽先验；系数 EMA + 0.5 s 记忆。
- **控制**：Pure Pursuit，前视距离 `clamp(5 + 0.55v, 5, 9)` m；曲率限速 `sqrt(2.0/|κ|)`；转向限幅 ±0.6 rad、速率 2 rad/s；速度速率 3 m/s²。
- **安全**：车道丢失立即停车；置信度 <0.35 降速到 2 m/s；<0.12 持续 0.6 s 停车；server 断连时 client 在 1 s 内降级停车。

## M1 实测（本机，2026-11-24）

`--mode=realtime --speed 5`：

| 指标 | 结果 |
| --- | --- |
| 行驶 | 3.363 圈 / 787.7 m / 168.1 s 有效时间 |
| 车速 | 5.00 m/s |
| GT 横向误差 | 平均 0.216 m，p95 0.553 m，最大 0.658 m |
| 越界 | 0 帧（阈值 1.05 m） |
| 控制频率 | 19.14 Hz |
| 感知 + 控制时延 | p50 3.70 ms，p95 5.13 ms |
| 车道置信度 | 均值 0.789，p05 0.546 |

补充：

- `--mode=fast --speed 6` 连续 3.7 圈，最大 GT 横向误差 0.611 m、0 越界。
- 杀 server：client 自动经历 `auto → degraded → stop`，1 s 内停车。
- `server/tests` 34 个用例：

```bash
python3 -m unittest discover -s server/tests -v
```

## 已知事项

- 速度单位：协议、server、算法统一 **m/s**；Webots `vehicle.Driver` 的 `setCruisingSpeed/getCurrentSpeed` 使用 **km/h**，client 在边界换算（`units.py`，已有单测）。
- 相机安装在车头（`translation 3.2 0 0.9`，离地 1.3 m），俯仰 `rotation 0 1 0 0.20`；server 相机模型参数在 `config.json` 的 `camera` 段。
- 弯道内侧边线可能移出相机视野，此时只用外侧边线 + 车道宽先验，置信度约 0.55；横向误差因此主要出现在弯道。
- server 在弯道上冷启动（无历史车道模型）时可能因初始搜索窗口错过边线而停车；这是安全侧失败，M2 再补全域冷启动。
- `VehicleWheel.proto` 是本地化副本，`tireAppearance` 改成了纯 `PBRAppearance`，避免依赖轮胎贴图。
- `track.wbt` 是生成文件，请不要手改；修改 `track/track.json` 后重新运行 `tools/gen_track.py`。
